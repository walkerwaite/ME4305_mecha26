"""Route motor owner: PREP -> TRACK. Lab 0x09 observer/discrete PI unchanged.

This replaces the finite test task for the route application only. Encoders
and controllers reset once at run preparation, never at a maneuver boundary.
Abort and garage contact inhibit enable even if an IRQ interrupts preparation.
"""
from time import ticks_us, ticks_diff
from math import isfinite, pi
from pyb import disable_irq, enable_irq
from observer import Observer
from closedloop import ClosedLoop
from race_shared import CONTROL_FAULT

PREP, TRACK, STOPPED = 0, 1, 2


class TaskMotor:
    def __init__(self, encoder, motor, sleep_pin, run, bumps, settings, side):
        self.encoder, self.motor, self.sleep_pin = encoder, motor, sleep_pin
        self.r, self.bumps, self.s, self.side = run, bumps, settings, side
        self.controller = ClosedLoop(settings.voltage_min, settings.voltage_max)
        self.observer = Observer(settings.motor_period_ms / 1000)
        self.rad_per_count = 2*pi / encoder.counts_per_revolution
        if (settings.motor_period_ms != 20 or not settings.observer_feedback or
                settings.controller_kind != 'discrete_pi' or settings.default_kff != 0):
            raise ValueError('Route requires the final 20 ms Lab 0x09 configuration')
        if not 0 < max(abs(settings.voltage_min), abs(settings.voltage_max)) <= settings.battery_voltage:
            raise ValueError('Invalid motor supply/voltage limits')
        self.motor.disable()
        self.encoder.zero()
        self.state = PREP
        self.prep_us = ticks_us()
        self.rest_count = 0
        self.was_held = False
        self.last_control_us = None
        self.n = self.total_us = self.outside = 0
        self.minimum_us, self.maximum_us = 1000000000, 0
        self.r.stopped[side] = True
        self.observer_timing = [0, 0, 0]  # count, total us, max us

    def _sample(self):
        self.encoder.update()
        i, r = self.side, self.r
        counts, velocity = self.encoder.get_position(), self.encoder.get_velocity()
        theta = counts*self.rad_per_count
        if not (isfinite(theta) and isfinite(velocity)):
            raise ValueError('Nonfinite encoder measurement')
        r.position_counts[i], r.position_rad[i] = counts, theta
        r.velocity[i] = velocity
        r.feedback_updated_us[i] = self.encoder.prev_time
        return theta, velocity

    def _enable_if_allowed(self):
        # Zero PWM BEFORE enabling. Only the short permission check and GPIO
        # write are protected; an IRQ immediately afterward still lowers nSLP.
        self.motor.set_effort(0.0)
        irq = disable_irq()
        allowed = (self.r.active and not self.r.abort_requested and
                   not self.r.stop and not self.r.contact_hold)
        if allowed:
            self.sleep_pin.high()
            self.r.stopped[self.side] = False
        enable_irq(irq)
        return allowed

    def _prepare(self):
        theta, velocity = self._sample()
        self.rest_count = self.rest_count + 1 if abs(velocity) <= self.s.rest_velocity_limit else 0
        elapsed = ticks_diff(ticks_us(), self.prep_us)/1000
        if elapsed > self.s.preparation_timeout_ms:
            raise RuntimeError('Wheel did not settle before preparation timeout')
        if elapsed >= self.s.preparation_min_ms and self.rest_count >= self.s.rest_samples_required:
            self.encoder.zero()
            self.controller.reset()
            self.observer.reset()
            self.r.position_counts[self.side] = 0
            self.r.position_rad[self.side] = 0.0
            self.r.ready[self.side] = True
            self.state = TRACK  # Remain disabled until Maneuver starts requests.

    def _track(self):
        theta, velocity = self._sample()
        r, i, s = self.r, self.side, self.s
        if not r.running or r.contact_hold:
            self.motor.disable()
            r.stopped[i] = True
            r.voltage[i] = 0.0
            self.controller.reset()
            self.observer.reset(theta=theta)
            r.estimated[i] = 0.0
            self.was_held = True
            self.last_control_us = None
            return
        if ticks_diff(ticks_us(), r.updated_us) > s.line_stale_ms*1000:
            raise RuntimeError('Stale maneuver wheel request')
        target = r.target[i]
        if not isfinite(target) or abs(target) >= s.setpoint_max:
            raise ValueError('Invalid wheel request')
        if r.stopped[i] or self.was_held:
            self.controller.reset()
            self.observer.reset(theta=theta)  # Rest verified; preserve position reference.
            if not self._enable_if_allowed():
                return
            self.was_held = False
        now = self.encoder.prev_time
        if self.last_control_us is not None:
            dt_us = ticks_diff(now, self.last_control_us)
            self.n += 1
            self.total_us += dt_us
            self.minimum_us = min(self.minimum_us, dt_us)
            self.maximum_us = max(self.maximum_us, dt_us)
            if abs(dt_us-s.motor_period_ms*1000) > s.timing_tolerance_ms*1000:
                self.outside += 1
        self.last_control_us = now
        estimated = self.observer.velocity()
        voltage = self.controller.run(estimated, s.default_kp, target,
                                      s.default_ki, 0.0, self.encoder.dt)
        # A bump can interrupt any preceding calculation. Never re-enable here.
        if r.abort_requested or r.stop or r.contact_hold:
            self.motor.disable()
            r.stopped[i] = True
            r.voltage[i] = 0.0
            return
        self.motor.set_effort(100*voltage/s.battery_voltage)
        r.voltage[i], r.estimated[i] = voltage, estimated
        if s.execution_profile:
            start = ticks_us()
            self.observer.update(voltage, theta)
            elapsed = ticks_diff(ticks_us(), start)
            row = self.observer_timing
            row[0] += 1
            row[1] += elapsed
            if elapsed > row[2]:
                row[2] = elapsed
        else:
            self.observer.update(voltage, theta)

    def shutdown(self):
        # Also called by main after scheduler exit; this remains motor-owned.
        self.motor.disable()
        self.controller.reset()
        self.observer.reset()
        self.r.stopped[self.side], self.r.ready[self.side] = True, False
        self.r.voltage[self.side] = 0.0
        self.r.timing[self.side] = (self.n,
            self.total_us/(1000*self.n) if self.n else 0.0,
            self.minimum_us/1000 if self.n else 0.0, self.maximum_us/1000,
            self.outside)
        self.state = STOPPED

    def run(self):
        while True:
            try:
                if self.r.abort_requested or self.r.stop:
                    self.shutdown()
                elif self.state == PREP:
                    self._prepare()
                elif self.state == TRACK:
                    self._track()
            except (ValueError, RuntimeError, OSError) as error:
                self.r.fault = ('left: ' if self.side == 0 else 'right: ') + str(error)
                self.bumps.abort(CONTROL_FAULT)
                self.shutdown()
            yield self.state
