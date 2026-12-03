"""Motor owner for finite individual tests and coordinated paired tests.

Same file in all stages. romi_config selects feedback; closedloop.py selects
controller law. No observer is separately scheduled. Encoder feedback is retained
in every log, even when estimated velocity controls the motor.
"""
from time import ticks_us, ticks_diff
from math import isfinite, pi
from observer import Observer

S0_INIT, S1_PREP, S2_COLLECT, S3_TRACK, S4_STOPPED = 0, 1, 2, 3, 4


class TaskMotor:
    def __init__(self, encoder, motor, duty_cycle, data, flag, print_flag,
                 gains, v_sp, loop, controller, settings, motor_name, line_run,
                 observer=None):
        self.encoder, self.motor = encoder, motor
        self.duty_cycle, self.data = duty_cycle, data
        self.run_flag, self.print_flag = flag, print_flag
        self.gains, self.v_sp, self.loop_type = gains, v_sp, loop
        self.controller, self.settings = controller, settings
        self.observer = observer if observer is not None else Observer(settings.motor_period_ms / 1000)
        if settings.motor_period_ms != 20 or controller.kind != settings.controller_kind:
            raise ValueError('Controller/stage mismatch or non-20-ms observer period')
        self.motor_name, self.line = motor_name, line_run
        self.side = 0 if motor_name == 'left' else 1
        self.radians_per_count = 2*pi / encoder.counts_per_revolution
        self.state, self.line_mode = S0_INIT, False
        self._timing_reset()

    def _timing_reset(self):
        self.last_sample_us = None
        self.interval_count = self.interval_sum_us = self.outside_tolerance = 0
        self.min_interval_us, self.max_interval_us = 1 << 30, 0

    def _timing_record(self, now):
        if self.last_sample_us is not None:
            dt_us = ticks_diff(now, self.last_sample_us)
            self.interval_count += 1
            self.interval_sum_us += dt_us
            self.min_interval_us = min(self.min_interval_us, dt_us)
            self.max_interval_us = max(self.max_interval_us, dt_us)
            if abs(dt_us - self.settings.motor_period_ms*1000) > self.settings.timing_tolerance_ms*1000:
                self.outside_tolerance += 1
        self.last_sample_us = now

    def _timing_summary(self):
        n = self.interval_count
        return {
            'control_intervals': n,
            'control_dt_min_ms': self.min_interval_us/1000 if n else 0,
            'control_dt_max_ms': self.max_interval_us/1000 if n else 0,
            'control_dt_mean_ms': self.interval_sum_us/(1000*n) if n else 0,
            'intervals_outside_tolerance': self.outside_tolerance,
            'timing_tolerance_ms': self.settings.timing_tolerance_ms,
        }

    def _prepare(self, line_mode=False):
        self.line_mode = line_mode
        self.motor.disable()
        self.controller.reset()
        self.observer.reset()
        self._timing_reset()
        if self.data is not None:
            self.data.reset()
        s = self.settings
        self.test_mode = 'closed' if line_mode else self.loop_type.value
        self.test_battery = float(s.battery_voltage)
        if not isfinite(self.test_battery) or self.test_battery <= 0:
            raise ValueError('Invalid battery reference')
        if max(abs(self.controller.V_min), abs(self.controller.V_max)) > self.test_battery:
            raise ValueError('Controller voltage limits exceed battery reference')
        self.test_kp = self.test_ki = self.test_kff = 0.0
        self.test_setpoint, self.test_duty = 0.0, None
        if self.test_mode == 'closed':
            self.test_kp = float(self.gains.K_P.value)
            self.test_ki = float(self.gains.K_I.value)
            self.test_kff = float(self.gains.K_FF.value)
            self.test_setpoint = 0.0 if line_mode else float(self.v_sp.value)
            for value, bound in ((self.test_kp,s.kp_max),(self.test_ki,s.ki_max),(self.test_kff,s.kff_max)):
                if not isfinite(value) or not 0 <= value < bound:
                    raise ValueError('Invalid controller gain')
            if self.test_kp == 0 and self.test_ki == 0:
                raise ValueError('At least one feedback gain must be positive')
            if self.controller.kind == 'discrete_pi' and self.test_kff != 0:
                raise ValueError('Step 6 requires Kff = 0')
            if not isfinite(self.test_setpoint) or abs(self.test_setpoint) >= s.setpoint_max:
                raise ValueError('Invalid setpoint')
        elif self.test_mode == 'open':
            self.test_duty = float(self.duty_cycle.value)
            if not isfinite(self.test_duty) or not -100 < self.test_duty < 100:
                raise ValueError('Invalid duty cycle')
        else:
            raise ValueError('Unknown control mode')
        if not line_mode:
            self.data.metadata = {
                'motor': self.motor_name, 'loop_type': self.test_mode,
                'lab_stage': s.lab_stage, 'control_structure': self.controller.kind,
                'feedback_source': 'observer' if s.observer_feedback else 'encoder',
                'proportional_gain': self.test_kp, 'integral_gain': self.test_ki,
                'feedforward_gain': self.test_kff, 'Ki_sample': self.test_ki * self.settings.motor_period_ms / 1000,
                'integral_gain_unit': 'V/rad', 'gain_unit': 'V/(rad/s)',
                'setpoint_rad_per_s': self.test_setpoint,
                'motor_period_ms': s.motor_period_ms, 'log_period_ms': s.motor_log_period_ms,
                'battery_voltage_V': self.test_battery,
                'voltage_min_V': self.controller.V_min, 'voltage_max_V': self.controller.V_max,
                'time_unit': 'ms', 'position_unit': 'encoder_counts',
                'velocity_unit': 'rad/s', 'voltage_unit': 'V',
                'encoder_counts_per_revolution': self.encoder.counts_per_revolution,
                'duration_s': s.test_duration_s,
                'velocity_measurement': 'unfiltered count difference / actual encoder dt',
            }
        self.preparation_start = ticks_us()
        self.rest_count = 0
        self.encoder.zero()
        self.started_tracking = False
        self.state = S1_PREP

    def _voltage_for(self, measured, estimated, dt):
        if self.test_mode == 'closed':
            feedback = estimated if self.settings.observer_feedback else measured
            return self.controller.run(feedback, self.test_kp, self.test_setpoint,
                                       self.test_ki, self.test_kff, dt)
        return self.test_duty*self.test_battery/100

    def _apply_voltage(self, voltage):
        # Driver accepts floating duty in [-100, 100] and performs no extra clamp.
        # This is the duty-derived average-voltage approximation, not a voltmeter.
        if not isfinite(voltage):
            raise ValueError('Nonfinite voltage')
        duty = min(100.0, max(-100.0, 100*voltage/self.test_battery))
        self.motor.set_effort(duty)
        return duty*self.test_battery/100

    def _start_response(self):
        self.encoder.zero()
        self.controller.reset()
        self.observer.reset()  # Position reference is now zero too.
        self._timing_reset()
        self.time_trial_start = ticks_us()
        self.motor.enable()
        if self.line_mode:
            self.line.ready[self.side] = True
            self.state = S3_TRACK
            return
        self.next_log_ms = 0
        self.data.status = 'running'
        self.state = S2_COLLECT
        self._control_sample(first=True)

    def _control_sample(self, first=False):
        if not first:
            self.encoder.update()
        now = self.encoder.prev_time
        self._timing_record(now)
        measured = self.encoder.get_velocity()
        counts = self.encoder.get_position()
        theta = counts*self.radians_per_count
        estimated = self.observer.velocity()  # Step 1: CURRENT predicted state.
        if not (isfinite(measured) and isfinite(theta) and isfinite(estimated)):
            raise ValueError('Nonfinite feedback')
        # Steps 2-7 occur inside the selected controller.
        voltage = self._voltage_for(measured, estimated, self.encoder.dt)
        voltage = self._apply_voltage(voltage)
        if self.line_mode:
            r, i = self.line, self.side
            r.velocity[i], r.estimated[i], r.voltage[i] = measured, estimated, voltage
            r.position_rad[i] = theta
            r.sample_ms[i] = max(0.0, ticks_diff(now, r.start_us)/1000)
        else:
            elapsed = max(0.0, ticks_diff(now, self.time_trial_start)/1000)
            if elapsed >= self.next_log_ms:
                self.data.record(elapsed, counts, self.test_setpoint, measured, voltage, estimated)
                self.next_log_ms = elapsed + self.settings.motor_log_period_ms
        # Steps 8-9: use current measurement and APPLIED voltage to predict k+1.
        self.observer.update(voltage, theta)

    def _finish(self, status='complete', reason=''):
        self.motor.disable()
        self.controller.reset()
        self.observer.reset()
        self.state = S0_INIT
        if self.line_mode:
            i = self.side
            self.line.timing[i] = self._timing_summary()
            self.line.stopped[i], self.line.ready[i] = True, False
            # Leave the final running telemetry intact for the coordinator's log.
            # stopped acknowledges driver disable, not physical zero velocity.
            if status == 'failed':
                self.line.fault = self.motor_name + ': ' + reason
                self.line.stop = True
            self.line_mode = False
            return
        self.data.status, self.data.reason = status, reason
        self.data.metadata.update(self._timing_summary())
        self.data.metadata['expected_samples'] = self.data.count
        if status == 'complete':
            self.data.metadata['actual_duration_ms'] = ticks_diff(ticks_us(), self.time_trial_start)/1000
        self.run_flag.run_flag = False
        self.run_flag.stop_requested = False
        self.print_flag.print_flag = True

    def run(self):
        while True:
            try:
                if self.state == S0_INIT:
                    self.motor.disable()
                    if self.line.active and not self.line.stop:
                        self.line.stopped[self.side] = False
                        self._prepare(True)
                    elif self.data is not None and self.run_flag.run_flag and not self.print_flag.print_flag:
                        if self.run_flag.stop_requested:
                            self.line_mode = False
                            self.data.reset()
                            self._finish('aborted', 'Stopped before preparation')
                        else:
                            self._prepare()
                elif self.state == S1_PREP:
                    stopped = (self.line.stop if self.line_mode else
                               not self.run_flag.run_flag or self.run_flag.stop_requested)
                    if stopped:
                        self._finish('aborted', 'Stop requested')
                    else:
                        self.encoder.update()
                        if abs(self.encoder.get_velocity()) <= self.settings.rest_velocity_limit:
                            self.rest_count += 1
                        else:
                            self.rest_count = 0
                        elapsed = ticks_diff(ticks_us(), self.preparation_start)/1000
                        if elapsed >= self.settings.preparation_min_ms and self.rest_count >= self.settings.rest_samples_required:
                            self._start_response()
                        elif elapsed >= self.settings.preparation_timeout_ms:
                            self._finish('failed', 'Motor did not settle before timeout')
                elif self.state == S2_COLLECT:
                    if not self.run_flag.run_flag or self.run_flag.stop_requested:
                        self._finish('aborted', 'Stop requested')
                    elif ticks_diff(ticks_us(), self.time_trial_start) >= self.settings.test_duration_s*1000000:
                        self._finish()
                    else:
                        self._control_sample()
                elif self.state == S3_TRACK:
                    r = self.line
                    if r.stop or not r.active:
                        self._finish('stopped')
                    elif not r.running:
                        self.encoder.update()
                    elif ticks_diff(ticks_us(), r.start_us) >= r.duration_us:
                        # Enforce duration in each motor task even if outer task stalls.
                        # Do not re-enter preparation while coordinator closes the run.
                        self._finish('stopped')
                        self.state = S4_STOPPED
                    else:
                        if ticks_diff(ticks_us(), r.updated_us) > self.settings.line_stale_ms*1000:
                            raise RuntimeError('Stale wheel request')
                        self.test_setpoint = r.target[self.side]
                        if not isfinite(self.test_setpoint) or abs(self.test_setpoint) >= self.settings.setpoint_max:
                            raise ValueError('Invalid wheel request')
                        first = not self.started_tracking
                        if first:
                            self.encoder.zero()
                            self.observer.reset()
                            self.controller.reset()
                            self._timing_reset()
                            self.started_tracking = True
                        self._control_sample(first=first)
                elif self.state == S4_STOPPED:
                    if not self.line.active:
                        self.state = S0_INIT
                else:
                    raise RuntimeError('Invalid TaskMotor state')
            except (ValueError, TypeError, RuntimeError, OSError) as error:
                if self.line_mode:
                    self._finish('failed', str(error))
                else:
                    self.motor.disable()
                    raise  # main's finally disables BOTH motors.
            yield self.state
