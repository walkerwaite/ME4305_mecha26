"""Example wall-contact task: drive at the wall, stop on a bump, back up, turn.

STARTING POINT for the garage step of the track. Replace the straight
approach in S2 with your dead-reckoning commands; the bump handling,
back-up and turn can stay.

Motor interface: this task drives the wheels through the SAME LineRun object
and handshake TaskLine uses, so the existing TaskMotor S3_TRACK code runs it
unchanged:
  start   set run.active = True, wait for run.ready == [True, True]
  drive   write run.target[0/1] (left/right, rad/s), run.running = True and
          run.updated_us = ticks_us() on every run (TaskMotor faults if stale)
  stop    set run.stop = True, wait for run.stopped == [True, True],
          then run.active = False and run.stop = False
It never sets run.request, so TaskLine stays idle. Do not start line
following and this task at the same time.

Feedback: distance and heading come from the wheel velocities TaskMotor
publishes in run.velocity (rad/s), integrated with measured dt:
  ds     = r * (wL + wR) / 2 * dt
  dtheta = r * (wR - wL) / track * dt          (positive = CCW / left)

Bump interrupts are enabled only during the approach (S2) and disabled on
contact, so the back-up and turn ignore later contacts.

Use (main.py):
    from bumpsensor import BumpSensors
    from taskbump import TaskBump, BumpRequest
    bumps = BumpSensors(cfg.BUMP_PINS, cfg.BUMP_DEBOUNCE_MS)
    bump_req = BumpRequest()
    bump_task = TaskBump(bumps, bump_req, line_run, settings)
    task_list.append(cotask.Task(bump_task.run(), name='Bump',
                     priority=settings.bump_priority,
                     period=settings.bump_period_ms, profile=True))
    ...
    bump_req.go = True        # from your navigation/UI code to start the step
    if bump_req.done: ...     # status 'complete' or 'failed', hit_mask, hit_side
    # finally: bumps.close()
"""
from time import ticks_us, ticks_diff
from math import pi

S0_IDLE = 0
S1_PREP = 1
S2_APPROACH = 2
S3_STOP = 3
S4_BACKUP = 4
S5_TURN = 5
S6_FINISH = 6


class BumpRequest:
    """Start flag and result of one wall-contact sequence."""

    def __init__(self):
        self.go = False          # Set True to start; the task clears it
        self.busy = False
        self.done = False        # True once motors are stopped after the sequence
        self.status = "idle"     # 'running', 'complete' or 'failed'
        self.reason = ""
        self.hit_mask = 0        # Switches hit (bit i = switch i)
        self.hit_first = -1      # First switch hit
        self.hit_side = "none"   # 'left', 'right' or 'both'


class TaskBump:
    def __init__(self, bumps, request, run, settings):
        self.bumps, self.req, self.run_obj, self.s = bumps, request, run, settings
        self.state = S0_IDLE
        self.turn_rad = settings.turn_angle_deg * pi / 180

    # -- helpers ---------------------------------------------------------------------
    def _drive(self, left, right):
        r = self.run_obj
        r.target[0], r.target[1] = left, right
        r.running = True
        r.updated_us = ticks_us()

    def _enter(self, state):
        self.state = state
        self.phase_us = self.last_us = ticks_us()
        self.distance = self.heading = 0.0

    def _elapsed_ms(self):
        return ticks_diff(ticks_us(), self.phase_us) / 1000

    def _integrate(self):
        now = ticks_us()
        dt = ticks_diff(now, self.last_us) / 1_000_000
        self.last_us = now
        wl, wr = self.run_obj.velocity[0], self.run_obj.velocity[1]
        self.distance += self.s.wheel_radius_m * (wl + wr) / 2 * dt
        self.heading += self.s.wheel_radius_m * (wr - wl) / self.s.track_width_m * dt

    def _finish(self, status, reason=""):
        self.bumps.disable()
        r = self.run_obj
        r.stop, r.running = True, False
        r.target[0] = r.target[1] = 0.0
        self.req.status, self.req.reason = status, reason
        self._enter(S6_FINISH)

    def _start(self):
        r, req = self.run_obj, self.req
        req.go, req.busy, req.done = False, True, False
        req.status, req.reason = "running", ""
        req.hit_mask, req.hit_first, req.hit_side = 0, -1, "none"
        r.fault, r.running, r.stop = "", False, False
        r.ready[:] = [False, False]
        r.stopped[:] = [True, True]
        r.target[:] = [0.0, 0.0]
        r.velocity[:] = [0.0, 0.0]
        r.active = True                      # TaskMotor prepares both wheels
        self._enter(S1_PREP)

    # -- task body -------------------------------------------------------------------
    def run(self):
        while True:
            r, s = self.run_obj, self.s
            st = self.state
            if st in (S1_PREP, S2_APPROACH, S3_STOP, S4_BACKUP, S5_TURN):
                if r.fault:
                    self._finish("failed", r.fault)
                elif r.stop:
                    self._finish("failed", "stop requested")
                st = self.state

            if st == S0_IDLE:
                if self.req.go and not r.active:
                    self._start()

            elif st == S1_PREP:
                if all(r.ready):
                    self.bumps.enable()      # Clears stale hits first
                    self._enter(S2_APPROACH)
                    self._drive(s.garage_speed, s.garage_speed)
                elif self._elapsed_ms() > s.preparation_timeout_ms + 100:
                    self._finish("failed", "wheel preparation timeout")

            elif st == S2_APPROACH:
                hit = self.bumps.take()
                if hit:
                    self.bumps.disable()
                    self.req.hit_mask = hit
                    self.req.hit_first = self.bumps.first
                    self.req.hit_side = self.bumps.side(hit)
                    self._enter(S3_STOP)
                    self._drive(0.0, 0.0)
                elif self._elapsed_ms() > s.garage_timeout_ms:
                    self._finish("failed", "no wall contact before timeout")
                else:
                    # Replace with dead-reckoning targets for the garage path.
                    self._drive(s.garage_speed, s.garage_speed)

            elif st == S3_STOP:
                self._drive(0.0, 0.0)
                if self._elapsed_ms() >= s.bump_stop_ms:
                    self._enter(S4_BACKUP)

            elif st == S4_BACKUP:
                self._integrate()
                if self.distance <= -s.backup_distance_m:
                    self._enter(S5_TURN)
                    self._drive(0.0, 0.0)
                elif self._elapsed_ms() > s.bump_phase_timeout_ms:
                    self._finish("failed", "back-up timeout")
                else:
                    self._drive(-s.backup_speed, -s.backup_speed)

            elif st == S5_TURN:
                self._integrate()
                d = s.turn_direction
                if abs(self.heading) >= self.turn_rad:
                    self._finish("complete")
                elif self._elapsed_ms() > s.bump_phase_timeout_ms:
                    self._finish("failed", "turn timeout")
                else:
                    self._drive(-d * s.turn_speed, d * s.turn_speed)

            elif st == S6_FINISH:
                # Report only after BOTH motor owners acknowledge disable.
                if all(r.stopped):
                    r.active = False
                    r.stop = False
                    self.req.busy, self.req.done = False, True
                    self.state = S0_IDLE

            else:
                raise RuntimeError("Invalid TaskBump state")

            yield self.state
