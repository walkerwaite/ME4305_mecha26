"""CP0 route coordinator; maneuver methods precede the small run() FSM.

One nonblocking phase update per invocation. This task owns line + IMU reads
and all autonomous wheel requests. No TaskLine, TaskMotion, or TaskBump is
scheduled alongside it. Wheel requests/feedback: rad/s. Travel: meters.
Positive heading/yaw is CCW. All phase transitions reset their local timers.
See README for the route references and required physical tuning parameters.
"""
from time import ticks_us, ticks_diff, ticks_add
from math import pi, sin, isfinite
from array import array
from race_shared import (STANDBY, LINE_FOLLOW, LANE_CHANGE, GARAGE_ENTRY,
                         GARAGE_EXIT, CUP_MANEUVER, BREAK_CIRCLE,
                         REVERSE_FINISH, CONTROL_FAULT)

WHITE, LINE, BAR, UNKNOWN = 0, 1, 2, 3


def wrap(angle):
    return (angle + pi) % (2*pi) - pi


def validate_route(s):
    required_positive = (
        'initial_follow_distance_m', 'lane_turnback_lateral_m',
        'lane_capture_lateral_m', 'garage_gap_min_travel_m',
        'garage_drive_max_m', 'garage_backup_distance_m',
        'cup_bar_min_travel_m', 'cup_advance_distance_m', 'cup_push_distance_m',
        'cup_return_distance_m',
        'loop_min_travel_m', 'circle_exit_distance_m',
        'circle_acquire_max_distance_m', 'finish_gap_min_travel_m', 
        'line_integral_gain', 'line_integral_correction_limit')
    for name in required_positive:
        value = getattr(s, name)
        if value is None or not isfinite(value) or value <= 0:
            raise ValueError('Set positive measured RouteSettings.' + name)
    for name in ('garage_entry_turn_rad', 'garage_exit_turn_rad',
                 'loop_depart_heading_rad', 'loop_entry_distance_m'):
        value = getattr(s, name)
        if value is None or not isfinite(value):
            raise ValueError('Set measured RouteSettings.' + name)
    if s.loop_entry_distance_m < 0 or s.garage_exit_turn_rad <= 0:
        raise ValueError('Loop entry distance >=0; garage exit turn must be CCW')
    if s.lane_direction not in (-1, 1) or s.loop_direction not in (-1, 1):
        raise ValueError('Set lane_direction and loop_direction to +1 or -1')
    if not isfinite(s.cup_post_push_turn_rad):
        raise ValueError('Set a finite cup post-push turn angle')

    if (not isfinite(s.cup_line_search_yaw_rad_s)
            or s.cup_line_search_yaw_rad_s == 0
            or abs(s.cup_line_search_yaw_rad_s) > s.yaw_limit_rad_s):
        raise ValueError('Set a valid signed cup line-search yaw rate')
    if not 0 <= s.white_weight_max < s.line_detect_weight <= s.bar_weight_min <= 1:
        raise ValueError('Invalid line weight thresholds')
    if not 1 <= s.bar_min_channels <= 13:
        raise ValueError('Invalid bar channel count')
    for name in ('wheel_radius_m', 'wheel_limit_rad_s', 'line_speed_rad_s',
                 'circle_line_speed_rad_s', 'garage_exit_line_speed_rad_s',
                 'slalom_speed_rad_s', 'capture_speed_rad_s', 'garage_speed_rad_s',
                 'reverse_speed_rad_s', 'cup_speed_rad_s', 'yaw_gain',
                 'heading_gain', 'yaw_limit_rad_s', 'phase_timeout_s',
                 'capture_timeout_s', 'max_run_s', 'lane_depart_yaw_rad_s',
                 'finish_reverse_distance_m'):
        value = getattr(s, name)
        if not isfinite(value) or value <= 0:
            raise ValueError('Invalid positive RouteSettings.' + name)
    if s.maneuver_period_ms <= 0 or s.trace_capacity < 1:
        raise ValueError('Use positive maneuver period and trace capacity')
    if not isfinite(s.loop_required_rotation_rad) or s.loop_required_rotation_rad <= 0:
        raise ValueError('Use positive finite minimum loop rotation')
    if (s.garage_entry_advance_m is None
            or not isfinite(s.garage_entry_advance_m)
            or s.garage_entry_advance_m < 0):
        raise ValueError(
            'Set nonnegative RouteSettings.garage_entry_advance_m'
        )


class RouteTrace:
    """Fixed-size ring, printed only after the scheduler stops (USB command d)."""
    HEADER = 'time_s,state,phase,route_leg,travel_m,heading_rad,centroid_mm,left_rad_s,right_rad_s,bump_mask'

    def __init__(self, capacity):
        self.capacity, self.count, self.index = capacity, 0, 0
        self.values = array('f', [0.0] * (capacity*10))

    def record(self, task, now):
        r = task.r
        values = (ticks_diff(now, r.start_us)/1e6, r.behavior_state, r.phase,
                  r.route_leg, task.travel, task.heading,
                  task.centroid if task.centroid is not None else float('nan'),
                  r.target[0], r.target[1], r.bump_mask)
        offset = self.index*10
        for i in range(10):
            self.values[offset+i] = values[i]
        self.index = (self.index+1) % self.capacity
        self.count = min(self.capacity, self.count+1)

    def dump(self):
        print(self.HEADER)
        start = (self.index-self.count) % self.capacity
        for row in range(self.count):
            offset = ((start+row) % self.capacity)*10
            print(','.join(str(self.values[offset+i]) for i in range(10)))


class TaskManeuver:
    def __init__(self, sensor, imu, bumps, run, settings, motor_settings):
        validate_route(settings)
        if settings.wheel_limit_rad_s >= motor_settings.setpoint_max:
            raise ValueError('Route speed cap must be below motor request limit')
        self.sensor, self.imu, self.bumps = sensor, imu, bumps
        self.r, self.s, self.ms = run, settings, motor_settings
        self.state, self.phase = STANDBY, 0
        self.heading = self.yaw = self.travel = self.lateral = 0.0
        self.raw_heading = None
        self.pattern, self.centroid = UNKNOWN, None
        self.last_us = self.phase_us = ticks_us()
        self.phase_origin = self.leg_origin = self.capture_origin = 0.0
        self.heading_target = self.leg_heading = 0.0
        self.confirm_since = self.capture_since = self.lost_since = None
        self.white_since = None
        self.seen_white = False
        self.loop_started = False
        self.loop_heading = self.loop_travel = 0.0
        self.next_log_us = self.last_us
        self.trace = RouteTrace(settings.trace_capacity)
        self.r.active = True
        self.r.status = 'preparing'
        self.line_dt_s = 0.0
        self.line_error_integral_mm_s = 0.0
        self.execution_profile = motor_settings.execution_profile
        # Each row: count, total us, maximum us. Printed only while idle.
        self.measure_timing = [[0, 0, 0] for _ in range(4)]

    # -- Measurements, wheel commands, and phase bookkeeping ------------------
    def _needs_line(self):
        if self.state in (STANDBY, LINE_FOLLOW, LANE_CHANGE):
            return True
        if self.state == GARAGE_EXIT:
            return self.phase >= 2
        if self.state == CUP_MANEUVER:
            return self.phase >= 5
        if self.state == BREAK_CIRCLE:
            return self.phase >= 1
        return False

    def _record_timing(self, index, elapsed):
        row = self.measure_timing[index]
        row[0] += 1
        row[1] += elapsed
        if elapsed > row[2]:
            row[2] = elapsed

    def _measure(self, now):
        profile = self.execution_profile
        start = ticks_us() if profile else 0
        dt = ticks_diff(now, self.last_us)/1e6
        if dt < 0 or dt > self.s.max_update_gap_ms/1000:
            raise RuntimeError('Maneuver update gap exceeded configured limit')
        self.last_us = now
        self.line_dt_s = dt
        imu_start = ticks_us() if profile else 0
        raw, yaw = self.imu.get_heading_yaw()
        if profile:
            self._record_timing(0, ticks_diff(ticks_us(), imu_start))
        if not (isfinite(raw) and isfinite(yaw)):
            raise ValueError('Nonfinite IMU feedback')
        if self.raw_heading is not None:
            self.heading += wrap(raw-self.raw_heading)
        self.raw_heading, self.yaw = raw, yaw
        for i in range(2):
            if ticks_diff(now, self.r.feedback_updated_us[i]) > self.s.feedback_stale_ms*1000:
                raise RuntimeError('Stale motor position/velocity feedback')
        previous_travel = self.travel
        self.travel = self.s.wheel_radius_m * (self.r.position_rad[0]+self.r.position_rad[1])/2
        if self.state == LANE_CHANGE:
            # Signed encoder displacement, not repeatedly integrating stale speed.
            self.lateral += (self.travel-previous_travel)*sin(self.heading-self.depart_heading)
        if self._needs_line():
            line_start = ticks_us() if profile else 0
            s = self.s
            white, black, detected, self.centroid = self.sensor.read_features(
                s.white_weight_max, s.line_detect_weight,
                s.bar_weight_min, s.bar_min_channels)
            self.pattern = (WHITE if white == 13 else BAR if black >= s.bar_min_channels
                            else LINE if detected else UNKNOWN)
            if self.centroid is not None and not isfinite(self.centroid):
                raise ValueError('Nonfinite line centroid')
            if profile:
                line_us = ticks_diff(ticks_us(), line_start)
                self._record_timing(1, self.sensor.last_read_us)
                self._record_timing(2, max(0, line_us-self.sensor.last_read_us))
        else:
            # Never reuse a stale pattern in a phase where acquisition is skipped.
            self.pattern, self.centroid = UNKNOWN, None
        if profile:
            self._record_timing(3, ticks_diff(ticks_us(), start))

    def _drive(self, left, right):
        if not (isfinite(left) and isfinite(right)):
            raise ValueError('Nonfinite wheel request')
        r = self.r
        if r.abort_requested or r.stop or r.contact_hold:
            left = right = 0.0
        cap = self.s.wheel_limit_rad_s
        # Common scaling preserves the requested curvature under saturation.
        scale = max(1.0, abs(left)/cap, abs(right)/cap)
        r.target[0], r.target[1] = left/scale, right/scale
        r.updated_us = ticks_us()
        r.running = True

    def _yaw_drive(self, base, yaw_reference):
        rate = max(-self.s.yaw_limit_rad_s, min(self.s.yaw_limit_rad_s, yaw_reference))
        correction = self.s.yaw_gain*(rate-self.yaw)
        self._drive(base-correction, base+correction)

    def _heading_drive(self, base, target):
        self._yaw_drive(base, self.s.heading_gain*wrap(target-self.heading))

    def _line_drive(self, base, integrate=False):
        if self.pattern != LINE or self.centroid is None:
            self.line_error_integral_mm_s = 0.0
            return False

        error = float(self.centroid)
        limit = min(self.s.line_correction_limit, base)

        if integrate:
            integral_limit = (
                self.s.line_integral_correction_limit
                / self.s.line_integral_gain
            )
            candidate_integral = max(
                -integral_limit,
                min(
                    integral_limit,
                    self.line_error_integral_mm_s + error * self.line_dt_s
                )
            )
            candidate_correction = (
                self.s.line_gain * error
                + self.s.line_integral_gain * candidate_integral
            )

            pushing_further_into_saturation = (
                (candidate_correction > limit and error > 0)
                or (candidate_correction < -limit and error < 0)
            )
            if not pushing_further_into_saturation:
                self.line_error_integral_mm_s = candidate_integral

        correction = self.s.line_gain * error
        if integrate:
            correction += (
                self.s.line_integral_gain * self.line_error_integral_mm_s
            )

        correction = max(-limit, min(limit, correction))
        self._drive(base - correction, base + correction)
        return True

    def _confirmed(self, condition, now, duration_ms, attr='confirm_since'):
        if not condition:
            setattr(self, attr, None)
            return False
        start = getattr(self, attr)
        if start is None:
            setattr(self, attr, now)
            return duration_ms == 0
        return ticks_diff(now, start) >= duration_ms*1000

    def _phase(self, phase, now):
        self.phase = self.r.phase = phase
        self.phase_us, self.phase_origin = now, self.travel
        self.confirm_since = self.capture_since = self.lost_since = None
        self.line_error_integral_mm_s = 0.0

    def _enter(self, state, now):
        self.state = state
        self.bumps.enter_state(state)
        self._phase(0, now)

    def _timeout(self, now, seconds=None):
        limit = self.s.phase_timeout_s if seconds is None else seconds
        if ticks_diff(now, self.phase_us) >= limit*1e6:
            raise RuntimeError('State %d phase %d timeout' % (self.state, self.phase))

    def _turn_done(self, now):
        # An explicit signed turn must not silently choose the shortest path
        # (e.g. a +180-degree garage turn must remain counterclockwise).
        error = self.heading_target-self.heading
        self._yaw_drive(0.0, self.s.heading_gain*error)
        return self._confirmed(abs(error) <= self.s.heading_tolerance_rad
                               and abs(self.yaw) <= self.s.yaw_settled_rad_s,
                               now, self.s.turn_confirm_ms)

    def _begin_capture(self, phase, now, target):
        self.heading_target = target
        self._phase(phase, now)
        self.capture_origin = self.travel

    def _capture_line(self, now):
        self._timeout(now, self.s.capture_timeout_s)
        good_heading = abs(wrap(self.heading_target-self.heading)) <= self.s.capture_heading_tolerance_rad
        if self.pattern == LINE and good_heading:
            self._line_drive(self.s.capture_speed_rad_s)
        else:
            self._heading_drive(self.s.capture_speed_rad_s, self.heading_target)
        centered = (self.pattern == LINE and good_heading and self.centroid is not None
                    and abs(self.centroid) <= self.s.capture_center_mm
                    and self.travel-self.capture_origin >= self.s.capture_min_distance_m)
        return self._confirmed(centered, now, self.s.capture_confirm_ms, 'capture_since')

    def _resume_line(self, leg, now):
        self.r.route_leg = leg
        self.leg_origin, self.leg_heading = self.travel, self.heading
        self.loop_started = False
        self._enter(LINE_FOLLOW, now)
        if leg == 2:
            base = self.s.garage_exit_line_speed_rad_s
        elif leg == 3:
            base = self.s.circle_line_speed_rad_s
        elif leg == 4:
            base = self.s.slalom_speed_rad_s
        else:
            base = self.s.line_speed_rad_s
        self._line_drive(base)

    # -- Maneuver methods: one bounded update of the selected phase -----------
    def _standby(self, now):
        if ticks_diff(now, self.phase_us) > (self.ms.preparation_timeout_ms+500)*1000:
            raise RuntimeError('Motor preparation timeout')
        # Main has already received a fresh PC13 press or r command.
        if not all(self.r.ready):
            return
        self._measure(now)
        if self.pattern != LINE:
            raise RuntimeError('Place calibrated line array on the CP0 starting line')
        self.r.start_us = now
        self.r.status = 'running'
        self.leg_origin, self.leg_heading = self.travel, self.heading
        self._enter(LINE_FOLLOW, now)
        self._line_drive(self.s.line_speed_rad_s)

    def _line_follow(self, now):
        r, s = self.r, self.s
        leg, distance = r.route_leg, self.travel-self.leg_origin
        event = False
        if leg == 0:
            event = distance >= s.initial_follow_distance_m and self.pattern == LINE
        elif leg == 1:
            event = distance >= s.garage_gap_min_travel_m and (self.pattern == WHITE or self.pattern == UNKNOWN)
        elif leg == 2:
            event = distance >= s.cup_bar_min_travel_m and self.pattern == BAR
        elif leg == 3:
            if not self.loop_started and distance >= s.loop_entry_distance_m:
                self.loop_started = True
                self.loop_heading, self.loop_travel = self.heading, self.travel
            if self.loop_started:
                rotation = s.loop_direction*(self.heading-self.loop_heading)
                departure = self.loop_heading+s.loop_depart_heading_rad
                event = (rotation >= s.loop_required_rotation_rad
                         and self.travel-self.loop_travel >= s.loop_min_travel_m
                         and abs(wrap(departure-self.heading)) <= s.loop_heading_window_rad)
        elif leg == 4:
            event = distance >= s.finish_gap_min_travel_m and self.pattern in (WHITE, UNKNOWN)
        else:
            raise RuntimeError('Invalid route leg')

        if self._confirmed(event, now, s.feature_confirm_ms):
            if leg == 0:
                self.depart_heading = self.heading
                self.lateral, self.seen_white, self.white_since = 0.0, False, None
                self._enter(LANE_CHANGE, now)
            elif leg == 1:
                self.heading_target = self.leg_heading+s.garage_entry_turn_rad
                self.garage_heading = self.heading_target
                self._enter(GARAGE_ENTRY, now)
            elif leg == 2:
                self.cup_line_heading = self.leg_heading
                self.heading_target = self.cup_line_heading
                self._enter(CUP_MANEUVER, now)
            elif leg == 3:
                self.heading_target = self.loop_heading+s.loop_depart_heading_rad
                self._enter(BREAK_CIRCLE, now)
            else:
                self.heading_target = self.leg_heading+s.finish_turn_rad
                self._enter(REVERSE_FINISH, now)
            # Publish a zero request during the handoff; do not disable/reset PI.
            self._drive(0.0, 0.0)
            return

        if leg == 2:
            base = s.garage_exit_line_speed_rad_s
        elif leg == 3:
            base = s.circle_line_speed_rad_s
        elif leg == 4:
            base = s.slalom_speed_rad_s
        else:
            base = s.line_speed_rad_s
        if self._line_drive(base, integrate=True):
            self.leg_heading = self.heading  # Last heading while on a valid line.
            self.lost_since = None
        else:
            # Bridge brief bars/gaps at last line heading, with a strict bound.
            self._heading_drive(min(base, s.capture_speed_rad_s), self.leg_heading)
            if self._confirmed(True, now, s.unexpected_line_loss_ms, 'lost_since'):
                if leg == 4:
                    pattern_name = {
                        WHITE: 'WHITE', UNKNOWN: 'UNKNOWN',
                        BAR: 'BAR', LINE: 'LINE',
                    }[self.pattern]
                    raise RuntimeError(
                        'Finish gap missed: leg4=%.3f m, minimum=%.3f m, pattern=%s'
                        % (distance, s.finish_gap_min_travel_m, pattern_name)
                    )
                raise RuntimeError('Unexpected or unconfirmed line loss')

    def _lane_change(self, now):
        s = self.s
        self._timeout(now)
        if self._confirmed(self.pattern == WHITE, now, s.white_clear_ms, 'white_since'):
            self.seen_white = True
        shift = s.lane_direction*self.lateral
        if self.phase == 0:  # DEPART
            self._yaw_drive(s.line_speed_rad_s, s.lane_direction*s.lane_depart_yaw_rad_s)
            if shift >= s.lane_turnback_lateral_m:
                self.heading_target = self.depart_heading
                self._phase(1, now)
        elif self.phase == 1:  # TURN_BACK: align to original direction, no endless opposite yaw.
            self._heading_drive(s.capture_speed_rad_s, self.depart_heading)
            acceptable = (self.seen_white and shift >= s.lane_capture_lateral_m
                          and self.pattern == LINE and
                          abs(wrap(self.depart_heading-self.heading)) <= s.capture_heading_tolerance_rad)
            if acceptable:
                self._begin_capture(2, now, self.depart_heading)
        elif self.phase == 2:  # CAPTURE_LINE, not a one-sample handoff.
            if self._capture_line(now):
                self._resume_line(1, now)

    def _garage_entry(self, now):
        # Contact in ANY entry phase takes priority.
        if self.r.garage_contact:
            self.heading_target = self.heading
            self.garage_heading = self.heading
            self._enter(GARAGE_EXIT, now)
            self._drive(0.0, 0.0)
            return

        self._timeout(now)

        if self.phase == 0:  # ADVANCE before turning
            distance = self.travel - self.phase_origin

            if distance >= self.s.garage_entry_advance_m:
                self._drive(0.0, 0.0)
                self._phase(1, now)
            else:
                # Hold the last valid line-following heading.
                self._heading_drive(
                    self.s.garage_speed_rad_s,
                    self.leg_heading
                )

        elif self.phase == 1:  # TURN toward the garage
            # heading_target was set when GARAGE_ENTRY began.
            if self._turn_done(now):
                self._drive(0.0, 0.0)
                self._phase(2, now)

        elif self.phase == 2:  # DRIVE_IN until bumper contact
            distance = self.travel - self.phase_origin

            if distance >= self.s.garage_drive_max_m:
                raise RuntimeError(
                    'Garage travel limit reached without contact'
                )

            self._heading_drive(
                self.s.garage_speed_rad_s,
                self.garage_heading
            )

    def _garage_exit(self, now):
        s = self.s
        self._timeout(now)
        if self.phase == 0:  # CONTACT_STOP: ISR has disabled drivers, motors still sample.
            self._drive(0.0, 0.0)
            quiet = max(abs(v) for v in self.r.velocity) <= s.rest_velocity_limit
            if self._confirmed(quiet, now, s.garage_contact_pause_ms):
                self.r.contact_hold = False
                self._phase(1, now)
        elif self.phase == 1:  # BACK_AWAY; new contacts ignored per requested policy.
            away = self.phase_origin-self.travel >= s.garage_backup_distance_m
            released = self._confirmed(self.bumps.pressed() == 0, now, s.garage_release_ms)
            self._heading_drive(0.0 if away else -s.reverse_speed_rad_s, self.garage_heading)
            if away and released:
                self.heading_target = self.garage_heading+s.garage_exit_turn_rad
                self._phase(2, now)
        elif self.phase == 2:  # TURN_TO_LINE (CCW)
            done = self._turn_done(now)
            near = abs(self.heading_target-self.heading) <= s.capture_heading_tolerance_rad
            if self.pattern == LINE and near:
                self._begin_capture(3, now, self.heading_target)
            elif done:
                # Bounded forward search after the nominal exit turn.
                self._begin_capture(3, now, self.heading_target)
        elif self.phase == 3:  # CAPTURE_LINE
            if self._capture_line(now):
                self._resume_line(2, now)

    def _cup_maneuver(self, now):
        s = self.s
        self._timeout(now)
        if self.phase == 0:  # ADVANCE_TO_TURN_POINT
            self._heading_drive(s.cup_speed_rad_s, self.cup_line_heading)
            if self.travel-self.phase_origin >= s.cup_advance_distance_m:
                self.heading_target = self.cup_line_heading+pi/2
                self._phase(1, now)
        elif self.phase == 1:  # TURN_LEFT 90 degrees
            if self._turn_done(now):
                self._phase(2, now)
        elif self.phase == 2:  # PUSH_CUP
            self._heading_drive(s.cup_speed_rad_s, self.heading_target)

            if self.travel-self.phase_origin >= s.cup_push_distance_m:
                # heading_target is still the stable heading used while pushing.
                self.heading_target += s.cup_post_push_turn_rad
                self._phase(3, now)

        elif self.phase == 3:  # TURN_POST_PUSH
            if self._turn_done(now):
                self._phase(4, now)

        elif self.phase == 4:  # REVERSE_FIXED_DISTANCE
            self._heading_drive(-s.reverse_speed_rad_s, self.heading_target)

            if self.phase_origin-self.travel >= s.cup_return_distance_m:
                self._phase(5, now)

        elif self.phase == 5:  # TURN_UNTIL_LINE
            if self.pattern == LINE:
                # Freeze the heading at which the new line was first found.
                self._begin_capture(6, now, self.heading)
            else:
                self._yaw_drive(0.0, s.cup_line_search_yaw_rad_s)

        elif self.phase == 6:  # CAPTURE_LINE
            if self._capture_line(now):
                self._resume_line(3, now)

    def _break_circle(self, now):
        self._timeout(now)
        s = self.s
        if self.phase == 0:  # DRIVE_EXIT
            self._heading_drive(s.line_speed_rad_s, self.heading_target)
            if self.travel-self.phase_origin >= s.circle_exit_distance_m:
                self._phase(1, now)
        elif self.phase == 1:  # ACQUIRE_LINE
            self._heading_drive(s.capture_speed_rad_s, self.heading_target)
            if self.pattern == LINE:
                self._begin_capture(2, now, self.heading_target)
            elif self.travel-self.phase_origin >= s.circle_acquire_max_distance_m:
                raise RuntimeError('Circle exit line not found within travel limit')
        elif self.phase == 2:
            if self._capture_line(now):
                self._resume_line(4, now)

    def _reverse_finish(self, now):
        self._timeout(now)
        if self.phase == 0:  # TURN_CLOCKWISE 45 degrees
            if self._turn_done(now):
                self._phase(1, now)
        elif self.phase == 1:  # REVERSE_DISTANCE
            self._heading_drive(-self.s.reverse_speed_rad_s, self.heading_target)
            if self.phase_origin-self.travel >= self.s.finish_reverse_distance_m:
                self._drive(0.0, 0.0)
                self._phase(2, now)
        elif self.phase == 2:  # FINISH; main disables drivers when scheduler exits.
            self._drive(0.0, 0.0)
            self.r.status = 'complete'
            self.r.run_complete = True

    # -- Task FSM: dispatch to maneuver methods above, then yield -------------
    def run(self):
        while True:
            try:
                now = ticks_us()
                if self.r.abort_requested or self.r.stop:
                    self._drive(0.0, 0.0)
                elif self.state == STANDBY:
                    # Do not let the preparation wait look like a sensor overrun.
                    self.last_us = now
                    self._standby(now)
                else:
                    self._measure(now)
                    if ticks_diff(now, self.r.start_us) >= self.s.max_run_s*1e6:
                        raise RuntimeError('Maximum route duration exceeded')
                    if self.state == LINE_FOLLOW:
                        self._line_follow(now)
                    elif self.state == LANE_CHANGE:
                        self._lane_change(now)
                    elif self.state == GARAGE_ENTRY:
                        self._garage_entry(now)
                    elif self.state == GARAGE_EXIT:
                        self._garage_exit(now)
                    elif self.state == CUP_MANEUVER:
                        self._cup_maneuver(now)
                    elif self.state == BREAK_CIRCLE:
                        self._break_circle(now)
                    elif self.state == REVERSE_FINISH:
                        self._reverse_finish(now)
                    else:
                        raise RuntimeError('Invalid maneuver state')
                    if ticks_diff(now, self.next_log_us) >= 0:
                        self.trace.record(self, now)
                        self.next_log_us = ticks_add(now, self.s.trace_period_ms*1000)
            except (ValueError, RuntimeError, OSError) as error:
                self.r.fault = 'maneuver: ' + str(error)
                self.bumps.abort(CONTROL_FAULT)
            yield self.state
