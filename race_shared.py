"""Shared route state. Wheel units are rad/s and rad, never counts/s.

Motor tasks own ready/stopped/feedback slots. Maneuver owns wheel requests,
behavior_state, phase, route_leg. Bump ISR may latch abort/contact_hold.
Only main's restart supervisor clears an abort, with both drivers disabled.
"""
STANDBY, LINE_FOLLOW, LANE_CHANGE = 0, 1, 2
GARAGE_ENTRY, GARAGE_EXIT, CUP_MANEUVER = 3, 4, 5
BREAK_CIRCLE, REVERSE_FINISH = 6, 7
STATE_NAMES = ('STANDBY', 'LINE_FOLLOW', 'LANE_CHANGE', 'GARAGE_ENTRY',
               'GARAGE_EXIT', 'CUP_MANEUVER', 'BREAK_CIRCLE', 'REVERSE_FINISH')
NO_ABORT, BUMP_ABORT, USER_STOP, CONTROL_FAULT, USER_EXIT = 0, 1, 2, 3, 4


class RaceRun:
    def __init__(self):
        self.ready = [False, False]
        self.stopped = [True, True]
        self.target = [0.0, 0.0]
        self.velocity = [0.0, 0.0]       # Encoder finite difference
        self.estimated = [0.0, 0.0]
        self.voltage = [0.0, 0.0]
        self.position_counts = [0, 0]
        self.position_rad = [0.0, 0.0]
        self.feedback_updated_us = [0, 0]
        self.timing = [None, None]
        self.reset()

    def reset(self):
        # Main only: call while idle, both drivers off and bump policy IGNORE.
        self.active = self.running = self.stop = False
        self.abort_requested = False
        self.abort_code = NO_ABORT
        self.garage_contact = self.contact_hold = False
        self.bump_mask = 0
        self.behavior_state = STANDBY
        self.phase = self.route_leg = 0
        self.run_complete = False
        self.fault = self.reason = ''
        self.status = 'idle'
        self.updated_us = self.start_us = 0
        for i in range(2):
            self.ready[i], self.stopped[i] = False, True
            self.target[i] = self.velocity[i] = self.estimated[i] = 0.0
            self.voltage[i] = self.position_rad[i] = 0.0
            self.position_counts[i] = self.feedback_updated_us[i] = 0
            self.timing[i] = None
