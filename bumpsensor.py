"""Always-armed bumper IRQs; no scheduled TaskBump and no ISR FSM execution.

ABORT: first falling edge latches abort and drives both nSLP pins low.
GARAGE: first falling edge latches garage_contact/contact_hold and disables
drivers; Maneuver consumes the event on its next update to enter GARAGE_EXIT.
IGNORE: contacts do not abort (GARAGE_EXIT, CUP_MANEUVER, stopped standby).

First-edge latching makes bounce idempotent; there is no debounce delay on
an abort. ISR performs only bounded integer/Boolean writes and cached GPIO
calls. No print, allocation, I2C, motor-controller calls, or exceptions.
"""
import micropython
from pyb import Pin, ExtInt, disable_irq, enable_irq
from race_shared import (BUMP_ABORT, GARAGE_ENTRY, GARAGE_EXIT,
                         CUP_MANEUVER, STANDBY)

micropython.alloc_emergency_exception_buf(100)
IGNORE, ABORT, GARAGE = 0, 1, 2


class BumpSensors:
    def __init__(self, pin_names, run, left_sleep, right_sleep):
        self.run = run
        self.policy = IGNORE
        self.enabled = False
        self._left_off, self._right_off = left_sleep.low, right_sleep.low
        self.pins = tuple(Pin(getattr(Pin.cpu, p), Pin.IN, Pin.PULL_UP)
                          for p in pin_names)
        if len(self.pins) != 6:
            raise ValueError('Expected six bumper switches')
        lines = [p.pin() for p in self.pins]
        if len(set(lines)) != len(lines):
            raise ValueError('Each bump pin needs a distinct EXTI number')
        self._bit = [0] * 16
        for i, line in enumerate(lines):
            self._bit[line] = 1 << i
        self._isr_ref = self._isr
        self._ext = []
        try:
            for p in self.pins:
                self._ext.append(ExtInt(p, ExtInt.IRQ_FALLING,
                                        Pin.PULL_UP, self._isr_ref))
        except Exception:
            self.close()
            raise
        self.enabled = True

    def _isr(self, line):
        if not self.enabled:
            return
        bit = self._bit[line]
        r = self.run
        if self.policy == ABORT:
            r.bump_mask |= bit # bitwise OR operator to set the corresponding bit in bump_mask
            r.abort_code = BUMP_ABORT
            r.abort_requested = True
            r.stop = True
            self._left_off()
            self._right_off()
        elif self.policy == GARAGE:
            r.bump_mask |= bit
            r.garage_contact = True
            r.contact_hold = True
            self._left_off()
            self._right_off()

    def abort(self, code):
        # Normal context: USB stop, fault, or exit. Never clear an earlier abort.
        irq = disable_irq()
        if not self.run.abort_requested:
            self.run.abort_code = code
        self.run.abort_requested = True
        self.run.stop = True
        self._left_off()
        self._right_off()
        enable_irq(irq)

    def pressed(self):
        # Used only for restart/release/re-arm guards, NOT for bump detection.
        mask = 0
        for i in range(6):
            if self.pins[i].value() == 0:
                mask |= 1 << i
        return mask

    def enter_state(self, state):
        # State and IRQ policy change together; no stale state lookup in ISR.
        policy = GARAGE if state == GARAGE_ENTRY else (
            IGNORE if state in (GARAGE_EXIT, CUP_MANEUVER, STANDBY) else ABORT)
        irq = disable_irq()
        self.run.behavior_state = state
        self.policy = policy
        enable_irq(irq)
        # Do not lose contact that began in an exempt state and is still held
        # when safety is re-armed, or contact already present at garage entry.
        mask = self.pressed() if policy != IGNORE else 0
        if mask:
            self.run.bump_mask |= mask
            if policy == ABORT:
                self.abort(BUMP_ABORT)
            else:
                self.run.garage_contact = self.run.contact_hold = True
                self._left_off()
                self._right_off()

    def arm_run(self):
        # Called after run.reset(), with disabled motors and released bumpers.
        self.policy = ABORT
        mask = self.pressed()
        if mask:
            self.run.bump_mask |= mask
            self.abort(BUMP_ABORT)
        return not self.run.abort_requested

    def idle(self):
        self.policy = IGNORE
        self._left_off()
        self._right_off()

    def close(self):
        self.enabled = False
        self._left_off()
        self._right_off()
        for ext in self._ext:
            ext.disable()
