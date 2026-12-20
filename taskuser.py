"""Bounded USB UI, plus debounced raw-PC13 polling in main's idle supervisor.
No pyb.Switch or EXTI13 registration: PB13 already uses that interrupt line.
"""
from pyb import Pin, USB_VCP
from time import ticks_ms, ticks_diff
from race_shared import USER_STOP, USER_EXIT


class StartButton:
    def __init__(self, settings):
        self.s = settings
        pull = Pin.PULL_UP if settings.pc13_active_level == 0 else Pin.PULL_DOWN
        self.pin = Pin(Pin.cpu.C13, Pin.IN, pull)
        self.reset()

    def reset(self):
        self.raw = self.pin.value()
        self.stable = self.raw
        self.changed_ms = ticks_ms()
        self.armed = False  # A button held through a stop cannot restart.

    def poll(self):
        now, raw = ticks_ms(), self.pin.value()
        if raw != self.raw:
            self.raw, self.changed_ms = raw, now
        if ticks_diff(now, self.changed_ms) < self.s.button_debounce_ms:
            return False
        self.stable = raw
        if raw != self.s.pc13_active_level:
            self.armed = True
            return False
        if self.armed:
            self.armed = False
            return True
        return False


class TaskUser:
    HELP = b'CP0 start: PC13 or r | s: stop | e: exit | h: help | d: idle trace | p: idle profile\r\n'

    def __init__(self, run, bumps):
        self.r, self.bumps = run, bumps
        self.usb = USB_VCP()
        self.buf = bytearray(1)
        self.exit_requested = False

    def say(self, message):
        if self.usb.isconnected():
            self.usb.send(message, timeout=0)

    def command(self, idle=False):
        # Exactly one input byte per call; USB work cannot consume an unbounded loop.
        if not self.usb.any() or self.usb.recv(self.buf, timeout=0) != 1:
            return 0
        c = self.buf[0]
        if 65 <= c <= 90:
            c += 32
        if c == 115:  # s: driver inhibit even in exempt maneuver states.
            self.bumps.abort(USER_STOP)
        elif c == 101:
            self.exit_requested = True
            self.bumps.abort(USER_EXIT)
        elif c == 104:
            self.say(self.HELP)
        elif idle and c in (114, 100, 112):  # r/d/p serviced outside scheduler.
            return c
        return 0

    def run(self):
        while True:
            self.command(idle=False)  # r during motion is discarded, never queued.
            yield 0
