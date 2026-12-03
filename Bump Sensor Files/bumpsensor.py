"""Pololu Romi bumper switch assemblies: #3673 (left) + #3674 (right), 6 switches.

Electrical (Pololu product pages): each BMPx output is the normally-open
contact of a roller snap-action switch; pressing it drives the output LOW
(to GND). The boards have no pull-ups, so this driver enables the STM32
internal pull-ups. Connect the assembly's GND pin to Nucleo GND.

Switch order = romi_config.BUMP_PINS order: index 0-2 left, 3-5 right.
Bit i of every mask below is switch i (LEFT_MASK = 0b000111, RIGHT_MASK = 0b111000).

Interrupts: one pyb.ExtInt per switch on BOTH edges. A falling edge counts
as a new hit only if that line has been quiet for debounce_ms, so press
bounce and release bounce cannot create extra hits. The first accepted
edge latches immediately (no added delay). The STM32 has one EXTI line per
pin NUMBER (PC10 and PA10 share EXTI10), so every pin must have a distinct number.

The ISR only latches state: no allocation, no printing, no motor access.
Tasks read and clear the latch with take(), which is atomic with respect
to the ISR.

Usage:
    bumps = BumpSensors(cfg.BUMP_PINS, cfg.BUMP_DEBOUNCE_MS)
    bumps.enable()                  # arm for the garage segment
    ...
    hit = bumps.take()              # bitmask of switches hit since last take()
    if hit:
        side = bumps.side(hit)      # 'left', 'right' or 'both'
    bumps.disable()                 # ignore contacts outside that segment
"""
import micropython
from pyb import Pin, ExtInt, disable_irq, enable_irq
from time import ticks_ms, ticks_diff, ticks_add

micropython.alloc_emergency_exception_buf(100)   # Readable ISR tracebacks

LEFT_MASK = 0b000111
RIGHT_MASK = 0b111000


class BumpSensors:
    def __init__(self, pin_names, debounce_ms=10):
        self.n = len(pin_names)
        if self.n == 0 or self.n > 16:
            raise ValueError("Need 1 to 16 bump pins")
        if debounce_ms < 0:
            raise ValueError("Debounce must be nonnegative")
        self.debounce_ms = debounce_ms
        self.pins = tuple(Pin(getattr(Pin.cpu, name), Pin.IN, Pin.PULL_UP)
                          for name in pin_names)
        lines = [p.pin() for p in self.pins]          # EXTI line = pin number
        if len(set(lines)) != self.n:
            raise ValueError("Bump pins must have distinct pin numbers (EXTI lines)")
        self._index = [-1] * 16                        # EXTI line -> switch index
        for i, line in enumerate(lines):
            self._index[line] = i
        self._last_edge = [ticks_ms()] * self.n        # Last edge of any polarity
        self.latched = 0        # Switches hit since the last take()
        self.first = -1         # Index of the first switch hit since the last take()
        self.hit_ms = 0         # ticks_ms() of that first hit
        self.count = 0          # Accepted hits since construction (diagnostic)
        self.enabled = False
        # Bound-method reference made here so the ISR call does not allocate.
        self._isr_ref = self._isr
        self._ext = tuple(ExtInt(p, ExtInt.IRQ_RISING_FALLING, Pin.PULL_UP,
                                 self._isr_ref) for p in self.pins)
        self.disable()

    def _isr(self, line):
        # Interrupt context: integers and attribute writes only.
        i = self._index[line]
        if i < 0:
            return
        now = ticks_ms()
        quiet = ticks_diff(now, self._last_edge[i]) >= self.debounce_ms
        self._last_edge[i] = now
        if quiet and self.pins[i].value() == 0:        # Settled-high line went low
            if self.latched == 0:
                self.first = i
                self.hit_ms = now
            self.latched |= 1 << i
            self.count += 1

    def enable(self):
        """Clear stale hits, then start accepting interrupts."""
        self.take()
        now = ticks_ms()
        for i in range(self.n):
            self._last_edge[i] = ticks_add(now, -self.debounce_ms)  # Allow an immediate hit
        for ext in self._ext:
            ext.enable()
        self.enabled = True

    def disable(self):
        for ext in self._ext:
            ext.disable()
        self.enabled = False

    def take(self):
        """Return and clear the hit mask (atomic). first/hit_ms describe this mask."""
        state = disable_irq()
        mask = self.latched
        self.latched = 0
        enable_irq(state)
        return mask

    def peek(self):
        """Hit mask without clearing it."""
        return self.latched

    def pressed(self):
        """Live mask of switches held down right now (raw, not debounced)."""
        mask = 0
        for i in range(self.n):
            if self.pins[i].value() == 0:
                mask |= 1 << i
        return mask

    @staticmethod
    def side(mask):
        left, right = mask & LEFT_MASK, mask & RIGHT_MASK
        if left and right:
            return "both"
        if left:
            return "left"
        if right:
            return "right"
        return "none"

    def close(self):
        self.disable()
