"""Run after exiting main with e: import board_checks; board_checks.run()."""
def run():
    # Disable both drivers before numeric-only checks. No motor is enabled here.
    from pyb import Pin
    Pin(Pin.cpu.C8, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    from observer import numeric_check
    numeric_check()
    import closedloop
    if closedloop.ClosedLoop.kind == 'discrete_pi':
        closedloop.numeric_check()
    else:
        c = closedloop.ClosedLoop(-6, 6)
        c.run(0, .15, 2, 3, .2, .01)
        c.reset()
        assert c.integral_voltage == 0
        print('Original PI-FF reset check: PASS')
    print('Numeric checks complete; drivers remain disabled.')

if __name__ == '__main__':
    run()
