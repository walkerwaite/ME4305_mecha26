"""Case-study discrete PI, with conditional integration and NO feedforward.

Menu K_I remains continuous V/rad. Ki_sample = K_I * Ts is computed internally.
I is a sum of sampled errors (rad/s). Command uses I_k BEFORE updating I_(k+1).
No second integral clamp is imposed; the specified residual/error gate is used.
"""
from math import isfinite
from romi_config import Settings


class ClosedLoop:
    kind = 'discrete_pi'

    def __init__(self, V_min=-3.5, V_max=3.5):
        self.V_min, self.V_max = float(V_min), float(V_max)
        if not (isfinite(self.V_min) and isfinite(self.V_max) and self.V_min < 0 < self.V_max):
            raise ValueError('Voltage limits must bracket zero')
        self.Ts = Settings.motor_period_ms/1000
        if self.Ts != 0.02:
            raise ValueError('This observer/controller package requires a 20 ms period')
        self.reset()

    def reset(self):
        self.I = 0.0
        self.integral_voltage = 0.0
        self.requested_voltage = 0.0
        self.saturation_residual = 0.0
        self.integration_allowed = True

    def run(self, vel, K_P, v_sp, K_I=0.0, K_FF=0.0, dt=0.0):
        # dt is accepted for compatibility; fixed Ts defines this discrete design.
        if not all(isfinite(x) for x in (vel, K_P, v_sp, K_I, K_FF, dt)):
            raise ValueError('Controller inputs must be finite')
        if min(K_P, K_I, dt) < 0 or K_FF != 0:
            raise ValueError('Step 6 requires nonnegative gains/dt and Kff = 0')
        if K_I == 0:
            self.I = 0.0
        e = v_sp - vel                              # Step 2
        ki_sample = K_I*self.Ts
        requested = K_P*e + ki_sample*self.I        # Step 3: OLD integral
        if not isfinite(requested):
            raise ValueError('Nonfinite PI command')
        u = min(self.V_max, max(self.V_min, requested))  # Step 4
        residual = requested - u                    # Step 5
        allowed = residual*e <= 0                   # Step 6
        if allowed and K_I != 0:
            self.I += e                            # Step 7
        self.integral_voltage = ki_sample*self.I    # NEXT integral contribution
        self.requested_voltage = requested
        self.saturation_residual = residual
        self.integration_allowed = allowed
        return u                                   # CURRENT limited command


def numeric_check():
    c = ClosedLoop(-6, 6)
    # Unsaturated: old integral used for output, then new error accumulated.
    assert abs(c.run(0, .15, 2, 3, 0, .01) - .3) < 1e-6
    assert c.I == 2
    assert abs(c.run(0, .15, 2, 3, 0, .01) - .42) < 1e-6
    # Upper/lower limits must hold the integral when error pushes farther out.
    c.reset()
    assert c.run(0, 10, 2, 3, 0, .01) == 6 and c.I == 0
    assert c.run(0, 10, -2, 3, 0, .01) == -6 and c.I == 0
    # Remain saturated, but reversed error must unwind accumulated state.
    c.I = 300
    assert c.run(1, .15, 0, 3, 0, .01) == 6 and c.I == 299
    c.I = -300
    assert c.run(-1, .15, 0, 3, 0, .01) == -6 and c.I == -299
    c.reset()
    assert c.I == 0 and c.integral_voltage == 0
    # Pure proportional mode must not retain an old integral.
    c.I = 100
    assert abs(c.run(0, .15, 2, 0, 0, .01) - .3) < 1e-6 and c.I == 0
    print('Discrete PI unsaturated, upper/lower saturation, unwind, reset checks: PASS')
    return True
