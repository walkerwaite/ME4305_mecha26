"""PI velocity feedback plus linear velocity feedforward, in volts.

u = K_P * (v_sp - vel) + K_I * integral_error + K_FF * v_sp.
K_P and K_FF: V/(rad/s); K_I: V/rad; dt: seconds.
integral_error: rad.
K_FF is a velocity slope, not a static-friction/breakaway-voltage offset.
"""
from math import isfinite


class ClosedLoop:
    def __init__(self, V_min=-3.5, V_max=3.5):
        self.V_min, self.V_max = float(V_min), float(V_max)
        if not (isfinite(self.V_min) and isfinite(self.V_max)
                and self.V_min < 0 < self.V_max):
            raise ValueError("Voltage limits must bracket zero")
        self.reset()

    def reset(self):
        # integral error = I_k
        self.integral_error = 0.0

    def run(self, vel, K_P, v_sp, K_I=0.0, K_FF=0.0, dt=0.0):
        if not all(isfinite(x) for x in (vel, K_P, v_sp, K_I, K_FF, dt)):
            raise ValueError("Controller inputs must be finite")
        if min(K_P, K_I, K_FF, dt) < 0:
            raise ValueError("Gains and dt must be nonnegative")
        error = v_sp - vel
        if K_I == 0:
            self.integral_error = 0.0 # I_k = 0 if no integral gain

        u_req_k = (K_P * error + K_FF * v_sp + K_I * self.integral_error)
        u_k = min(self.V_max, max(self.V_min, u_req_k))
        r_k = u_req_k - u_k

        gamma_k = 1.0 if r_k * error <= 0 else 0.0

        self.integral_error = self.integral_error + gamma_k * error * dt

        return u_k



