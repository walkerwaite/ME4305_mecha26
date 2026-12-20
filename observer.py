"""20 ms discrete disturbance observer, common to Lab 9 Steps 3-6.

State: [wheel velocity rad/s, accumulated displacement rad, disturbance rad/s^2].
Input: [post-limit voltage V, current measured displacement rad].
Read velocity BEFORE update(). update() advances from sample k to sample k+1.
The matrices already include measurement correction. Co/Do are output matrices,
not additional terms in the state update. Each motor must own a separate instance.
"""
from math import isfinite
from ulab import numpy as np

SAMPLE_PERIOD_S = 0.02
#Ao = np.array([
 #   [0.78989989510759828, -3.7958149673339441, 0.0089082444474378325],
  #  [0.0089082444474378325, 0.40103126458551674, 4.6290435428635936e-05],
   # [0.0, -150.37421040224947, 1.0],
#])

#Bo = np.array([
#    [0.67442133670460946, 3.7958149673339441],
#    [0.0035045353237245598, 0.59896873541448326],
#    [0.0, 150.37421040224947],
#])

Ao = np.array([
    [0.62394184429099475, -6.2941967132678434, 0.015944865802061822],
    [0.015944865802061822, 0.079276204608979217, 0.00017193768999257885],
    [0, -213.54187586710248, 1],
])
Bo = np.array([
    [1.2071466798259065, 6.2941967132678434],
    [0.013016980775381558, 0.92072379539102078],
    [0, 213.54187586710248],
])
Co = np.array([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
Do = np.array([[0., 0.], [0., 0.], [0., 0.]])


class Observer:
    def __init__(self, sample_period_s=SAMPLE_PERIOD_S):
        if abs(sample_period_s - SAMPLE_PERIOD_S) > 1e-9:
            raise ValueError('Observer matrices require Ts = 0.020 s; redesign for a new period')
        self.A, self.B, self.C, self.D = Ao, Bo, Co, Do
        self._coeff = tuple(float(self.A[i, j]) for i in range(3) for j in range(3)) + tuple(float(self.B[i, j]) for i in range(3) for j in range(2))
        self.x_hat = np.zeros((3, 1))
        self.w = np.zeros((2, 1))
        self.reset()

    def reset(self, theta=0.0, omega=0.0, disturbance=0.0):
        if not (isfinite(theta) and isfinite(omega) and isfinite(disturbance)):
            raise ValueError('Nonfinite observer initial condition')
        self.x_hat[0, 0] = omega
        self.x_hat[1, 0] = theta
        self.x_hat[2, 0] = disturbance
        self.w[0, 0] = self.w[1, 0] = 0.0

    def velocity(self):
        return float(self.x_hat[0, 0])

    def position(self):
        return float(self.x_hat[1, 0])

    def disturbance(self):
        return float(self.x_hat[2, 0])

    def update(self, voltage, theta):
        if not (isfinite(voltage) and isfinite(theta)):
            raise ValueError('Nonfinite observer input')
        self.w[0, 0], self.w[1, 0] = voltage, theta
        # Evaluate all rows using the OLD state. Cached scalar coefficients
        # preserve the 20 ms matrices without repeated 2-D ulab indexing.
        x0 = float(self.x_hat[0, 0])
        x1 = float(self.x_hat[1, 0])
        x2 = float(self.x_hat[2, 0])
        c = self._coeff
        n0 = c[0]*x0 + c[1]*x1 + c[2]*x2 + c[9]*voltage + c[10]*theta
        n1 = c[3]*x0 + c[4]*x1 + c[5]*x2 + c[11]*voltage + c[12]*theta
        n2 = c[6]*x0 + c[7]*x1 + c[8]*x2 + c[13]*voltage + c[14]*theta
        if not (isfinite(n0) and isfinite(n1) and isfinite(n2)):
            raise ValueError('Observer state became nonfinite')
        self.x_hat[0, 0], self.x_hat[1, 0], self.x_hat[2, 0] = n0, n1, n2
        return self.x_hat  # This is xhat_(k+1), NOT the output for timestamp k.


def numeric_check():
    """Standalone MATLAB-to-board check; creates no motor or encoder objects."""
    obs = Observer()
    obs.reset(theta=0.2, omega=1.0, disturbance=-0.5)
    print('Current output:', obs.x_hat)
    #expected = (2.17224659596644, 0.221883857231317, 1.00374210402249)
    expected = (3.09320473817445, 0.251100096461739, 1.63541875867102)
    reference = np.dot(Ao, obs.x_hat) + np.dot(Bo, np.array([[2.0], [0.21]]))
    obs.update(2.0, 0.21)
    print('Next state:', obs.x_hat)
    for i in range(3):
        assert abs(float(obs.x_hat[i, 0]) - expected[i]) < 1e-4
        assert abs(float(obs.x_hat[i, 0]) - float(reference[i, 0])) < 1e-4
    obs.reset(theta=0.75)
    assert obs.velocity() == 0 and obs.disturbance() == 0
    assert abs(obs.position() - 0.75) < 1e-6
    print('Observer numeric and reset checks: PASS')
    return True
