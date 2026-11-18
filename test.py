" Lab 0x09 Array checks"

from ulab import numpy as np


Ao = np.array([
    [0.38930342505724813, -8.6932587966068127, 0.025893534777572686],
    [0.025893534777572683, -0.26786732093901522, 0.000598114125430918],
    [0, -244.01831191617521, 1],
])
Bo = np.array([
    [1.9603360055662338, 8.6932587966068127],
    [0.045281753363991664, 1.2678673209390152],
    [0, 244.01831191617521],
])

Co = np.array([
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
])
Do = np.array([
    [0, 0],
    [0, 0],
    [0, 0],
])

x_check = np.array([[1], [0.2], [-0.5]])
w_check = np.array([[2], [0.21]])

y_check = Co @ x_check + Do @ w_check
x_next_check = Ao @ x_check + Bo @ w_check

print('Check: x = [1; 0.2; -0.5], w = [2; 0.21]')

print('Current output y_check:')
print(y_check)
print('Next state x_next_check:')
print(x_next_check)