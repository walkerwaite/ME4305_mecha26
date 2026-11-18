" Lab 0x09 Array checks"

from ulab import numpy as np


Ao = np.array([
    [0.78989989510759828, -3.7958149673339441, 0.0089082444474378325],
    [0.0089082444474378325, 0.40103126458551674, 4.6290435428635936e-05],
    [0, -150.37421040224947, 1],
])
Bo = np.array([
    [0.67442133670460946, 3.7958149673339441],
    [0.0035045353237245598, 0.59896873541448326],
    [0, 150.37421040224947],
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

x_next = np.dot(Ao, x_check) + np.dot(Bo, w_check)
y_check = np.dot(Co, x_check) + np.dot(Do, w_check)

print('Check: x = [1; 0.2; -0.5], w = [2; 0.21]')

print('Current output y_check:')
print(y_check)
print('Next state x_next:')
print(x_next)