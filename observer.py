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

class Observer:
    def __init__(self, controller, encoder):
        self.A = Ao
        self.B = Bo
        self.C = Co
        self.D = Do

        self.controller = controller # give it closedloop controller to use for feedback
        self.encoder = encoder # give it encoder to use for feedback

        self.x_hat = np.array([[0], [0], [0]]) # initial state (omega, theta, disturbance)
        self.y_hat = 0 # initial output (theta)

    def reset(self, x_hat):
        self.x_hat = x_hat

    def update(self, w, y):
        if self.x_hat is None:
            raise ValueError("Observer state not initialized. Call reset() first.")
        
        self.x_hat = np.dot(self.A, self.x_hat) + np.dot(self.B, w) + np.dot(self.C, y) + np.dot(self.D, w)
        return self.x_hat
