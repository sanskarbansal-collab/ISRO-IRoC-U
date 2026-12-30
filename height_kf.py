class HeightKalman:
    def __init__(self, dt=0.05):
        # State: [height, velocity]
        self.x = [[0.0], [0.0]]

        self.P = [[1, 0],
                  [0, 1]]

        self.Q = [[0.02, 0],
                  [0, 0.05]]

        self.R = 0.08

        self.dt = dt

    def predict(self):
        dt = self.dt

        F = [[1, dt],
             [0, 1]]

        x0 = F[0][0]*self.x[0][0] + F[0][1]*self.x[1][0]
        x1 = F[1][0]*self.x[0][0] + F[1][1]*self.x[1][0]
        self.x = [[x0], [x1]]

        P = self.P
        self.P = [
            [
                F[0][0]*P[0][0] + F[0][1]*P[1][0] + self.Q[0][0],
                F[0][0]*P[0][1] + F[0][1]*P[1][1]
            ],
            [
                F[1][0]*P[0][0] + F[1][1]*P[1][0],
                F[1][0]*P[0][1] + F[1][1]*P[1][1] + self.Q[1][1]
            ]
        ]

    def update(self, z):
        y = z - self.x[0][0]
        S = self.P[0][0] + self.R

        K0 = self.P[0][0] / S
        K1 = self.P[1][0] / S

        self.x[0][0] += K0 * y
        self.x[1][0] += K1 * y

        self.P[0][0] *= (1 - K0)
        self.P[1][0] *= (1 - K0)

    def get_height(self):
        return self.x[0][0]

    def get_velocity(self):
        return self.x[1][0]