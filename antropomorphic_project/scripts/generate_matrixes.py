
#!/usr/bin/env python3

import math
from sympy import *


class DHKinematics:

    def __init__(self):

        # Define symbolic variables
        self.r2, self.r3 = symbols('r2 r3')
        self.theta1, self.theta2, self.theta3 = symbols(
            'theta1 theta2 theta3'
        )

        # Individual transformations
        self.A01 = self.DH(0, 0, pi/2, self.theta1)
        self.A12 = self.DH(self.r2, 0, 0, self.theta2)
        self.A23 = self.DH(self.r3, 0, 0, self.theta3)

        # Simplify individual matrices
        self.A01 = simplify(self.A01)
        self.A12 = simplify(self.A12)
        self.A23 = simplify(self.A23)

        # Overall transformation
        self.A03 = self.A01 * self.A12 * self.A23

        # Simplified overall transformation
        self.A03_simplified = simplify(self.A03)

    def DH(self, a, d, alpha, theta):

        R_theta = Matrix([
            [cos(theta), -sin(theta), 0, 0],
            [sin(theta), cos(theta), 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        T_d = Matrix([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 1, d],
            [0, 0, 0, 1]
        ])

        R_alpha = Matrix([
            [1, 0, 0, 0],
            [0, cos(alpha), -sin(alpha), 0],
            [0, sin(alpha), cos(alpha), 0],
            [0, 0, 0, 1]
        ])

        T_a = Matrix([
            [1, 0, 0, a],
            [0, 1, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        return R_theta * T_d * R_alpha * T_a

    def generate_matrices(self):

        # Generate individual transformation matrices
        preview(self.A01, viewer='file',
                filename="A01.png", dvioptions=['-D','300'])

        preview(self.A12, viewer='file',
                filename="A12.png", dvioptions=['-D','300'])

        preview(self.A23, viewer='file',
                filename="A23.png", dvioptions=['-D','300'])

        # Generate overall transformation matrix
        preview(self.A03, viewer='file',
                filename="A03.png", dvioptions=['-D','300'])

        # Generate simplified overall transformation matrix
        preview(self.A03_simplified, viewer='file',
                filename="A03_simplified.png", dvioptions=['-D','300'])


# Main program
if __name__ == "__main__":

    robot = DHKinematics()
    print("Generating matrices")
    robot.generate_matrices()
    print("Done")
