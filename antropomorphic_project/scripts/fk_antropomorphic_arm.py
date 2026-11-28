import generate_matrixes
from sympy import N, preview, pprint

DHKinematics = generate_matrixes.context['DHKinematics']

robot = DHKinematics()

A03 = robot.A03_simplified

theta1 = float(input("Enter the value of theta_1 (radians): "))
theta2 = float(input("Enter the value of theta_2 (radians): "))
theta3 = float(input("Enter the value of theta_3 (radians): "))

r2 = 1.0
r3 = 1.0

A03_numeric = A03.subs({
    robot.r2: r2,
    robot.r3: r3,
    robot.theta1: theta1,
    robot.theta2: theta2,
    robot.theta3: theta3
})

A03_numeric = N(A03_numeric)

# Extract orientation matrix (3x3)
orientation = A03_numeric[:3, :3]

# Extract position vector (3x1)
position = A03_numeric[:3, 3]

# Print results
print("\nHomogeneous Transformation Matrix:")
pprint(A03_numeric)

print("\nPosition Vector (x, y, z):")
pprint(position)

print("\nOrientation Matrix:")
pprint(orientation)

# Generate simplified overall transformation matrix
preview(A03_numeric, viewer='file',
        filename="A03_simplify_evaluated.png", dvioptions=['-D','300'])