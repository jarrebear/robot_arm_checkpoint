#!/usr/bin/env python3
import math

def inverse_kinematics(x, y, z, r2, r3, print_cmd=False):

    solutions = []

    # Joint limits
    theta2_min = -math.pi / 4
    theta2_max = 3 * math.pi / 4

    theta3_min = -3 * math.pi / 4
    theta3_max = 3 * math.pi / 4

    # Common calculations
    rho = math.sqrt(x**2 + y**2)
    distance_squared = x**2 + y**2 + z**2

    # Calculate C3
    C3 = (
        distance_squared - r2**2 - r3**2
    ) / (2 * r2 * r3)

    # Check reachability
    if abs(C3) > 1:
        print("Target position is unreachable.")
        return solutions

    S3_magnitude = math.sqrt(1 - C3**2)

    if (print_cmd):
        print(f"\nPee_x = {x}")
        print(f"Pee_y = {y}")
        print(f"Pee_z = {z}")

        print(f"\nr2 = {r2}")
        print(f"r3 = {r3}")

    # Generate four configurations
    for rho_sign in [1, -1]:

        for S3_sign in [1, -1]:

            if (print_cmd):
                print("\n" + "=" * 50)

                theta2_config = "plus" if rho_sign == 1 else "minus"
                theta3_config = "plus" if S3_sign == 1 else "minus"

                print(f"Input Data = theta_2_config CONFIG = {theta2_config}")
                print(f"Input Data = theta_3_config CONFIG = {theta3_config}")



            # Calculate K
            K = rho_sign * rho

            # Calculate theta3
            S3 = S3_sign * S3_magnitude

            theta3 = math.atan2(S3, C3)

            if (print_cmd):
                print(
                    f"\ntheta_3 solution possible "
                    f"C3={C3}, S3={S3}"
                )

            # Calculate theta2
            C2 = (
                K * (r2 + r3 * C3) + z * r3 * S3
            ) / distance_squared

            S2 = (
                z * (r2 + r3 * C3) - K * r3 * S3
            ) / distance_squared

            theta2 = math.atan2(S2, C2)

            if (print_cmd):
                print(
                    f"\ntheta_2 solution possible "
                    f"C2={C2}, S2={S2}"
                )

            # Calculate theta1
            C1 = rho_sign * x / rho
            S1 = rho_sign * y / rho

            theta1 = math.atan2(S1, C1)

            if (print_cmd):
                print(
                    f"\ntheta_1 solution possible "
                    f"C1={C1}, S1={S1}"
                )

            # Check joint 2 limits
            theta2_possible = (
                theta2_min <= theta2 <= theta2_max
            )

            # Check joint 3 limits
            theta3_possible = (
                theta3_min <= theta3 <= theta3_max
            )

            # Print joint limit violations
            if not theta2_possible and print_cmd:

                print(
                    f"\ntheta_2 NOT POSSIBLE, "
                    f"MIN={theta2_min}, "
                    f"theta_2={theta2}, "
                    f"MAX={theta2_max}"
                )

            if not theta3_possible and print_cmd:

                print(
                    f"\n>theta_3 NOT POSSIBLE, "
                    f"MIN={theta3_min}, "
                    f"theta_3={theta3}, "
                    f"MAX={theta3_max}"
                )

            # Overall solution validity
            possible_solution = (
                theta2_possible and theta3_possible
            )
            if (print_cmd):
                print(
                    f"\nAngles thetas solved ="
                    f"[{theta1}, {theta2}, {theta3}]"
                )

                print(
                    f"\npossible_solution = {possible_solution}"
                )

            # Save solution
            solutions.append({
                "theta1": theta1,
                "theta2": theta2,
                "theta3": theta3,
                "possible_solution": possible_solution
            })

    return solutions


# Main program
if __name__ == "__main__":

    solutions = inverse_kinematics(
        x=0.5,
        y=0.6,
        z=0.7,
        r2=1.0,
        r3=1.0,
        print_cmd=True
    )