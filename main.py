import math
from kinematics import Planar3LinkArm
import sys

def main():
    print("--- 3-Link Planar Arm FK/IK Example ---")
    arm = Planar3LinkArm(l1=2.0, l2=1.5, l3=1.0)

    # We want to reach (x, y) with an end effector orientation (phi)
    target_x = 2.0
    target_y = 2.0
    target_phi = math.radians(45)

    print(f"\nTarget Position: ({target_x}, {target_y})")
    print(f"Target Orientation: {math.degrees(target_phi):.2f} degrees")

    try:
        solutions = arm.inverse_kinematics(target_x, target_y, target_phi)
    except ValueError as e:
        print(f"Error: {e}")
        sys.exit(1)

    print("\nFound 2 Inverse Kinematics Solutions:")
    for i, sol in enumerate(solutions):
        print(f"Solution {i+1} ('Elbow {'Up' if i == 0 else 'Down'}'):")
        print(f"  Theta 1: {math.degrees(sol[0]):.2f} degrees")
        print(f"  Theta 2: {math.degrees(sol[1]):.2f} degrees")
        print(f"  Theta 3: {math.degrees(sol[2]):.2f} degrees")

    print("\nVisualizing Solution 1 ... Saving to solution1.png")
    # Plot first solution
    arm.plot_arm(solutions[0], target=(target_x, target_y, target_phi), save_path="solution1.png")

    print("Visualizing Solution 2 ... Saving to solution2.png")
    # Plot second solution
    arm.plot_arm(solutions[1], target=(target_x, target_y, target_phi), save_path="solution2.png")

if __name__ == "__main__":
    main()
