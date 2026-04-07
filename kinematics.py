import numpy as np
import matplotlib.pyplot as plt
import math

class Planar3LinkArm:
    def __init__(self, l1=1.0, l2=1.0, l3=1.0):
        self.l1 = l1
        self.l2 = l2
        self.l3 = l3

    def forward_kinematics(self, theta1, theta2, theta3):
        """
        Computes the forward kinematics of the 3-link planar arm.
        Returns the (x, y) coordinates of the joints and end-effector.
        """
        th1 = theta1
        th12 = theta1 + theta2
        th123 = theta1 + theta2 + theta3

        # Base is at (0, 0)
        x0, y0 = 0.0, 0.0

        # Joint 1
        x1 = self.l1 * math.cos(th1)
        y1 = self.l1 * math.sin(th1)

        # Joint 2
        x2 = x1 + self.l2 * math.cos(th12)
        y2 = y1 + self.l2 * math.sin(th12)

        # End effector
        x3 = x2 + self.l3 * math.cos(th123)
        y3 = y2 + self.l3 * math.sin(th123)

        return np.array([[x0, y0],
                         [x1, y1],
                         [x2, y2],
                         [x3, y3]])

    def inverse_kinematics(self, x, y, phi):
        """
        Computes the inverse kinematics for a given end-effector position (x, y)
        and orientation (phi). Returns two possible solutions for the joints
        (theta1, theta2, theta3) corresponding to elbow up and elbow down.
        """
        # Calculate the wrist position (Joint 2)
        xw = x - self.l3 * math.cos(phi)
        yw = y - self.l3 * math.sin(phi)

        # Now compute 2-link IK for the wrist
        # Check if the point is reachable
        r = math.hypot(xw, yw)
        if r > (self.l1 + self.l2) or r < abs(self.l1 - self.l2):
            raise ValueError("Target position is unreachable")

        # Law of cosines
        cos_theta2 = (xw**2 + yw**2 - self.l1**2 - self.l2**2) / (2 * self.l1 * self.l2)
        # Ensure it's in the valid range [-1, 1] for acos due to float inaccuracies
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))

        sin_theta2_up = math.sqrt(1 - cos_theta2**2)
        sin_theta2_down = -sin_theta2_up

        theta2_up = math.atan2(sin_theta2_up, cos_theta2)
        theta2_down = math.atan2(sin_theta2_down, cos_theta2)

        k1 = self.l1 + self.l2 * cos_theta2
        
        k2_up = self.l2 * sin_theta2_up
        theta1_up = math.atan2(yw, xw) - math.atan2(k2_up, k1)

        k2_down = self.l2 * sin_theta2_down
        theta1_down = math.atan2(yw, xw) - math.atan2(k2_down, k1)

        # Calculate theta3
        theta3_up = phi - theta1_up - theta2_up
        theta3_down = phi - theta1_down - theta2_down

        # Wrap angles to [-pi, pi]
        def wrap(angle):
            return (angle + np.pi) % (2 * np.pi) - np.pi

        return [
            (wrap(theta1_up), wrap(theta2_up), wrap(theta3_up)),
            (wrap(theta1_down), wrap(theta2_down), wrap(theta3_down))
        ]

    def plot_arm(self, thetas, target=None, save_path=None):
        """
        Plots the arm configuration given joint angles.
        """
        pts = self.forward_kinematics(*thetas)
        
        plt.figure(figsize=(8, 8))
        
        # Plot the links
        plt.plot(pts[:, 0], pts[:, 1], '-o', linewidth=4, markersize=10, 
                 label=f"Arm Config\n$\\theta$=[{thetas[0]:.2f}, {thetas[1]:.2f}, {thetas[2]:.2f}]")
        
        # Plot base
        plt.plot(0, 0, 'ks', markersize=12, label="Base")
        
        # Plot target if provided
        if target:
            tx, ty, tphi = target
            plt.plot(tx, ty, 'rX', markersize=12, label="Target")
            # Show target orientation
            tl = self.l3 * 0.5
            plt.arrow(tx, ty, tl * math.cos(tphi), tl * math.sin(tphi), 
                      head_width=0.1, head_length=0.1, fc='r', ec='r')

        max_reach = self.l1 + self.l2 + self.l3
        plt.xlim(-max_reach * 1.2, max_reach * 1.2)
        plt.ylim(-max_reach * 1.2, max_reach * 1.2)
        plt.grid(True)
        plt.axhline(0, color='black', linewidth=0.5)
        plt.axvline(0, color='black', linewidth=0.5)
        plt.title("3-Link Planar Arm")
        plt.xlabel("X")
        plt.ylabel("Y")
        plt.legend()
        plt.gca().set_aspect('equal', adjustable='box')
        
        if save_path:
            plt.savefig(save_path)
            print(f"Saved plot to {save_path}")
        else:
            plt.show()

if __name__ == "__main__":
    # Example usage
    arm = Planar3LinkArm(l1=2.0, l2=1.5, l3=1.0)
    
    test_angles = (math.radians(30), math.radians(45), math.radians(-30))
    print("Testing Forward Kinematics:")
    pts = arm.forward_kinematics(*test_angles)
    print("Joint points:\n", pts)
    
    # Quick plot test
    # arm.plot_arm(test_angles)
