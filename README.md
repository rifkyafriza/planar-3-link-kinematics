# 3-Link Planar Arm Kinematics

This project performs Forward Kinematics (FK) and Inverse Kinematics (IK) for a 2D planar robotic arm with 3 links. It also includes visualization of the arm using Matplotlib.

## Features
- **Forward Kinematics:** Computes the joint positions given the three joint angles.
- **Inverse Kinematics:** Computes the possible joint angles (elbow up / elbow down configurations) given a target $(x, y)$ coordinate and the desired orientation ($\phi$) of the end-effector.
- **Visualization:** Interactive plotting of the arm connecting the base to the target.

## Setup

1. Make sure you have Python installed.
2. Install dependencies:
   ```bash
   pip install -r requirements.txt
   ```

## Usage

Run the `main.py` script to see an example of Inverse Kinematics solving and visualization:

```bash
python main.py
```

The script will:
1. Initialize the arm parameters (link lengths).
2. Ask the arm to reach a specific $(x, y)$ target at a certain orientation.
3. Compute and display the two mathematical solutions (up & down elbows).
4. Launch a matplotlib window to visually demonstrate the configurations. Close the first window to see the second solution.

## Files
- `kinematics.py`: Contains the `Planar3LinkArm` class with all the math logic.
- `main.py`: Example script to execute and visualize the IK/FK.
- `requirements.txt`: Python package dependencies.
