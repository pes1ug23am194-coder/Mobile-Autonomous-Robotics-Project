# Red/Green Ball Detection + 6-DOF Robotic Arm

**Mini Project | Computer Vision + Robotics**

## Project Overview

A complete pipeline that:
1. Detects **red and/or green balls** in real-time using HSV filtering + contour detection
2. Estimates **3-D position** (X, Y, Z in cm) of each ball
3. Solves **6-DOF Inverse Kinematics** (Damped Least Squares / Jacobian method)
4. Sends **joint angles** to a simulated Gazebo arm, ROS2 controller, or real serial arm
5. Provides a **tkinter GUI** with live controls and joint readout

---

## Directory Structure

```
ball_arm_project/
├── ball_detector.py      ← HSV detection, distance estimation, annotation
├── ik_solver.py          ← 6-DOF IK (Jacobian pseudo-inverse + DH params)
├── arm_controller.py     ← IK → serial / ROS2 / simulation bridge
├── main_app.py           ← Main GUI application (tkinter + OpenCV)
├── ball_detector_node.py ← ROS2 Node wrapper for detection + control
├── arm_6dof.urdf         ← 6-DOF arm model for Gazebo (fixed camera)
├── launch_sim.py         ← ROS2 launch file (Gazebo + controllers)
├── test_standalone.py    ← Full test suite (no hardware needed)
└── arm_config.yaml       ← DH params, joint limits, camera calibration
```

---

## Setup (WSL2 / Ubuntu)

### 1. Install system dependencies
```bash
sudo apt update
sudo apt install python3-pip python3-tk libgl1-mesa-glx -y
pip3 install opencv-python numpy pyserial
```

### 2. (Optional) ROS2 Jazzy + Gazebo Sim
```bash
# Install ROS2 Jazzy: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-robot-state-publisher
pip3 install rclpy
```

### 3. (Optional) For GUI display in WSL2
```bash
# Install VcXsrv on Windows, then in WSL:
export DISPLAY=$(cat /etc/resolv.conf | grep nameserver | awk '{print $2}'):0
export LIBGL_ALWAYS_INDIRECT=1
```

---

## Running

### Quick Demo (no hardware, no ROS)
```bash
python3 main_app.py
# Webcam opens; GUI panel appears
# Press 'r'=red only, 'g'=green only, 'b'=both, 'a'=toggle arm, 'h'=home, 'q'=quit
```

### With ROS2 + Gazebo Sim (Ubuntu WSL)
1.  **Source ROS2 Environment**:
    ```bash
    source /opt/ros/jazzy/setup.bash
    ```
2.  **Launch Gazebo & Robot**:
    ```bash
    python3 launch_sim.py
    ```
3.  **Run Main Control App** (in a new terminal):
    ```bash
    python3 main_app.py --backend ros --arm-enabled
    ```

### Run tests
```bash
python3 test_standalone.py
```

---

## Keyboard Shortcuts (in video window)

| Key | Action |
|-----|--------|
| `q` | Quit |
| `r` | Detect red only |
| `g` | Detect green only |
| `b` | Detect both |
| `a` | Toggle arm movement on/off |
| `h` | Send arm to home position |

---

## Algorithm Details

### 1. Ball Detection Pipeline
```
BGR Frame
  │
  ▼
HSV Conversion  (cv2.cvtColor BGR→HSV)
  │
  ▼
Color Masking   (cv2.inRange with dual ranges for red)
  │
  ▼
Morphological ops  (OPEN to remove noise, CLOSE to fill holes)
  │
  ▼
Contour detection  (cv2.findContours RETR_EXTERNAL)
  │
  ▼
Filter: area > min_radius², circularity > 0.10
  │
  ▼
minEnclosingCircle → centroid (cx, cy), radius
  │
  ▼
Distance = focal_length × real_radius / radius_px
  │
  ▼
3-D coords via pinhole camera model
```

### 2. HSV Ranges

| Color | H range | S range | V range |
|-------|---------|---------|---------|
| Red   | 0–10 **and** 170–180 | 120–255 | 70–255 |
| Green | 40–85 | 70–255 | 70–255 |

Red requires **two masks** because hue wraps around 0°/180° in OpenCV.

### 3. Distance Estimation
```
distance_cm = focal_length_px × (ball_diameter_cm / 2) / radius_px

Calibrate focal_length_px once:
  - Hold ball at known distance D cm
  - Measure radius in pixels R
  - focal_px = R × D / (diameter/2)
```

### 4. IK Solver — Damped Least Squares Jacobian
- Numerical Jacobian via central differences (δθ = 1×10⁻⁵ rad)
- Error vector: [Δx, Δy, Δz, Δωx, Δωy, Δωz]
- Update: `dq = Jᵀ (J Jᵀ + λ²I)⁻¹ e`  (Levenberg–Marquardt)
- Joint limits clamped at each iteration
- Convergence: position error < 0.1 cm, orientation error < 0.01 rad

### 5. DH Parameters (default — replace with your arm's measurements)

| Joint | d (cm) | a (cm) | α (rad) |
|-------|--------|--------|---------|
| 1 Base  | 15 | 0  | π/2  |
| 2 Shoulder | 0 | 14 | 0 |
| 3 Elbow | 0 | 14 | 0 |
| 4 Wrist roll | 0 | 0 | π/2 |
| 5 Wrist pitch | 12 | 0 | -π/2 |
| 6 End-eff | 6 | 0 | 0 |

---

## Error Handling

| Situation | Behaviour |
|-----------|-----------|
| No ball detected | Arm stays still; status shows "No ball — arm idle" |
| Low confidence (< 40%) | Detection skipped, arm not moved |
| Target out of workspace | `ArmError` raised; logged; arm stays at current position |
| Serial port unavailable | Falls back to simulation mode automatically |
| IK non-convergence | `ArmError` after 200 iterations; logged; safe stop |
| Camera disconnected | Warning logged; 50ms sleep; retry next frame |

---

## Viva Quick Reference

**Q: Why HSV instead of BGR/RGB for color detection?**
A: HSV separates hue (color type) from saturation and value (lighting). This makes detection robust under varying illumination — a red ball under dim light still has the same hue, just lower V.

**Q: Why does red need two masks?**
A: In OpenCV's HSV, hue is 0–180°. Red sits at 0° and also wraps around to ~170–180°. A single range would miss one half of the red spectrum.

**Q: What is circularity and why use it?**
A: Circularity = 4π × area / perimeter². A perfect circle = 1.0. We threshold at 0.10 to reject lines/noise while allowing non-circular objects (cubes, cylinders) to be detected as requested.

**Q: What is Denavit-Hartenberg convention?**
A: A standard 4-parameter representation (θ, d, a, α) of each joint's transformation. It lets you build the arm's forward kinematics as a product of 4×4 homogeneous matrices.

**Q: What is the Jacobian in IK?**
A: The Jacobian J maps joint velocities to end-effector velocities (J × dq = dx). For IK we invert this: dq = J⁺ × Δx using pseudo-inverse (or damped least squares for stability near singularities).

**Q: What is Levenberg-Marquardt damping?**
A: Near singularities, J becomes ill-conditioned and the pseudo-inverse gives huge joint jumps. Adding λ²I to the denominator (JJᵀ + λ²I)⁻¹ regularises the solution, trading accuracy for stability.

**Q: How does distance estimation work?**
A: Using the pinhole camera model: distance = f × r_real / r_pixels, where f is the focal length in pixels (calibrated once), r_real is the known ball radius in cm, and r_pixels is the measured radius in the image.

**Q: What novelty did you add?**
A: (1) Multi-ball detection and tracking, (2) 3-D coordinate recovery (not just 2-D centroid), (3) Full 6-DOF IK with DH parameterisation, (4) Three output backends (simulation/serial/ROS2), (5) Real-time GUI with joint angle visualisation, (6) HSV calibration tool.
