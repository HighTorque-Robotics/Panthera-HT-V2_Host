# Panthera-HT Host

[简体中文](README.md) · English

Control the Panthera-HT six-axis robotic arm and gripper from a browser. Guide the arm by hand to teach waypoints, play back trajectories, run SDK scripts, and follow the robot’s movements in a 3D view. Use Demo mode to explore the interface without hardware.

![Panthera-HT Host interface overview](images/00.png)

## Installation and startup on Ubuntu

### 1. Prepare the environment

Install Git and either Miniconda or Anaconda. If you already have the project, open a terminal in the repository root. Otherwise, clone the repository.

```bash
git clone https://github.com/HighTorque-Robotics/Panthera-HT-V2_Host.git
cd Panthera-HT-V2_Host
```

Run the remaining commands from the repository root. Check that Conda is available and make the scripts executable.

```bash
conda --version
chmod +x install_oneclick.sh install.sh backend.sh frontend.sh
```

### 2. Choose an installation method

**Option A · First installation or motor SDK not yet installed**

```bash
./install_oneclick.sh
```

The script creates a `panthera` environment with Python 3.10 or updates the existing environment. It installs system dependencies, the matching motor SDK, dependencies for the high-level library and backend, and Node.js. It then builds the frontend.

- Before you start, check that [motor_whl](panthera_python/motor_whl) contains the matching `hightorque_robot 6.1.1` wheel.
- By default, the installer uses `sudo` to install system dependencies and adds a udev rule that gives all local users access to `ttyACM*` devices.

**Option B · Motor SDK and high-level library already configured using the [Python SDK guide](panthera_python/README.md)**

Run `conda env list` to confirm that the `panthera` environment exists. If you use a different name, run `export PANTHERA_ENV_NAME=your_env_name` first. The startup scripts also use this variable.

```bash
./install.sh
```

This script installs the Host dependencies and builds the frontend. It keeps your existing SDK installation.

Both methods install system dependencies by default.

### 3. Verify the installation and start Demo mode

```bash
conda run -n "${PANTHERA_ENV_NAME:-panthera}" python -c "import flask, flask_socketio, pinocchio, scipy; print('OK')"
./backend.sh --demo
```

Open [http://localhost:5000](http://localhost:5000) and confirm that **Robot Connection** shows `Demo Mode`. Drag a joint slider and click `Send Position`. The model should move to the new position. Press `Ctrl+C` in the terminal to stop the demo.

If Python reports that `flask` is missing, check the environment name and rerun `./install.sh`.

### 4. Connect the physical robot

> **The backend controls the physical robot by default.** Clear the robot’s workspace and check power, communication, and gripper settings before startup. `Disconnect` only disconnects the browser. It cannot stop the robot in an emergency.

Check `gripper_installed` and the motion limits in [Follower.yaml](panthera_python/robot_param/Follower.yaml). Verify that `canport_id`, the motor count, and motor IDs in the [motor configuration](panthera_python/robot_param/motor_param/6dof_Panthera_params_follower.yaml) match the wiring.

Verify that Python can import the motor SDK.

```bash
conda run -n "${PANTHERA_ENV_NAME:-panthera}" python -c "import hightorque_robot; print('SDK OK')"
```

#### Position the arm and calibrate the motor zero points

Stop the backend and any other control programs. Position all six joints of the physical arm as shown below, fully close the gripper, and keep the robot still.

![Zero position for the six arm joints and gripper](images/zero.png)

Once you have confirmed the pose, run [0_robot_set_zero.py](panthera_python/scripts/0_robot_set_zero.py) from the repository root. **The script immediately saves the current motor positions as zero. Do not run it in any other pose.**

```bash
conda run --no-capture-output -n "${PANTHERA_ENV_NAME:-panthera}" python panthera_python/scripts/0_robot_set_zero.py
```

Check that the terminal reports positions close to `0 rad` for all six joints and the gripper. Press `Ctrl+C` and wait for the calibration script to exit.

#### Start the backend in live mode

```bash
./backend.sh
```

Confirm that the joints and gripper hold their current positions in **Position** mode. The backend aborts startup if feedback is invalid or the measured positions exceed the startup limits.

![Robot Connection status and device information](images/01.png)

## Operating the robot

### Switch control modes

![Control Mode selector](images/02.png)

Select a mode under **Robot Connection → Control Mode**. When you switch back to `Position`, the backend uses the measured joint positions and gripper opening to hold the current pose.

| Mode | Arm joints | Gripper |
| --- | --- | --- |
| Position | Set target positions and speed in Joints | Set the opening independently |
| Gravity | Gravity compensation for hand-guided teaching | Released for manual adjustment |
| Gra+Fri | Adds friction compensation to reduce resistance during hand guidance | Released for manual adjustment |
| Impedance | Uses the joint positions at mode entry as targets and yields to external forces | Gently holds a target opening of 1.0 rad |

### Joints · Position control

![Joints panel in Position mode](images/03.png)

- **Preview and send** — Drag a slider to see a preview or enter a target value directly. The main model follows measured robot motion. Click `Send Position` to send only the targets you changed.
- **Angle units and speed** — Switch joint angles between `rad` and `deg`. The gripper always uses radians. `Velocity` sets the speed for the next command. It defaults to 0.6 rad/s and ranges from 0.1 to 1.3 rad/s.
- **Immediate actions** — `Zero Arm` moves only the six arm joints to zero. `Close Gripper` closes only the gripper. Both take effect immediately without clicking `Send Position`.
- **⚠️ Collision warning** — Watch the preview as you drag. If any parts of the model intersect, adjust the target before sending it. A collision can stall a joint.

### Waypoints · Teaching and playback

![Waypoint list and playback controls](images/04.png)

1. Move to the desired pose in `Position`, or guide the joints by hand in `Gravity` or `Gra+Fri`. Adjust the gripper, then click `+ Add Current` to record the measured joint angles and gripper opening (`G`).
2. Record 2–6 waypoints. The time in each row is the planned travel time from that point to the next. The backend extends it as needed based on travel distance and the speed and acceleration limits of the joints and gripper. The last point has no outgoing segment.
3. Check that the path is clear, then click `Run Trajectory`. The arm moves from its current pose to the first point, then plays back the joint and gripper movements together. There is no need to return to zero first. Use `Move to Point 1` to move to the first point separately.

`Stop` stops playback. `Clear` removes all waypoints. Waypoint controls are unavailable in `Impedance` mode.

### Scripts · SDK examples

![Script selection, run controls, and output](images/05.png)

The panel reads directly from [panthera_python/scripts](panthera_python/scripts) and lists [nine selected scripts](Panthera_digital_twin-main/backend/script_catalog.py). They cover joint PD control, position and velocity control, velocity control, MoveJ, two interpolation methods, sinusoidal trajectories, and MoveL translation and rotation.

Select a script and click `Run`. View its output under `Output` and use `Refresh` to reload the list. Before running a script on hardware, check its target positions, speeds, and gripper actions.

When a script finishes normally or you click `Stop`, the backend returns to `Position` and holds the current joint positions and gripper opening. If `Retry hold` appears, the hold failed. Check the robot, feedback, and limits before retrying.

## 3D view and live status

![3D model and Instant Status panel](images/06.png)

- **3D view** — Drag with the left mouse button to orbit and use the scroll wheel to zoom. Hover over a link to see a glowing yellow outline. Click to keep it selected. The red dot marks the end-effector position. The model interpolates between measurements during automatic motion and follows feedback directly during hand guidance.
- **Toolbar** — `Visual`, `Collision`, `Axes`, and `Shadow` toggle the visual model, collision geometry, coordinate axes, and shadows. Use `Files` to load a model and `Structure` to inspect how links and joints connect. Hover over controls for tips in English.
- **Instant Status → End Effector** — View the end-effector position and orientation. In Impedance mode, you can also see estimated external forces and torques.
- **Instant Status → Joint** — Click `J1`–`J6` or `Gripper` to plot velocity, torque, and angle change. `MOS temp` shows each motor driver’s temperature in °C. A dash (`—`) appears if the reading has not updated for more than one second.

## Settings and maintenance

| Setting | Where to adjust it |
| --- | --- |
| Position mode acceleration | `POSITION_MOVE_ACCELERATION` and `GRIPPER_MOVE_ACCELERATION` in [backend/app.py](Panthera_digital_twin-main/backend/app.py) both default to 0.8 rad/s². The joints and gripper both use position, velocity, and acceleration commands. |
| Impedance gains | `impedance_K` (stiffness) and `impedance_B` (damping) in [backend/app.py](Panthera_digital_twin-main/backend/app.py), in J1–J6 order. |

Restart the backend after editing `app.py`. For frontend development, run `./frontend.sh` in another terminal and open [http://localhost:3000](http://localhost:3000). To update the page served on port 5000, run `npm run build` in the [frontend directory](Panthera_digital_twin-main/frontend), then refresh the browser.
