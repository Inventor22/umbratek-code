# UTRA 6-1000: ROS 2 Jazzy bridge, Phase 1

**Use the real arm for observation only.** Keep Box-OS at `stage7-r21` (`03d6a4da`).
Do not enable the motors. Do not change the brakes, settings or firmware.
The ROS stop service is **not** an emergency stop.

| Launch file | Data source | Execution |
| --- | --- | --- |
| `utra_description display.launch.py` | Joint State Publisher sliders | None. No network driver. |
| `utra_moveit_config demo.launch.py` | `ros2_control` mock at `compact_rest` | MoveIt and the mock joint trajectory controller only |
| `utra_hardware live_twin.launch.py` | Box-OS status at 100 Hz | None by default |
| `utra_moveit_config live_monitor.launch.py` | The same status and the MoveIt planning scene | Disabled |

## Install and build

Use WSL2 Ubuntu 24.04. Use WSLg for RViz2. Run `wsl.exe -d Ubuntu` from the repository root in PowerShell.

1. Install the [official ROS 2 apt source for Ubuntu Noble](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
2. Install the packages in Ubuntu.

```bash
sudo apt-get update
sudo apt-get install ros-jazzy-desktop ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-moveit ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions python3-rosdep build-essential cmake
```

3. Build as the normal user. Use Ubuntu's Python, not a virtual environment.

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=6
nice -n 10 colcon build --parallel-workers 6 --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

The build installs the STL files from `scripts/model` in the `utra_description` package.
Keep the repository layout when you build. The installed model does not need the source files.
`link_6`, `flange` and `tool0` coincide for a zero tool offset. The cart includes the NTRO enclosure.
The center of the floor collision box is at `z = -0.73494 m`.

## PowerShell shortcuts

Run one line from the repository root after the build. Do not mix mock and measured states in one ROS domain.

```powershell
# Offline MoveIt demo
wsl.exe -d Ubuntu -e bash -c 'cd ros2_ws && source install/setup.bash && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST exec ros2 launch utra_moveit_config demo.launch.py'
# Live RViz twin
wsl.exe -d Ubuntu -e bash -c 'cd ros2_ws && source install/setup.bash && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST exec ros2 launch utra_hardware live_twin.launch.py read_only:=true'
# Live MoveIt monitor
wsl.exe -d Ubuntu -e bash -c 'cd ros2_ws && source install/setup.bash && ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST exec ros2 launch utra_moveit_config live_monitor.launch.py'
```

## Start one mode

In each new Ubuntu terminal, go to `ros2_ws`. Load the workspace. Limit ROS discovery to this PC.

```bash
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

**Offline planning:** Run `ros2 launch utra_moveit_config demo.launch.py`.
`ros2 launch utra_hardware mock_bringup.launch.py` starts the same demo.
In RViz, select `manipulator`. Move the goal marker. Select **Plan**. Inspect the path.
Select **Execute** to move the mock. The mock has no Ethernet connection.
`home`, `zero` and `compact_rest` are model states, not instructions for the real arm.

For the sliders only, run `ros2 launch utra_description display.launch.py`.
Add `include_cart:=false` to hide the cart. Close the Joint State Publisher window to exit.

**Live twin:** Run one of these commands. Add `rviz:=false` for a headless session.

```bash
ros2 launch utra_hardware live_twin.launch.py read_only:=true robot_ip:=192.168.1.43
ros2 launch utra_moveit_config live_monitor.launch.py read_only:=true robot_ip:=192.168.1.43
```

The hardware plugin reads TCP `30002` only. For the optional 10 Hz configuration report on `30003`,
add `read_config:=true` to `live_twin.launch.py`. Neither report socket sends requests.
The joint state broadcaster publishes radians, filtered radians per second and newton meters.
RViz uses TF for the measured arm. MoveIt updates its collision scene at a lower rate.

In a second terminal, run `ros2 topic hz /joint_states`. Expect about 100 Hz.
Run `ros2 topic echo /utra/status --once`. Check `read_only`, `err_code`, `war_code` and `status_age_ms`.
Use **Ctrl+C** to stop the launch. In read-only mode, shutdown sends no command.

The driver rejects incomplete or non-finite reports. It marks stale data after 100 ms.
It holds the last valid pose during a short reconnect. Do not use that pose as a fresh measurement.
After 1 s without valid data, ROS takes the driver offline. This does not stop the arm.
Restore the status stream and restart the launch.

WSL can report that FIFO scheduling is unavailable. This is not a real-time controller.
The offline MotionPlanning panel can report that `/recognize_objects` is unavailable.
The demo uses static geometry. It does not use object recognition.

## Test without the arm

Stop other local simulators first. The test peer must bind `127.0.0.1` ports `502`, `30002` and `30003`.
Run these commands in `ros2_ws` after the build:

```bash
nice -n 10 colcon test --parallel-workers 6 --return-code-on-test-failure
colcon test-result --verbose
```

The offline test moves joint 1 from -35 to -30 degrees. It checks the MoveIt result, the controller result,
the measured mock pose and the path against the arm, cart and floor.

The live launcher and the driver reject `read_only:=false` unless `robot_ip:=127.0.0.1`.
Only the loopback command transport can open TCP `502`. Use it only with the test peer.
The controller manager hosts `utra_trajectory_bridge` so the action and the hardware share one connection.
Read-only mode refuses position controller claims, action execution and all six services.

- `/utra_controller/follow_joint_trajectory`: The bridge checks all six joint limits, speeds and times.
  It removes redundant points on straight segments. It sends one `MOVEJ_P2P` at a time.
  It limits speed to 0.20 rad/s and acceleration to 0.40 rad/s^2.
  It waits for an empty queue and two fresh, settled reports. It does not stream setpoints.
- `/utra/stop`, `/utra/pause`, `/utra/resume`: `std_srvs/srv/Trigger`.
- `/utra/set_freedrive`: `std_srvs/srv/SetBool`.
- `/utra/set_collision_sensitivity`, `/utra/set_teach_sensitivity`: `utra_hardware/srv/SetSensitivity`.
  Use levels 0 to 5 for collision sensitivity. Use 0 or 80 to 115 for teach sensitivity.

Cancel, execution failure, a stale stream or hardware shutdown requests STOP (`0x25`, state 4) on the mock.
The bridge reports a missing acknowledgment. It never repeats a motion request.

## Phase 2

Continuous motion needs a separate timed streaming interface. Do not send the sampled MoveIt trajectory
as a 400 Hz sequence of point moves. First test clock synchronization, queue bounds, loss of ownership,
missed deadlines and stop distance on a simulator. Keep physical execution disabled pending a separate review.
