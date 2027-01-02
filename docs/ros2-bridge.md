# UTRA 6-1000: ROS 2 Jazzy bridge

**Use the real arm for observation only.** Keep Box-OS at `stage7-r21` (`03d6a4da`).
Do not enable the motors. Do not change the brakes, settings or firmware.
The ROS stop service is **not** an emergency stop.

| Launch file | Data source | Execution |
| --- | --- | --- |
| `utra_description display.launch.py` | Joint State Publisher sliders | None. No network driver. |
| `utra_moveit_config demo.launch.py` | `ros2_control` mock at `compact_rest` | MoveIt and the mock joint trajectory controller only |
| `utra_moveit_brain moveit_brain.launch.py` | Joints, tool and zones in each [Brain v1](brain-interface.md) request | Path proposals only. No RViz, controller manager or driver. |
| `utra_hardware live_twin.launch.py` | Box-OS status at 100 Hz | None by default |
| `utra_moveit_config live_monitor.launch.py` | The same status and the MoveIt planning scene | Disabled |

## Install and build

Use WSL2 Ubuntu 24.04. Only the graphical examples need WSLg. The panel and its integration test need the
SDK submodule: run `git submodule update --init` from the repository root in PowerShell, then `wsl.exe -d Ubuntu`.

1. Install the [official ROS 2 apt source for Ubuntu Noble](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
2. Install the packages in Ubuntu.

```bash
sudo apt-get update
sudo apt-get install ros-jazzy-desktop ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-moveit ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy \
  build-essential cmake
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

## Headless MoveIt brain for the Jog Panel and Foreman

After building, run these lines in **three separate PowerShell windows** from the repository root.
Leave Box-OS off. Stop the stub or any other brain on port 8770 first.

```powershell
wsl.exe -d Ubuntu -e bash -c 'cd ros2_ws && source install/setup.bash && exec ros2 launch utra_moveit_brain moveit_brain.launch.py'
python tools\utra_sim.py
python scripts\jog_server.py --sim --brain http://127.0.0.1:8770
```

`--sim` selects the panel's offline mode; it does **not** start the simulated controller. To prevent even a
first-run three.js download, add `--no-three-download` (the 3D view then needs the cached files).
Open [the Jog Panel](http://127.0.0.1:8765). Check [status](http://127.0.0.1:8765/api/status):
`simulated` and `brain.ok` should be true and `brain.brain` should read `moveit2-jazzy 1`.

In **Program**, add a **Planned move** to a taught target. **Dry run** checks a fresh proposal without sending
motion. **Run** on the enabled simulator asks again from the measured joints. Look for `moveit2 OMPL` in
the run log. Dragging the shadow arm and pressing **Move** still requests a direct joint move, not a detour.

**Foreman** is a separate app. Run `python -m foreman` in its own environment. Use a simulated Jog Panel
configured with the same brain URL; if Foreman launches the panel, use that panel instead of starting a second
one. Foreman uses the [Program API](programs.md), not port 8770. A step such as
`{"type":"move","kind":"planned","target":"C"}` takes the same route from either client.
This brain advertises no learned skills.

The launch runs `robot_state_publisher`, `move_group` with trajectory execution disabled, and
`utra_moveit_brain_node`. ROS discovery is local, on a separate domain (`domain_id:=91` by default).
Keep other MoveIt instances out of that domain. The HTTP server accepts loopback only, rejects browser
`Origin` headers, and defaults to `host:=127.0.0.1 port:=8770` (`--host` and `--port` on the node).
If you change the port, change `--brain` to match. Use **Ctrl+C** in each window to quit.

On each request the brain replaces its oriented boxes and the tool attached to `link_6`. A zone omitted
because its interlocks hold is removed even when the cell revision hasn't changed. A dry run assumes
interlocks will hold. The boxes include the requested margin plus 5 mm per face (normally 15 mm total).
OMPL's RRTConnect plans between the supplied joint configurations. The brain checks shortcuts with the
panel's continuous capsule model and returns at most 64 waypoints, never timed controller commands.
The spine independently checks the entire path, freshness and interlocks, limits speed and supervises
each segment. A refusal or timeout never falls back to a direct move. Rebuild after changes to the shared
protocol, model or collision data: the ROS package installs its own copies.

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
The brain test launches its own panel and planner on `127.0.0.1:18765` and `127.0.0.1:18770`,
with a separate simulated controller on `127.0.0.96`.
Run these commands in `ros2_ws` after the build:

```bash
nice -n 10 colcon test --parallel-workers 6 --return-code-on-test-failure
colcon test-result --verbose
```

The offline test moves joint 1 from -35 to -30 degrees. It checks the MoveIt result, the controller result,
the measured mock pose and the path against the arm, cart and floor.
The brain test checks the HTTP contract, a rotated post that blocks the direct move, the spine's acceptance
of the detour, the direct path after the guard opens, tool removal, and a real program's dry and simulated runs.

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
