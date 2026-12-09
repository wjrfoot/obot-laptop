# OBot Laptop

## Camera telemetry dashboard

Build `obot` and run `obot-view2cams` (or `bin/obot-view2cams` from this
repository). The combined camera window starts maximized; it can
still be restored or resized. The dashboard appears below the rear view. Click
`POSITION` to choose Odom or Map; unavailable or stale transforms are
shown as unavailable, never substituted with another frame. Click
`RESET ORIGIN` to zero the selected frame **for display only**. Odom and Map
keep independent origins until the viewer exits. This does not reset ROS
odometry or modify TF. If TF is unavailable or stale, reset is refused.

The motion command comes from `/diff_drive_controller/cmd_vel`; actual
motion is the wheel-odometry estimate from `/diff_drive_controller/odom`,
not a measurement of ground speed. Wheel RPM comes from `/joint_states`,
matched by joint name. For operator clarity, the left wheel's displayed sign
is inverted; the right wheel retains its joint sign. The `/joint_states`
data itself is unchanged. DC bus voltages are
motor-controller measurements, not battery-voltage measurements. The panel
does not control motors and does not replace collision avoidance or an E-stop.

The OBot-2 watchdog must run the version publishing
`/obot2/watchdog/bus_voltage/left`, `/obot2/watchdog/bus_voltage/right`
(`std_msgs/Float32`) and `/obot2/watchdog/health` (`std_msgs/String`).
Until that version is installed and running on the robot, those fields
show `--` and `No Data`. Its health is `NORMAL`, `RECOVERING`, `FAULT` or
`NO_DATA`; normal requires fresh CAN, heartbeat and error telemetry for both
controllers. Values disappear after the configured freshness timeout.
Existing passive-monitor topics can instead be selected with the voltage
topic parameters, but must be configured for the correct robot node IDs.

ROS parameters can be supplied with `--ros-args -p`, for example:

    ros2 run obot view2cams --ros-args -p telemetry.stale_timeout_s:=3.0 -p telemetry.robot_frame:=base_link

Parameters include `telemetry.enabled` (default true), `telemetry.refresh_hz`
(5.0), `telemetry.stale_timeout_s` (2.0), `telemetry.command_topic`,
`telemetry.odom_topic`, `telemetry.joint_states_topic`, `telemetry.odom_frame`
(`odom`), `telemetry.map_frame` (`map`), `telemetry.robot_frame` (`base_link`),
`telemetry.default_position_source` (`odom`), `telemetry.left_joint`,
`telemetry.right_joint`, `telemetry.left_voltage_topic`,
`telemetry.right_voltage_topic`, and `telemetry.health_topic`. Joint defaults
are `left_drive_wheel_joint` and `right_drive_wheel_joint`.

To check the dashboard without moving the robot, start the viewer, confirm
both camera feeds and guidance markers, compare the telemetry to the ROS
topics, select Map and verify unavailable transforms are reported, then reset
the Odom display origin and check that ROS odometry remains unchanged. Stop a
telemetry publisher to confirm its readings become stale. Test physical motion
only with appropriate safety precautions.

### OBot-2 watchdog routing discrepancy

On the inspected `pi-bot-2` deployment, `obot2_watchdog` published health
telemetry but no `/watchdog_lock` or `/cmd_vel_watchdog` topic. The running
`twist_mux` had joystick, motion-test, and navigation inputs but no configured
watchdog lock. This differs from the fail-closed watchdog-lock configuration
present in the robot repository. Investigate and reconcile the deployed
configuration separately before relying on the watchdog to inhibit motion.
The watchdog's motor fault monitoring and recovery should not be confused with
a verified ROS velocity-command lock.

### Camera motion controls

Point-and-click/point-and-turn is the preferred manual operating interface.
Operational testing found tank steering less satisfactory than anticipated;
the PS4 remains available as an optional alternative.

The combined application window is titled **USDA Spraybot Control Panel**.
The front camera is the primary view; its aspect ratio is preserved. The right
column is half the displayed front-camera width, with the rear camera in its
upper half-height region and telemetry below. The entire composite is uniformly
scaled to fit the available window. OpenCV/Qt handles window letterboxing and
reports mouse coordinates relative to the displayed image. `rear_scale` still
controls rear-camera size in
separate-window mode.

The compact lower strip retains three panels: **CLICK TO ADVANCE**, directional
hold-to-move, and spray. At the representative 640x480 camera input, the strip
uses the minimum practical 125-pixel height (about 21% of the combined
composite); it scales with the window rather than stretching telemetry or
distorting camera images. Controls are filled, rounded, and sized to their
labels where practical.

Available controls are neutral gray, hover is lighter, and pressed controls
appear recessed. The active motion command is blue; the selected SLOW, MEDIUM,
or FAST preset is green and is distinct from an active motion command. STOP
buttons remain enabled and red: subdued red while idle, bright red while
motion or spray is active, stopping, cancelling, or not confirmed idle because
feedback/communication is unavailable. Result messages use green for
completion, blue for progress, amber for cancellation/waiting, and red for
errors. Text remains available alongside color.

The telemetry column begins with the project identification and
**SPACEBAR — STOP ALL**, followed by operating and watchdog status, position and
heading, DC bus voltage, commanded/actual motion, wheel RPM, and the position
source selector. **RESET ORIGIN** and **CLEAR PATH** remain at the bottom.
**READY** requires fresh motion and spray feedback, normal watchdog health, and
a ready ClickDrive service; stale or missing feedback is shown as
**COMMUNICATION LOST**, not as confirmation that the robot is stopped.

With the viewer focused, the spacebar cancels viewer motion and requests
cancellation of all accepted spray goals, including goals from other clients.
This software stop is not a hardware emergency stop and cannot guarantee a
stop over a failed network. The visible front/rear orientation and calibrated
overlays are drawn in camera coordinates before the composite is resized.
OpenCV/Qt maps mouse events through its window letterboxing to image coordinates;
the viewer then maps them back to native front-camera pixels. Clicks outside the
image cannot select a target.
These presentation changes do not alter camera calibration or motion geometry.

The UI regression tests cover project/panel labels, telemetry visibility and
layout, multiple window sizes, camera aspect ratio and letterbox offsets,
native-pixel target selection, out-of-image clicks, button hitboxes and active
states, spray STOP warnings, and READY status with stale feedback. They use
mocked or synthetic inputs and do not send physical motion or spray commands.

Representative simulated-feed render at 1854x1011:

![view2cams UI preview with synthetic camera feeds](doc/view2cams-ui-preview.png)

Releasing a
direction, moving outside its button, or losing window focus requests a stop.
A directional press cancels the current click motion and waits for
acknowledgement before moving; canceled motions do not resume. The robot-side
motion node remains the sole publisher to its configured `twist_mux` input. A
short manual-command lease stops refreshing motion if the viewer or
communication stops. Joystick priority and the deployed watchdog behavior are
unchanged.

Viewer movement requests use one-use permits issued by the robot and expiring
on its monotonic clock. Before its first motion, a new viewer waits for a
stop acknowledgement; STOP and manual release invalidate outstanding
permits. This avoids requiring synchronized laptop and robot wall clocks while
rejecting replayed, reordered and expired authorized movement requests. A stop request
is not a hardware emergency stop and cannot be guaranteed to arrive over a
failed network; directional movement also has a robot-side lease.

The matching `obot_msgs` service definitions must be built on both machines
before updating either endpoint; old and new `/click_drive` interfaces are not
compatible. Preserve the normal ROS network settings and use the clean laptop
build procedure below.

The shared SLOW, MEDIUM and FAST buttons select the configurable
`speed.slow_mps` (0.20), `speed.medium_mps` (0.50) and `speed.fast_mps`
(1.00) values. The viewer clamps commands to 0.20 m/s and 0.35 rad/s by
default; the robot may clamp them further. The speed line displays the
viewer-capped linear speed.
Rotation is calculated from wheel
separation as `2 * linear_speed / wheel_separation` and capped in rad/s.
Viewer parameters `directional.min_speed_mps` (0.2),
`directional.max_speed_mps` (2.5), `directional.default_speed_mps` (0.2,
retained for compatibility; initial selection is SLOW),
`directional.linear_limit_mps` (0.2), `directional.angular_limit_rps` (0.35),
and `directional.wheel_separation_m` (0.486) configure these values. The robot
node independently enforces `max_viewer_linear_speed` (0.2) and
`max_viewer_angular_speed` (0.35); changing only the viewer caps cannot raise
the robot-side limits. `directional.enable_motion` defaults to true; set it
false for a non-moving diamond. Existing `click.enable_motion` defaults to
false and controls click-to-drive separately. To enable click-to-drive, start
the viewer with `--ros-args -p click.enable_motion:=true` (alongside any
desired speed parameters).

On `ros-24`, both the repository and `~/bin/obot-view2cams` launchers enable
click-to-drive, set the viewer's linear limit and speed selection maximum to 1.0 m/s,
and set the center marker thickness to 4 pixels and height fraction to 0.4.
After updating the repository launcher, install it with:

    install -m 755 ~/Workspaces/obot_ws/bin/obot-view2cams ~/bin/obot-view2cams

The Pi's separate `max_viewer_linear_speed` limit must also permit the
requested speed. Selecting a target does not move the robot. TURN rotates
toward it and completes independently. GO-2 and GO-4 request fixed travel in
the current operator units; GO uses the front LiDAR distance minus the
configured standoff (`go.target_standoff_m`, default `1.0` m). Each GO turns
toward a selected target first, then drives without further confirmation; with
no target it drives along the current heading. LiDAR GO uses a fresh valid
measurement after turning and will not drive if it is unavailable. The
destination is fixed when driving starts and remaining distance uses odometry.
STOP interrupts either phase; the directional diamond takes priority over
click-to-drive. The robot motion controller must run the matching updated
implementation so it can confirm the result of the specific turn.
Automatic travel after a turn is authorized against that turn on the robot;
STOP invalidates the continuation even if an earlier completion response arrives
later. The continuation uses existing `ClickDrive` permit fields; if the
controller does not confirm support, automatic travel does not start. The
laptop and robot must use matching `ClickDrive` definitions.
An initial movement request from another client that has not yet reached the
robot when STOP is processed cannot be identified as having preceded that STOP.
Likewise, a global spray cancel cannot cancel another client's goal that the
action server has not yet received.
The selected camera feature is followed by a visual tracker; a lost track is
explicitly marked and is not retained as a valid target. Tracking is an
operator aid and does not apply automatic steering corrections.
`operator.units` is `m` by default; set it to `ft` for displayed linear
distance and velocity, fixed-distance GO buttons, telemetry, and remaining
travel readouts. Internally commands remain SI.
Press space while a viewer window has focus to request cancellation of viewer
motion and all currently accepted spray goals, including a PS4 goal. A
service-unavailable or cancellation failure is reported in the interface or
viewer log; the stop request is not a hardware emergency stop.

The front view's SPRAY panel labels each mode with its server-configured
duration and disables modes configured to `0.0` seconds. The STOP spray button
cancels the current viewer spray request; the space-bar stop also requests
cancellation of all accepted spray goals (including other clients). The
displayed valve state is the robot's commanded state, not physical position
feedback. Stale state shows UNKNOWN. The server accepts one spray at a time;
it can reject a request while another client owns an active spray.
Build the robot workspace's `obot_valve_interfaces` package before starting
the viewer. The launcher sources only that package's environment hook, then
the laptop workspace and its `obot_msgs` and `obot` hooks. If the interface is
unavailable, camera and motion functions remain available but the spray
panel reports DEPENDENCY MISSING.

Both workspaces contain a Python distribution named `obot`. Sourcing the full
robot workspace as an underlay while building the laptop workspace can record
that underlay in the generated laptop setup; if the robot distribution is
found first, the viewer's entry-point loader fails with `StopIteration`. Build
the laptop workspace from a fresh shell with only ROS sourced, as in the
Build section below. The launcher uses the laptop `local_setup.bash` to avoid
following a stale generated underlay chain and explicitly prioritizes the
laptop packages even when the calling shell already sourced the robot.

The robot-side motion node now uses measured odometry for DRIVE remaining
distance, final-approach speed transition (`final_approach_distance_m`,
`final_approach_speed_mps`), and DRIVE completion. Motion requests still use a
short ROS-time deadline, so robot and laptop clocks must be synchronized; late
requests are rejected. On 2026-11-23, live operational testing on OBot-2
confirmed that valve controls, directional diamond, TURN/STOP/GO, and speed
selection worked as expected. This is the operator's reported result for that
test, not a certification of all operating conditions.

### Filtered LiDAR scan

The optional scan-filter launch reads `/scan` and publishes `/scan_filtered`;
it does not alter `/scan` or the viewer's LiDAR input. After building with the
clean laptop procedure below, start it in the normal robot-network environment:

    source /opt/ros/jazzy/setup.bash
    source ~/Workspaces/obot_ws/install/local_setup.bash
    source ~/Workspaces/obot_ws/install/obot/share/obot/package.bash
    ros2 launch obot obot_scan_filter.launch.py

The standard `laser_filters/LaserScanAngularBoundsFilterInPlace` uses the
editable `src/obot/config/scan_filter.yaml`. It masks angles strictly between
0.436332 and 2.792527 radians in the laser frame, with angle wrapping enabled.
With the verified +90-degree laser yaw, this is the rear sector, retaining
approximately 225 degrees centered near robot forward. Masked ranges are NaN
and their intensities are zero. The timestamp, frame, scan geometry, and
sample counts remain unchanged. Editing the configuration requires restarting
the filter; for a non-symlink install, rebuild to install changes.

On 2026-11-23, ten paired live OBot-2 scans had 1,800 samples each. All 6,750
rear-sector samples were masked, all 11,250 samples outside the sector were
unchanged, and 2,814 valid returns remained within 30 degrees of forward.
The installed SLAM Toolbox 2.8.3 Karto code excludes NaNs from valid scan
points, scan-matching offsets, and occupancy-grid rays. This is a source
inspection, not a live SLAM test; SLAM Toolbox and Nav2 are not configured by
this launch.

### Initial SLAM mapping

With OBot-2 running and the laptop on the robot ROS network, build using the
clean laptop procedure below, then install and run the operator launcher:

    install -m 755 ~/Workspaces/obot_ws/bin/obot-slam ~/bin/obot-slam
    obot-slam

It starts the scan filter, the Jazzy SLAM Toolbox asynchronous mapping
lifecycle node, and RViz. Use `obot-slam rviz:=false` to omit RViz. Stop the
launch with Ctrl-C when started in a terminal. Do not start a second filter
or mapper while the launch is running; only one publisher should own `/map`
and the `map` to `odom` transform.

Parameters are in `src/obot/config/obot_slam.yaml`, based on the installed
Jazzy asynchronous defaults. RViz uses `src/obot/rviz/obot_slam.rviz`. The
launch does not save a map automatically or start navigation. Mapping quality
and loop closures require a separate manual driving test.

### LiDAR operator overlay

The front-camera image retains the centerline and clearance markers, but no
longer shows center, left, or right distance readouts. Nearby
returns in the robot-width forward corridor are grouped into localized colored
rings and projected horizontally by bearing through the available fisheye
calibration. Multiple groups can be shown at once; red takes precedence at or
below the danger threshold, and yellow marks returns within the warning
threshold. The defaults are 1.0 m (red) and 2.0 m (yellow). The center distance
used by GO is measured forward from the configured bumper plane, not from the LiDAR.
Each ring displays its measured distance in the selected operator units.
`obstacle.min_diameter_fraction` and `obstacle.max_diameter_fraction` default
to 0.015 and 0.05 of the front-camera width; the maximum may not exceed 0.05.

The scanner points are transformed into `base_link` at the scan timestamp.
Returns behind the bumper plane are excluded rather than clamped to zero; this
avoids self-returns appearing as zero clearance, but may also hide a real
obstacle behind that plane. The default bumper reference is 0.30572 m forward
of `base_link` (0.260 m LiDAR position plus 0.04572 m to the leading edge).
Set `lidar.front_bumper_x_m` to match the actual mounting if it changes.

These indicators are visual aids only: they do not steer, avoid obstacles,
brake, or control the watchdog. Absence of a ring is not evidence that the path
is clear. Stale scans and unavailable transforms suppress obstacle rings and
are reported; the optional `LIDAR COVERAGE UNKNOWN` label flags a missing
10-degree bin in the forward half-plane, which is only a coarse coverage
indication. Sensor blind spots, reflective surfaces, field of view, and
obstacles outside the scan plane can prevent detection. Verify the mounting,
bumper reference, indicator bearings and threshold colors with known stationary
objects before relying on the display.

Relevant startup ROS parameters and defaults:

| Parameter | Default |
|---|---:|
| `lidar.enabled` | `true` |
| `lidar.topic` | `/scan` |
| `lidar.center_half_angle_deg` | `2.0` |
| `lidar.robot_width_m` | `0.5334` |
| `lidar.safety_margin_m` | `0.0762` per side |
| `lidar.warning_distance_m` | `2.0` |
| `lidar.danger_distance_m` | `1.0` |
| `lidar.stale_timeout_s` | `0.5` |
| `lidar.front_bumper_x_m` | `0.30572` |

The viewer requires the scan-frame transform to `base_link` at each scan's
timestamp and synchronized ROS clocks on the robot and laptop. Disable the
display with `--ros-args -p lidar.enabled:=false` if needed.

## Odometry path in RViz

The robot-side `obot_path_recorder` starts with `obot_base.launch.py` and
samples `/diff_drive_controller/odom` (`nav_msgs/msg/Odometry`). It publishes
the bounded trajectory on `/obot/path` (`nav_msgs/msg/Path`) at 2 Hz with
reliable, transient-local QoS. Its defaults are 0.05 m, 0.15 rad, and 10,000
poses; configure `minimum_distance_m`, `minimum_angle_rad`, `max_points`,
`publish_rate_hz`, `odom_topic`, and `path_topic` as ROS parameters on the
recorder. The startup defaults are in
`obot_bringup/config/path_recorder.yaml`; supply an alternative file with
`ros2 launch obot_bringup obot_base.launch.py path_recorder_config:=/absolute/path/to/parameters.yaml`.
These parameters are read at startup. Invalid values prevent the recorder
from starting.

After building and deploying the robot-side changes, build `obot_description`
on the laptop and open the separate RViz profile:

    ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix obot_description)/share/obot_description/rviz/obot_path.rviz"

The profile keeps the Grid and uses the `odom` fixed frame and a yellow Path
display. To configure an existing RViz setup instead, add a Path display for
`/obot/path`, set reliability to Reliable and durability to Transient Local,
and set Fixed Frame to the odometry frame. Reduce any Odometry display's
history to one pose if arrows accumulate.

The viewer's **CLEAR PATH** button calls `/obot/clear_path`
(`std_srvs/srv/Trigger`) asynchronously. To clear manually:

    clear
    ros2 service call /obot/clear_path std_srvs/srv/Trigger '{}'

Clearing affects only recorded visualization history, not odometry, TF or the
dashboard's independent **RESET ORIGIN**. The next valid odometry pose starts
a new path. A changed odometry frame or a backward timestamp jump greater than
one second clears the prior path automatically.

ROS 2 software, firmware, utilities, and configuration used on the OBot development and operator laptop (`ros-24`).

This repository contains the laptop-side portion of the SprayBot/OBot system. Robot-side software running on `pi-bot-1` is maintained separately in the `obot-robot` repository.

## Platform

- Ubuntu 24.04
- ROS 2 Jazzy
- `ROS_DOMAIN_ID=5`
- CycloneDDS
- Development/operator computer: `ros-24`

## Repository Layout

- `src/obot` — OBot application nodes and launch files
- `src/obot_bringup` — laptop-side SLAM, localization, and Nav2 bringup
- `src/obot_description` — OBot URDF/Xacro and visualization configuration
- `src/obot_msgs` — OBot-specific ROS messages
- `firmware/cyd_spray_controller` — ESP32/CYD spray-controller and status-display firmware
- `firmware/esp32_spray_controller` — headless ESP32-WROOM-32 spray-valve controller firmware
- `maps` — saved SLAM maps
- `bin` — OBot operator, diagnostic, mapping, and test utilities
- `config/laptop` — portable laptop configuration templates
- `doc` — SprayBot installation documentation
- `systemd` — reserved for applicable service definitions

Generated colcon directories (`build`, `install`, and `log`) are not stored in Git.

## Robot Repository

Software that runs directly on the OBot Raspberry Pi is maintained separately:

https://github.com/wjrfoot/obot-robot

The robot repository contains the robot control bringup, ODrive/CAN integration support, robot-side diagnostics, watchdog, systemd configuration, and external dependency patches.

## CycloneDDS

The laptop uses CycloneDDS for ROS 2 communication.

The active CycloneDDS configuration is machine-specific because it identifies the Wi-Fi interface used for the OBot ROS network. The live configuration is therefore not stored in this repository.

A portable template is provided under:

`config/laptop/cyclonedds_wifi.example.xml`

Configure the appropriate network interface when installing the software on another laptop.

## CYD Spray Controller

**Development suspended indefinitely.** The CYD source and development
branches are preserved, but CYD operation and firmware are outside the
December 8, 2026 OBot-2 operational acceptance scope. Historical CYD
installation guidance, including the installation guide, does not authorize
firmware deployment or hardware integration.

The CYD firmware is located under:

`firmware/cyd_spray_controller`

The local firmware configuration containing Wi-Fi credentials is intentionally excluded from Git.

Use:

`firmware/cyd_spray_controller/include/config.example.h`

as the template for creating the local:

`firmware/cyd_spray_controller/include/config.h`

The CYD participates in the ROS 2 system through micro-ROS and provides status display and spray-valve control functionality.

## ESP32 Spray Controller (headless)

Firmware: `firmware/esp32_spray_controller`

Copy `include/config.example.h` to `include/config.h` (excluded from Git) and set, for each
network in `WIFI_NETWORKS`, the SSID, password, and the IP of the laptop running the agent. The
board tries the networks in order until one connects. Build and flash with
`pio run -e esp32-wroom32 -t upload`.

Start the micro-ROS agent on the laptop (UDP port 8888, `ROS_DOMAIN_ID=5`):

    ros2 launch obot micro_ros_agent.launch.py

Optional arguments: `port:=8888 domain_id:=5`.

### Optional PS4 joystick operation

On the inspected `ros-24` installation, `joy_ps4.service` is enabled and
starts `joy_node` automatically at boot with 20 Hz autorepeat. It is
independent of the viewer and steering launches. Those launches are started
manually; neither starts another joystick driver. The service is machine-local
and is not supplied in this repository. On another machine, install the ROS 2
Jazzy `joy` package, configure the ROS domain and CycloneDDS environment, and
install an appropriate joystick service or start one `joy_node` manually. Do
not run two drivers for the same controller. Check the service with:

    systemctl status joy_ps4.service
    systemctl is-enabled joy_ps4.service

To pair a PS4 DualShock controller, enable Bluetooth on the laptop, hold SHARE
and PS until the light flashes, then select **Wireless Controller** in the
desktop Bluetooth settings. Alternatively connect it by USB. Confirm that the
driver publishes `/joy` and the selected input device exists before operating.
Pairing or a running `joy_node` alone does not start a steering mixer.

For optional tank steering, source both workspaces and start the launch
manually:

    cd ~/Workspaces/obot_ws
    source /opt/ros/jazzy/setup.bash
    source ~/Workspaces/obot-robot/install/setup.bash
    source install/setup.bash
    ros2 launch obot obot_teleop.launch.py

It starts the tank mixer and a PS4 spray action client, not `joy_node` or a
separate rumble node. The action client provides valve and watchdog rumble.
Stop the launch with Ctrl+C. Circle, Square and Triangle spray durations
default to zero (disabled); override `circle_spray_sec`, `square_spray_sec`,
or `triangle_spray_sec` to enable them. Cross cancels. Set durations only as
appropriate for the installed valve server.

For optional single-stick steering, start
`ros2 launch obot obot_single_stick.launch.py`; it starts the mixer only.
For spray controls with that mode, separately run
`ros2 launch obot_valve_controller ps4_valve_client.launch.py`. Its YAML
configuration and defaults differ from the tank launch; check the installed
configuration before use.

F1 (button 4) must remain held for motion. Both tank sticks must be in the
existing deadband before motion can be enabled; if F1 is pressed with a stick
displaced, the mixer publishes zero commands until both sticks are neutral.
It publishes another zero command when neutral is reached, and motion may begin
on a subsequent joystick message. Releasing F1 disarms teleop, publishes a stop
if teleop owned control, then goes silent so `twist_mux` can hand control back
to Nav2. Re-pressing F1 while either stick remains displaced will not restart
motion. After joystick timeout, motion requires a fresh F1 release/press and
neutral sticks. The physical E-stop remains the emergency-stop mechanism;
software interlocks are not a substitute for it.

The mixer keeps `require_enable` for direct node configuration. When true, a
valid enable button or axis is mandatory; missing or invalid controls fail
closed. When false, the deadman gate is disabled. The OBot-2 launch fixes
`require_enable:=true` and F1 button 4; do not disable or remap this interlock
for normal OBot-2 operation.

The existing `obot-start-single` and `obot-start-skid` scripts start a mixer,
an additional spray client and a viewer; the current tank launch already starts
its own spray client, so the skid variant can start duplicate clients. Avoid
running it until that existing integration is reviewed. Script copies under
`~/bin` may differ from the repository versions; check them before use.

### PS4 spray buttons

The tank launch's `ps4_valve_client` sends requests to `/obot/spray` and
provides rumble from valve-state and watchdog feedback. Rumble requires a
controller and driver that support force feedback. The existing
`joy_spray_node` and `spray_rumble_node` remain available separately for
installations using their legacy `/spray/*` topics; they are not started by
the current tank launch. Do not start multiple spray clients for one joystick.

### Session recording (odom_spray_record)

`odom_spray_record` logs spray events to a text file per session. L2 opens a new
`odom<YYYYmmdd_HHMMSS>.txt` in `output_dir` and R2 closes it. While open, each press of an
enabled spray button (duration > 0) appends a line `x y yaw spray_sec`, with the pose relative to
the odom pose when the file was opened (feet by default, degrees). Set `distance_unit:=meters`
to report x/y in metres instead.

    ros2 launch obot odom_spray_record.launch.py output_dir:=~/odom_records cross_spray_sec:=2.0

Arguments: `output_dir`, `odom_topic` (default `/diff_drive_controller/odom`), `joy_topic`,
`distance_unit` (`feet` by default, or `meters`), and the four `*_spray_sec` values.
Configure the recorder's durations to match the spray setup in use.

## Build

On the laptop, build in a clean environment with only ROS sourced. Do **not**
source the robot workspace or its valve-interface package hook before running
colcon: colcon interprets the interface's isolated `AMENT_PREFIX_PATH` entry
as its entire parent workspace and records that workspace as an underlay.
The viewer needs the valve interface at runtime, not to build `obot`; the
launcher sources the interface hook after the build.

    env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin \
      bash --noprofile --norc -c '
        set -e
        source /opt/ros/jazzy/setup.bash
        cd "$HOME/Workspaces/obot_ws"
        colcon build --symlink-install
      '

Run this command again for subsequent builds. It also regenerates the
workspace setup chain without a previously recorded robot underlay. Start the
viewer using `obot-view2cams` in the normal operator environment; the clean
build command does not change that environment's ROS network settings.

## Documentation

The current installation guide is maintained at:

`doc/SprayBot_Installation_Guide.docx`

The filename remains constant. Git commit history and tags provide document version history.

## Git Workflow

Before making changes:

    cd ~/Workspaces/obot_ws
    git pull
    git status

After testing a change:

    git status
    git add <files>
    git commit -m "Describe the change"
    git push
