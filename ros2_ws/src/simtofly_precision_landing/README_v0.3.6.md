# SIMTOFLY Precision Landing v0.3.6

## Scope

v0.3.6 completes the fail-closed Tracking Pose + Landing Guidance bridge path.
It does not enable FCU-facing publication by default and is not flight validated.

## Data path

`/simtofly/target_tracking/pose` (PoseStamped) and
`/simtofly/landing_guidance` (LandingGuidance) are joined by exact
source timestamp. A pair is consumed once. Unmatched messages expire using
a monotonic wall clock so cache cleanup continues while Gazebo /clock is paused.

Only valid, fresh, TRACKING, ArUco guidance with sufficient quality and a
position consistent with PoseStamped is accepted.

## Coordinate convention

Input frame is configured as `base_link` (ROS FLU: forward, left, up).
The bridge explicitly re-expresses position and orientation in BODY_FRD
(forward, right, down) and sets `LandingTarget.frame = MAV_FRAME_BODY_FRD`.
This conversion assumes the configured target coordinates are relative to the
vehicle body origin and that base_link axes are aligned with vehicle FLU axes.
Verify that assumption against the URDF/TF tree and ArduPilot SITL before
enabling publication. A frame-id rename is not a physical TF transform.

## MAVROS 2 raw input

MAVROS Landing Target is a separate plugin node. The config therefore scopes
parameters to `/**/landing_target`. `listen_lt: true` enables the raw
`~/raw` subscriber; `tf.listen: false` ensures the plugin uses that topic
path. The launch file loads this config after the default AP config.

## Safety

- `publish_enabled: false` remains the default.
- Precision node's legacy direct publisher remains disabled.
- Do not arm or run an autonomous landing based only on ROS topic validation.
- Complete the DISARMED SITL and MAVLink inspection procedure before any FCU
  input enablement, then separately validate ArduPilot precision-landing
  parameters and behavior under a controlled test plan.

## Build and test

```bash
cd ~/SIMTOFLY/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to simtofly_precision_landing
source install/setup.bash
colcon test --packages-select simtofly_precision_landing
colcon test-result --verbose
```

## Runtime verification

After restarting MAVROS with the v0.3.6 config:

```bash
ros2 param get /mavros/landing_target listen_lt
ros2 param get /mavros/landing_target tf.listen
ros2 node info /mavros/landing_target
ros2 topic info --verbose /mavros/landing_target/raw
```

Expected: `listen_lt=true`, `tf.listen=false`, and a subscription to
`/mavros/landing_target/raw`. Keep the bridge `publish_enabled=false`
until the DISARMED validation procedure is explicitly authorized.
