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
position consistent with PoseStamped is accepted. Pose and Guidance are
published by the same accepted tracking event, preserving 1:1 timestamps.

## Coordinate convention — important

The input PoseStamped frame is `base_link` in ROS FLU convention
(forward, left, up). The bridge preserves these coordinates in the raw
LandingTarget message and sets `frame = 12` (MAV_FRAME_BODY_FRD).

This is intentional: MAVROS 2.17's `landing_target.cpp` raw callback
(`landtarget_cb`) handles BODY_FRD by calling
`ftf::transform_frame_baselink_aircraft()` and
`ftf::transform_orientation_baselink_aircraft()`. Therefore MAVROS performs
the FLU-to-aircraft-FRD conversion. The bridge MUST NOT pre-convert the
position or orientation; doing so would double-transform the target.

This behavior was checked against the MAVROS ROS 2 source. Verify the
installed binary is the matching 2.17.0 implementation before runtime use.

## MAVROS 2 raw input

MAVROS Landing Target is a separate plugin node. The config scopes parameters
to `/**/landing_target`. `listen_lt: true` creates the raw `~/raw`
subscriber; `tf.listen: false` prevents selecting an additional TF input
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
