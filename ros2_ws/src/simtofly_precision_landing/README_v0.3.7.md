# SIMTOFLY Precision Landing v0.3.7

## Scope

v0.3.7 fixes the missing MAVLink LandingTarget range field identified during
DISARMED SITL interface inspection. It retains the fail-closed v0.3.6
Pose + LandingGuidance bridge. This release is not flight validated.

## Changes

- Compute `LandingTarget.distance` as the 3-D Euclidean norm of the
  vehicle-relative target position in metres.
- Reject non-finite and near-zero target position vectors rather than
  emitting an invalid range.
- Preserve exact timestamp pairing, ArUco-only TRACKING acceptance,
  measurement freshness and pose/guidance consistency checks.
- Preserve the ROS `base_link` FLU pose and set
  `frame = 12` (`MAV_FRAME_BODY_FRD`). MAVROS performs the FLU-to-aircraft-FRD
  conversion; the bridge must not pre-convert these values.
- Keep `publish_enabled: false` by default. The legacy direct publisher
  remains disabled.

## MAVLink field behavior

For the MAVROS ROS 2 raw LandingTarget callback, BODY_FRD input is converted
internally and position validity is set. The `distance` field is forwarded
unchanged, so it must be populated by this bridge. The bridge now sets it to
`sqrt(x*x + y*y + z*z)` after validating the target position.

Angle and apparent-size fields are not used by this position-based path.
The generated MAVLink packet and FCU reception still require runtime
verification; this documentation is not evidence of packet acceptance.

## Safety and validation status

- Keep the vehicle DISARMED during initial packet verification.
- Do not enable autonomous landing or ARM based only on ROS topic checks.
- First verify the emitted `LANDING_TARGET` packet (MAVLink message ID 149),
  including BODY_FRD position, quaternion, position-valid flag, and positive
  distance, then independently confirm FCU reception.
- Check target update rate and timestamp freshness before any later flight test.
- This version has not been validated for autonomous landing or real flight.

## Build and test

```bash
cd ~/SIMTOFLY/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to simtofly_precision_landing
source install/setup.bash
colcon test --packages-select simtofly_precision_landing
colcon test-result --verbose
```

## DISARMED runtime checks

Keep `publish_enabled=false` while confirming the node and plugin wiring:

```bash
ros2 param get /simtofly_landing_target_bridge publish_enabled
ros2 node info /mavros/landing_target
ros2 topic info --verbose /mavros/landing_target/raw
```

Only after reviewing the test results and explicitly authorizing a separate
DISARMED packet test should the bridge publisher be enabled. Do not ARM or
switch to LAND as part of this verification.
