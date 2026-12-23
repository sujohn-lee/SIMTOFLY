"""Validate ROS base_link FLU pose for MAVROS raw BODY_FRD input.

MAVROS 2.17 landing_target::landtarget_cb applies
transform_frame_baselink_aircraft() when LandingTarget.frame is BODY_FRD.
Therefore the bridge MUST keep the ROS pose in base_link FLU and MUST NOT
pre-convert it to FRD, or the FCU coordinates would be transformed twice.
"""
import math


def prepare_mavros_body_frd_raw_pose(position, quaternion):
    """Validate and normalize base_link FLU pose for a raw BODY_FRD message."""
    if len(position) != 3 or len(quaternion) != 4:
        raise ValueError("expected xyz position and xyzw quaternion")
    position = tuple(float(value) for value in position)
    quaternion = tuple(float(value) for value in quaternion)
    if not all(math.isfinite(value) for value in position + quaternion):
        raise ValueError("pose contains non-finite values")
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1e-9:
        raise ValueError("quaternion norm is zero")
    # Deliberately preserve FLU values. MAVROS converts them for BODY_FRD.
    quaternion = tuple(value / norm for value in quaternion)
    return position, quaternion
