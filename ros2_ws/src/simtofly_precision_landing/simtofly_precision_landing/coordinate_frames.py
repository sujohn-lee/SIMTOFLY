"""Explicit coordinate conversions used by the precision-landing MAVLink bridge."""
import math


def flu_to_frd_position(position):
    """Convert a vector from ROS body FLU to MAVLink body FRD."""
    if len(position) != 3:
        raise ValueError("position must contain x, y, z")
    x, y, z = (float(value) for value in position)
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError("position contains non-finite values")
    return (x, -y, -z)


def flu_to_frd_quaternion(quaternion):
    """Re-express orientation from FLU basis into FRD basis.

    Both frames share the same origin and differ by a 180-degree rotation
    about X. The basis change is q_FRD = q_X180 * q_FLU * inverse(q_X180).
    """
    if len(quaternion) != 4:
        raise ValueError("quaternion must contain x, y, z, w")
    x, y, z, w = (float(value) for value in quaternion)
    if not all(math.isfinite(value) for value in (x, y, z, w)):
        raise ValueError("quaternion contains non-finite values")
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1e-9:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return (x, -y, -z, w)


def flu_to_frd_pose(position, quaternion):
    """Return converted (position, quaternion) for co-located FLU/FRD frames."""
    return flu_to_frd_position(position), flu_to_frd_quaternion(quaternion)
