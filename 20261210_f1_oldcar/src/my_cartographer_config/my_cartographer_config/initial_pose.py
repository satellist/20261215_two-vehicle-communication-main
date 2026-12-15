"""Compute a Cartographer trajectory seed without contacting ROS."""

import argparse
import json
import math


def unit_quaternion(q):
    """Normalize an xyzw quaternion, rejecting invalid orientations."""
    length = math.hypot(*q)
    if not math.isfinite(length) or length == 0.0:
        raise ValueError('Quaternion must have a finite nonzero norm.')
    return tuple(value / length for value in q)


def quaternion_product(a, b):
    """Multiply xyzw quaternions in transform composition order."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def inverse_rotation(q):
    """Conjugate a unit quaternion."""
    x, y, z, w = q
    return -x, -y, -z, w


def rotate(q, point):
    """Rotate a 3D vector with a unit quaternion."""
    return quaternion_product(quaternion_product(q, (*point, 0.0)), inverse_rotation(q))[:3]


def relative_initial_pose(map_reference, map_base, base_imu):
    """Return T_reference_imu as xyz and xyzw from three xyz+xyzw poses.

    The reference is the first tracking pose of the frozen trajectory in map
    coordinates. The current tracking frame is the IMU.
    """
    if not all(len(pose) == 7 and all(map(math.isfinite, pose))
               for pose in (map_reference, map_base, base_imu)):
        raise ValueError('Each pose must contain seven finite values: x y z qx qy qz qw.')

    q_reference = unit_quaternion(map_reference[3:])
    q_base = unit_quaternion(map_base[3:])
    q_extrinsic = unit_quaternion(base_imu[3:])
    q_reference_from_map = inverse_rotation(q_reference)

    imu_offset_in_map = rotate(q_base, base_imu[:3])
    reference_to_imu_in_map = tuple(
        base + offset - reference
        for base, offset, reference in zip(map_base[:3], imu_offset_in_map, map_reference[:3])
    )
    position = rotate(q_reference_from_map, reference_to_imu_in_map)
    orientation = unit_quaternion(
        quaternion_product(q_reference_from_map, quaternion_product(q_base, q_extrinsic))
    )
    return position, orientation


def main(args=None):
    """Print a JSON pose that can be inspected before building a service request."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-reference', required=True,
                        help='First frozen tracking pose in map: x y z qx qy qz qw.')
    parser.add_argument('--map-base', required=True,
                        help='Measured base_link pose in map: x y z qx qy qz qw.')
    parser.add_argument('--base-imu', required=True,
                        help='IMU extrinsic in base_link: x y z qx qy qz qw.')
    values = parser.parse_args(args)
    try:
        poses = [tuple(map(float, pose.split()))
                 for pose in (values.map_reference, values.map_base, values.base_imu)]
        position, orientation = relative_initial_pose(*poses)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps({
        'position': dict(zip('xyz', position)),
        'orientation': dict(zip('xyzw', orientation)),
    }, allow_nan=False))
