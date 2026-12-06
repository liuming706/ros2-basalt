#!/usr/bin/env python3
"""Convert a 3x3 rotation matrix to a Hamilton quaternion (qx, qy, qz, qw)."""

import math

ROTATION_MATRIX = [
    [-1, 0, 0],
    [0, 0, -1],
    [0, -1, 0],
]


def matrix_to_quaternion(m):
    """Return (qx, qy, qz, qw) for a row-major 3x3 rotation matrix."""
    m00, m01, m02 = m[0]
    m10, m11, m12 = m[1]
    m20, m21, m22 = m[2]
    trace = m00 + m11 + m22

    if trace > 0.0:
        scale = 2.0 * math.sqrt(trace + 1.0)
        qw = 0.25 * scale
        qx = (m21 - m12) / scale
        qy = (m02 - m20) / scale
        qz = (m10 - m01) / scale
    elif m00 > m11 and m00 > m22:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m00 - m11 - m22))
        qx = 0.25 * scale
        qy = (m01 + m10) / scale
        qz = (m02 + m20) / scale
        qw = (m21 - m12) / scale
    elif m11 > m22:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m11 - m00 - m22))
        qx = (m01 + m10) / scale
        qy = 0.25 * scale
        qz = (m12 + m21) / scale
        qw = (m02 - m20) / scale
    else:
        scale = 2.0 * math.sqrt(max(0.0, 1.0 + m22 - m00 - m11))
        qx = (m02 + m20) / scale
        qy = (m12 + m21) / scale
        qz = 0.25 * scale
        qw = (m10 - m01) / scale

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0.0:
        raise ValueError("matrix does not produce a valid quaternion")
    return tuple(component / norm for component in (qx, qy, qz, qw))


def main():
    quaternion = matrix_to_quaternion(ROTATION_MATRIX)
    print("qx={:.10g}, qy={:.10g}, qz={:.10g}, qw={:.10g}".format(*quaternion))


if __name__ == "__main__":
    main()
