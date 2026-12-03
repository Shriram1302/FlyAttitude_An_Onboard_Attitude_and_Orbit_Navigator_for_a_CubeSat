"""
Independent Mathematical Reference Model for Vectoring & Rotation CORDIC.

Computes exact IEEE-754 float64 atan2(y, x), hypot(x, y), and 2D vector rotation
without reusing the CORDIC shift-add algorithm. Also converts 32-bit signed
Binary Angular Measurement (BAM) used by the GitHub CORDIC RTL to radians/degrees.
"""

import math


def bam32_to_deg(theta_u32: int) -> float:
    """Convert 32-bit signed BAM (2^31 == 180 deg) to degrees in [-180, +180)."""
    theta_u32 &= 0xFFFFFFFF
    signed = theta_u32 - (1 << 32) if (theta_u32 & 0x80000000) else theta_u32
    return (signed / float(1 << 31)) * 180.0


def bam32_to_rad(theta_u32: int) -> float:
    return math.radians(bam32_to_deg(theta_u32))


def deg_to_bam32(deg: float) -> int:
    """Convert degrees in [-180, 180] to 32-bit signed BAM (returned as uint32)."""
    wrapped = ((deg + 180.0) % 360.0) - 180.0
    signed = int(round((wrapped / 180.0) * float(1 << 31)))
    if signed >= (1 << 31):
        signed = -(1 << 31)
    elif signed < -(1 << 31):
        signed = -(1 << 31)
    return signed & 0xFFFFFFFF


def wrap_angle_deg(diff_deg: float) -> float:
    """Shortest signed angular difference in [-180, 180]."""
    d = (diff_deg + 180.0) % 360.0 - 180.0
    return d


def cordic_vectoring_ref(x_in: int, y_in: int):
    """
    Independent mathematical reference for 16-bit signed vectoring CORDIC.
    Returns (expected_theta_bam32, expected_deg, expected_mag_int, expected_mag_float).
    """
    if x_in == 0 and y_in == 0:
        return 0, 0.0, 0, 0.0

    # Match 16-bit signed saturation of RTL magnitude output (max 32767)
    rad = math.atan2(float(y_in), float(x_in))
    deg = math.degrees(rad)
    bam = deg_to_bam32(deg)
    mag_f = math.hypot(float(x_in), float(y_in))
    mag_i = min(32767, int(round(mag_f)))
    return bam, deg, mag_i, mag_f


def cordic_rotation_ref(x_in: float, y_in: float, theta_rad: float):
    """Independent reference for 2D vector rotation by theta_rad."""
    c = math.cos(theta_rad)
    s = math.sin(theta_rad)
    return (x_in * c - y_in * s, x_in * s + y_in * c)


if __name__ == "__main__":
    for (x, y) in [(100, 0), (100, 100), (0, 100), (-100, 100), (-100, -100), (100, -100), (0, 0)]:
        bam, deg, mag_i, mag_f = cordic_vectoring_ref(x, y)
        print(f"({x:5d},{y:5d}) -> deg={deg:8.3f}, bam=0x{bam:08X}, mag={mag_i} ({mag_f:.3f})")
