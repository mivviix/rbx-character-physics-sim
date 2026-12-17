"""Tiny vec3 / rotation helpers (tuples, Y up, Roblox conventions).

Yaw: degrees, rotation about +Y. Yaw 0 looks down -Z (Roblox CFrame look = -Z);
yaw 90 looks down -X. Right vector at yaw 0 is +X.
"""
import math


def add(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def sub(a, b): return (a[0] - b[0], a[1] - b[1], a[2] - b[2])
def mul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def length(a): return math.sqrt(dot(a, a))


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((1, 0, 0), (0, c, -s), (0, s, c))


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, 0, s), (0, 1, 0), (-s, 0, c))


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def matmul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def euler_xyz(rx, ry, rz):
    """Roblox CFrame.Angles(rx, ry, rz) order: R = Rx * Ry * Rz (degrees)."""
    return matmul(matmul(rot_x(rx), rot_y(ry)), rot_z(rz))


def columns(r):
    """Local axes expressed in world space (columns of the rotation matrix)."""
    return tuple((r[0][i], r[1][i], r[2][i]) for i in range(3))


def apply(r, v):
    return tuple(r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2] for i in range(3))


def yaw_forward(yaw):
    a = math.radians(yaw)
    return (-math.sin(a), 0.0, -math.cos(a))


def yaw_right(yaw):
    a = math.radians(yaw)
    return (math.cos(a), 0.0, -math.sin(a))


def heading_yaw(dx, dz):
    """Yaw (deg) whose forward vector points along (dx, dz)."""
    return math.degrees(math.atan2(-dx, -dz))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0
