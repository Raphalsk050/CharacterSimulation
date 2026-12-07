"""Single source of truth for coordinate conversion between Blender (Z-up) and LocoLab (Y-up).

Both Blender and LocoLab are right-handed. Converting from Blender Z-up to LocoLab Y-up
is a pure -90 degree rotation about the X axis:
    game(x, y, z) = (x, z, -y)
    blender(x, y, z) = (x, -z, y)

Because det(R) = +1, triangle winding order is preserved without flipping indices.
"""

import math
from mathutils import Matrix, Quaternion, Vector

# Pure +1-determinant orthogonal basis change: Blender Z-up -> LocoLab Y-up.
BLENDER_TO_GAME_MAT = Matrix((
    (1.0,  0.0,  0.0, 0.0),
    (0.0,  0.0,  1.0, 0.0),
    (0.0, -1.0,  0.0, 0.0),
    (0.0,  0.0,  0.0, 1.0),
))
GAME_TO_BLENDER_MAT = BLENDER_TO_GAME_MAT.inverted()
BLENDER_TO_GAME_QUAT = BLENDER_TO_GAME_MAT.to_quaternion()
GAME_TO_BLENDER_QUAT = BLENDER_TO_GAME_QUAT.conjugated()


def pos_to_game(v) -> list:
    return [float(v[0]), float(v[2]), float(-v[1])]


def pos_to_blender(v) -> Vector:
    return Vector((float(v[0]), float(-v[2]), float(v[1])))


def dir_to_game(v) -> list:
    vec = Vector((float(v[0]), float(v[2]), float(-v[1])))
    if vec.length > 1e-8:
        vec.normalize()
    return [vec.x, vec.y, vec.z]


def dir_to_blender(v) -> Vector:
    vec = Vector((float(v[0]), float(-v[2]), float(v[1])))
    if vec.length > 1e-8:
        vec.normalize()
    return vec


def scale_to_game(s) -> list:
    # Blender local Z maps to game local Y; local Y maps to game local -Z.
    return [abs(float(s[0])), abs(float(s[2])), abs(float(s[1]))]


def scale_to_blender(s) -> Vector:
    return Vector((abs(float(s[0])), abs(float(s[2])), abs(float(s[1]))))


def quat_to_game(q: Quaternion) -> list:
    """Converts a Blender Quaternion (w, x, y, z) to LocoLab scene.json format [x, y, z, w]."""
    g = (BLENDER_TO_GAME_QUAT @ q @ GAME_TO_BLENDER_QUAT).normalized()
    return [float(g.x), float(g.y), float(g.z), float(g.w)]


def quat_to_blender(xyzw) -> Quaternion:
    """Converts a LocoLab scene.json quaternion [x, y, z, w] back to a Blender Quaternion."""
    g = Quaternion((float(xyzw[3]), float(xyzw[0]), float(xyzw[1]), float(xyzw[2])))
    if g.magnitude > 1e-8:
        g.normalize()
    else:
        g = Quaternion((1.0, 0.0, 0.0, 0.0))
    return (GAME_TO_BLENDER_QUAT @ g @ BLENDER_TO_GAME_QUAT).normalized()


def matrix_to_game_trs(mat: Matrix):
    """Decomposes a Blender world matrix into LocoLab (pos, quat_xyzw, scale)."""
    loc, rot, scale = mat.decompose()
    return pos_to_game(loc), quat_to_game(rot), scale_to_game(scale)


def game_yaw_from_blender_rot(rot: Quaternion) -> float:
    """Computes LocoLab yaw (radians around +Y, 0 facing +Z) from a Blender world rotation."""
    # Blender forward convention for spawns/markers is -Y (or +Y); map local +Y forward -> -Z game, so use local -Y -> +Z game.
    fwd_b = rot @ Vector((0.0, -1.0, 0.0))
    fwd_g = pos_to_game(fwd_b)
    return float(math.atan2(fwd_g[0], fwd_g[2]))


def blender_rot_from_game_yaw(yaw_rad: float) -> Quaternion:
    """Inverse of game_yaw_from_blender_rot: yaw around game +Y maps to rotation around Blender +Z."""
    return Quaternion((0.0, 0.0, 1.0), float(yaw_rad))


def blender_light_dir_to_game(rot: Quaternion) -> list:
    """Blender lights point along local -Z; convert that direction to LocoLab world space."""
    d_b = rot @ Vector((0.0, 0.0, -1.0))
    return dir_to_game(d_b)


def blender_light_rot_from_game_dir(dir_g) -> Quaternion:
    """Inverse of blender_light_dir_to_game: aligns Blender local -Z with game light direction."""
    d_b = dir_to_blender(dir_g)
    if d_b.length < 1e-6:
        return Quaternion((1.0, 0.0, 0.0, 0.0))
    return Vector((0.0, 0.0, -1.0)).rotation_difference(d_b)
