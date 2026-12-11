""" camera detection """
import math

import numpy as np

# ---- Tuning / camera geometry (from the lab's Iris proto) ------------------------------------
IMAGE_WIDTH = 320                       # px
IMAGE_HEIGHT = 240                      # px
HFOV_RAD = 1.2                          # horizontal field of view
CAMERA_OFFSET_BODY = (0.0, 0.0, -0.09)  # m, camera position in the body frame (forward, left, up)
TAG_HEIGHT = 0.015                      # m, height of the tag surface above the ground
# ---------------------------------------------------------------------------------------------

FOCAL_PX = IMAGE_WIDTH / (2 * math.tan(HFOV_RAD / 2))   # about 234 px
CX = (IMAGE_WIDTH - 1) / 2
CY = (IMAGE_HEIGHT - 1) / 2


def quat_to_rot(q):
    """Rotation matrix (body -> ENU) from a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pixel_to_enu(u, v, drone_pos, drone_quat):
    """Ground position (east, north) of the tag seen at pixel (u, v), or None."""
    right = (u - CX) / FOCAL_PX                       # image right = body right
    down = (v - CY) / FOCAL_PX                        # image down  = body backward
    ray_body = np.array([-down, -right, -1.0])        # (forward, left, up): the camera looks down

    rot = quat_to_rot(drone_quat)
    cam = np.asarray(drone_pos, dtype=float) + rot @ np.asarray(CAMERA_OFFSET_BODY)
    ray = rot @ ray_body
    if ray[2] >= -1e-6:                               # ray does not point at the ground
        return None
    s = (TAG_HEIGHT - cam[2]) / ray[2]                # distance along the ray to the ground
    ground = cam + s * ray
    return ground[0], ground[1]
