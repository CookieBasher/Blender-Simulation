import math
from mathutils import Vector
import bpy
import sys
import json


def get_pan_tilt_to_center_pixel(camera_obj, pixel_x, pixel_y, scene=None):
    """
    Returns (delta_yaw_Z, delta_pitch_X) in radians
    for Blender default camera orientation.

    - Y rotation (roll) is untouched
    - Pixel origin is TOP-LEFT
    - Perspective camera
    """

    if scene is None:
        scene = bpy.context.scene

    cam = camera_obj.data
    render = scene.render

    if cam.type != 'PERSP':
        raise ValueError("Perspective camera only")

    width = render.resolution_x
    height = render.resolution_y
    aspect = width / height
    original_rotation = camera_obj.rotation_euler.copy()
    
    # --- Pixel (top-left) -> NDC ---
    ndc_x = (pixel_x / width - 0.5) * 2.0
    ndc_y = (0.5 - pixel_y / height) * 2.0

    # --- Build camera ray ---
    fov = cam.angle
    tan_fov = math.tan(fov / 2.0)

    dir_cam = Vector((
        ndc_x * tan_fov,
        ndc_y * tan_fov / aspect,
        -1.0
    )).normalized()

    # --- Yaw around Z (pan) ---
    delta_yaw = math.atan2(dir_cam.x, -dir_cam.z)

    # --- Compensate yaw ---
    cos_y = math.cos(-delta_yaw)
    sin_y = math.sin(-delta_yaw)

    x1 = cos_y * dir_cam.x - sin_y * dir_cam.z
    z1 = sin_y * dir_cam.x + cos_y * dir_cam.z
    y1 = dir_cam.y

    # --- Pitch around X (tilt) ---
    delta_pitch = math.atan2(y1, -z1)
    pitch = delta_pitch + original_rotation.x
    yaw = -delta_yaw + original_rotation.z

    if yaw <= 0:
        yaw += 2 * math.pi
    
    return yaw, pitch

def main():
    argv = sys.argv
    argv = argv[argv.index("--") + 1:]

    if len(argv) < 5:
        print("usage: blender --background file.blend --python compute_rotation.py -- <camera_name> <config.json> <pixel_x> <pixel_y> <out.json>")
        return

    cam_name, config_path, px, py, out_path = argv[:5]
    px = int(px)
    py = int(py)

    with open(config_path) as f:
        config = json.load(f)

    cam = bpy.data.objects.get(cam_name)
    if cam is None:
        print(f"error: camera {cam_name} not found")
        return

    # rot = camera_rotation_to_pixel(cam, px, py)
    # result = {"rotation": [rot.x, rot.y, rot.z]}
    yaw, pitch = get_pan_tilt_to_center_pixel(cam, px, py)
    result = {"rotation": [pitch, 0.0, yaw]}
    with open(out_path, "w") as f:
        json.dump(result, f)

    # also print to stdout so caller can capture it
    # print(json.dumps(result))


if __name__ == "__main__":
    main()
