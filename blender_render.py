
import math
import bpy
import json
import sys
import os
from mathutils import Vector

argv = sys.argv
argv = argv[argv.index("--") + 1:]

output_dir = argv[0]
config_path = argv[1]
smoke_config_path = argv[2]

bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete()

def ensure_camera(name, location, rotation):
    """Create a camera object if it doesn't exist or update pose."""
    cam_data = bpy.data.cameras.get(name)
    if cam_data is None:
        cam_data = bpy.data.cameras.new(name)
        cam_obj = bpy.data.objects.new(name, cam_data)
        bpy.context.collection.objects.link(cam_obj)
    else:
        cam_obj = bpy.data.objects.get(name)

    cam_obj.location = location
    cam_obj.rotation_euler = rotation
    return cam_obj

def create_camera(name, location, rotation):
    """Create a new camera object."""
    cam_data = bpy.data.cameras.new(name)
    cam_obj = bpy.data.objects.new(name, cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = location
    cam_obj.rotation_euler = rotation
    return cam_obj

with open(config_path) as f:
    camera_config = json.load(f)

with open(smoke_config_path) as f:
    smoke_config = json.load(f)

# create a uv sphere to visualize smoke source
bpy.ops.mesh.primitive_uv_sphere_add(location=smoke_config["location"], radius=1)
bpy.ops.object.light_add(type='SUN', location=(smoke_config["location"][0], smoke_config["location"][1],200),rotation=(math.radians(45), math.radians(0), math.radians(45)))


scene = bpy.context.scene
scene.render.image_settings.file_format = 'PNG'

for cam_name, params in camera_config.items():
    # create cameras
    cam = create_camera(cam_name, params["location"], params["rotation"])
    # Render
    scene.camera = cam
    filepath = os.path.join(output_dir, f"{cam_name}.png")
    scene.render.filepath = filepath
    bpy.ops.render.render(write_still=True)

print("Rendering complete")
bpy.ops.wm.save_mainfile()