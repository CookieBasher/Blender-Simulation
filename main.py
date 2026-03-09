import subprocess
import json
import os
from math import radians
from PIL import Image
import numpy as np
from RANSAC import ransac
from SAM3class import Sam3
import utm
from triangulate import least_squares_triangulate_rays, triangulate, least_squares_triangulate

BLENDER_PATH = r"C:\Program Files\Blender Foundation\Blender 5.0\blender.exe"
OUTPUT_DIR = r"\\netappn1\siethoff\Fraunhofer Waldbrand\Blender Simulation\renders"
CONFIG_PATH = "camera_config.json"
CONFIG_PATH_smoke = "smoke_config.json"
ROTATION_TMP = "rotation.json"
# Set to True to see full Blender console output.
BLENDER_VERBOSE = False
os.makedirs(OUTPUT_DIR, exist_ok=True)

coordinates = {
    "Cam1": ( 49.546587, 11.0194551),
    "Cam2": ( 49.5739705, 11.0270966),
    "Cam3": ( 49.6216636, 11.0657728)
}
coordinates_smoke = (49.571222, 11.060472)
coordinates_smoke_utm = utm.from_latlon(*coordinates_smoke)[0:2]
coordinates_utm = {cam: (utm.from_latlon(*latlon)[0:2]) for cam, latlon in coordinates.items()}
# average the coordinates and dived them by 100
avg_x = sum(coord[0] for coord in coordinates_utm.values()) / len(coordinates_utm)
avg_y = sum(coord[1] for coord in coordinates_utm.values()) / len(coordinates_utm)
# subtract the average from each coordinate to get relative positions
for cam, (x, y) in coordinates_utm.items():
    coordinates_utm[cam] = ((x - avg_x)/100, (y - avg_y)/100)
coordinates_smoke_utm = ((coordinates_smoke_utm[0] - avg_x)/100, (coordinates_smoke_utm[1] - avg_y)/100) 
# initial camera definitions (location and starting orientation)
camera_config = {
    "Cam1": {"location": [coordinates_utm["Cam1"][0], coordinates_utm["Cam1"][1], 3.42], "rotation": [radians(90), 0, radians(-45)]},
    "Cam2": {"location": [coordinates_utm["Cam2"][0], coordinates_utm["Cam2"][1], 3.33], "rotation": [radians(90), 0, radians(-90)]},
    "Cam3": {"location": [coordinates_utm["Cam3"][0], coordinates_utm["Cam3"][1], 4.08], "rotation": [radians(90), 0, radians(180)]},
}

detection_dict = {
    "Cam1": {"detected": False, "angles": []},
    "Cam2": {"detected": False, "angles": []},
    "Cam3": {"detected": False, "angles": []}
}

# location of test object representing smoke source
smoke_config = {"location": [coordinates_smoke_utm[0], coordinates_smoke_utm[1], 3.00]}
smoke_config = {"location": [-17, 10, 3.00]}


def run_blender(blender_args):
    """Run Blender quietly by default, but show logs when debugging is enabled."""
    if BLENDER_VERBOSE:
        subprocess.run(blender_args, check=True)
        return

    result = subprocess.run(blender_args, text=True, capture_output=True)
    if result.returncode != 0:
        if result.stdout:
            print(result.stdout)
        if result.stderr:
            print(result.stderr)
        result.check_returncode()

# helper to run blender render script with the current config
def render_scene():
    with open(CONFIG_PATH, "w") as f:
        json.dump(camera_config, f)
    with open(CONFIG_PATH_smoke, "w") as f:
        json.dump(smoke_config, f)

    run_blender([
        BLENDER_PATH,
        "--quiet",
        "--background",
        "CameraSimulation_copy.blend",
        "--python", "blender_render.py",
        "--",
        OUTPUT_DIR,
        CONFIG_PATH,
        CONFIG_PATH_smoke,
    ])


def focus_on_pixel(cam_name, px, py):
    """Use Blender to compute new rotation that centers the given pixel."""
    run_blender([
        BLENDER_PATH,
        "--quiet",
        "--background",
        "CameraSimulation_copy.blend",
        "--python", "compute_rotation.py",
        "--",
        cam_name,
        CONFIG_PATH,
        str(px),
        str(py),
        ROTATION_TMP,
    ])

    with open(ROTATION_TMP) as f:
        data = json.load(f)
    return data["rotation"]

def detection_loop(camera_config, detection_dict, rotation_step_deg=45):
    while True:
        render_scene()
        for cam_name in camera_config:
            img_path = os.path.join(OUTPUT_DIR, f"{cam_name}.png")
            image = Image.open(img_path)
            results = sam3.segment(image, "sphere")
            if results['masks'].shape[0]>0:
                detection_dict[cam_name]["detected"] = True
                print("First detection! Starting active search by other cameras...")
                active_searching(camera_config, detection_dict)
                camera_config, detection_dict = data_collection_loop(camera_config, detection_dict, 2)
                inliers = ransac(camera_config, detection_dict, 100, 0.5)[1]
                smoke_origin = least_squares_triangulate_rays(inliers)
                return smoke_origin
            else:
                camera_config[cam_name]["rotation"][2] =(camera_config[cam_name]["rotation"][2] + radians(rotation_step_deg)) % (radians(360))
                

def active_searching(camera_config, detection_dict, rotation_step_deg=45):
    '''
    After one camera detects the object, rotate the other cameras to find the object as well.
    '''
    for deg in range(0, 360, rotation_step_deg):
        if all(detection_dict[cam]["detected"] for cam in camera_config):
            print("Object detected by all cameras, stopping search.")
            return
        for cam_name in camera_config:
            render_scene()
            if not detection_dict[cam_name]["detected"]:
                img_path = os.path.join(OUTPUT_DIR, f"{cam_name}.png")
                image = Image.open(img_path)
                results = sam3.segment(image, "sphere")
                if results['masks'].shape[0]>0:
                    detection_dict[cam_name]["detected"] = True
                    continue
                camera_config[cam_name]["rotation"][2] += radians(deg)

def data_collection_loop(camera_config, detection_dict, data_points=2):
    '''
    After all cameras have detected the object, collect multiple data points by rotating the cameras and recording the angles.
    '''
    print("\n Collecting data points for triangulation...\n")
    for _ in range(data_points):
        render_scene()
        for cam_name in camera_config:
            if detection_dict[cam_name]["detected"]:
                img_path = os.path.join(OUTPUT_DIR, f"{cam_name}.png")
                image = Image.open(img_path)
                results = sam3.segment(image, "sphere")
                if results['masks'].shape[0]>0:
                    lowest_point = sam3.get_lowest_point(results['masks'])
                    camera_config[cam_name]["rotation"] = focus_on_pixel(cam_name, lowest_point[1].item(), lowest_point[0].item())
                    detection_dict[cam_name]["angles"].append(camera_config[cam_name]["rotation"][2])
                else:
                    detection_dict[cam_name]["angles"].append(None)
    return camera_config, detection_dict

def main():
    sam3= Sam3()  # initialize your SAM3 detector here
    detect_pan = {"Cam1": None, "Cam2": None, "Cam3": None}
    lowest_points = {"Cam1": None, "Cam2": None, "Cam3": None}

    # simple loop rotating each camera around its local Z axis
    step_deg = 30
    for cam_name, cfg in camera_config.items():
        original_rot = cfg["rotation"][2]

        # for angle in range(0, 360, step_deg):
        #     cfg["rotation"][2] = radians(angle)
        render_scene()
        img_path = os.path.join(OUTPUT_DIR, f"{cam_name}.png")
        image = Image.open(img_path)
        results = sam3.segment(image, "sphere")

        if results['masks'].shape[0]>0:
            detection = True
            image_with_mask = sam3.overlay_masks(image, results['masks'])
            #cam.save_image_with_metadata(image, timestamp, pos, detection)
            # image_with_mask.show()
            image_with_mask.save(os.path.join(OUTPUT_DIR, f"{cam_name}_mask.png"))
            

            # Find the lowest point over each mask
            lowest_point = sam3.get_lowest_point(results['masks'])

            lowest_points[cam_name] = lowest_point
            
            detect_pan[cam_name] = [focus_on_pixel(cam_name, lowest_point[1].item(), lowest_point[0].item())[2]]

        # restore original orientation
        # cfg["rotation"][2] = original_rot

    x,y = triangulate(camera_config["Cam1"], camera_config["Cam2"], detect_pan["Cam1"], detect_pan["Cam2"])
    x_triangulate,y_triangulate = least_squares_triangulate(camera_config, detect_pan)
    print(f"Triangulated position: x={x}, y={y}")
    print(f"Triangulated position (least squares): x={x_triangulate}, y={y_triangulate}")
    x= x*100 + avg_x
    y= y*100 + avg_y
    lat, lon = utm.to_latlon(x, y, 32, 'U')
    print(f"Triangulated GPS coordinates: lat={lat}, lon={lon}")

if __name__ == "__main__":
    sam3 = Sam3()
    print(f"SMOKE ORIGIN: {detection_loop(camera_config, detection_dict, rotation_step_deg=30)}")
    print(f"Camera config: {camera_config}")
    print(f"Detection dict: {detection_dict}")

