import math
from math import radians
import random
from triangulate import triangulate, least_squares_triangulate_rays
import utm


def ransac(cams, detection_dict, samples, threshold):
    rays = []
    for cam in cams:
        if detection_dict[cam]["detected"]:
            for i, yaw in enumerate(detection_dict[cam]["angles"]):
                if yaw is not None:
                    rays.append({
                        "cam": cam,
                        "pos": cams[cam]["location"],
                        "yaw": yaw,
                        "frame": i,
                    })

    if len(rays) < 2:
        return []
    
    # for ray in rays:    print(ray)

    best_inlier_count = 0
    best_inliers = []
    for i in range(samples):
        # randomly sample two rays from different cameras
        ray1, ray2 = random.sample(rays, 2)
        if ray1["cam"] == ray2["cam"]:
            continue
        # triangulate to get a point
        pt = triangulate(cams[ray1["cam"]], cams[ray2["cam"]], ray1["yaw"], ray2["yaw"])
        if pt is None:
            continue
        # count inliers
        inliers = 0
        inliers_sample = []
        for ray in rays:
            if ray["yaw"] is None:
                continue
            # compute distance of ray to intersection point
            cam_pos = ray["pos"][:2]
            yaw = ray["yaw"]+math.pi/2
            ray_dir = (math.cos(yaw), math.sin(yaw))
            cam_to_pt = (pt[0] - cam_pos[0], pt[1] - cam_pos[1])
            cross = abs(ray_dir[0] * cam_to_pt[1] - ray_dir[1] * cam_to_pt[0])
            if cross < threshold:  # threshold for inlier
                inliers += 1
                inliers_sample.append(ray)
        # keep track of best point
        if inliers > best_inlier_count:
            best_inlier_count = inliers
            best_inliers = inliers_sample
            best_sample = (ray1, ray2)

    return best_inliers, best_sample

import numpy as np

def generate_detection_dataset(true_angles,
                               n_measurements=5,
                               noise_std=0.03,
                               outlier_ratio=0.5,
                               outlier_range=0.5):
    """
    true_angles: dict of camera -> true angle (radians)
    n_measurements: number of measurements per camera
    noise_std: std dev of gaussian noise for inliers
    outlier_ratio: fraction of outliers
    outlier_range: max deviation for outliers
    """

    detection_dict = {}

    for cam, true_angle in true_angles.items():
        angles = []

        for _ in range(n_measurements):
            if random.random() < outlier_ratio:
                # generate outlier
                angle = true_angle + random.uniform(-outlier_range, outlier_range)
            else:
                # generate inlier
                angle = random.gauss(true_angle, noise_std)

            angles.append(angle)

        detection_dict[cam] = {
            "detected": True,
            "angles": angles
        }

    return detection_dict

if __name__ == "__main__":
    coordinates = {
    "Cam1": ( 49.546587, 11.0194551),
    "Cam2": ( 49.5739705, 11.0270966),
    "Cam3": ( 49.6216636, 11.0657728)
    }
    
    coordinates_utm = {cam: (utm.from_latlon(*latlon)[0:2]) for cam, latlon in coordinates.items()}
    # average the coordinates and dived them by 100
    avg_x = sum(coord[0] for coord in coordinates_utm.values()) / len(coordinates_utm)
    avg_y = sum(coord[1] for coord in coordinates_utm.values()) / len(coordinates_utm)
    # subtract the average from each coordinate to get relative positions
    for cam, (x, y) in coordinates_utm.items():
        coordinates_utm[cam] = ((x - avg_x)/100, (y - avg_y)/100)
    
    # initial camera definitions (location and starting orientation)
    camera_config = {
        "Cam1": {"location": [coordinates_utm["Cam1"][0], coordinates_utm["Cam1"][1], 3.42], "rotation": [radians(90), 0, radians(-45)]},
        "Cam2": {"location": [coordinates_utm["Cam2"][0], coordinates_utm["Cam2"][1], 3.33], "rotation": [radians(90), 0, radians(-90)]},
        "Cam3": {"location": [coordinates_utm["Cam3"][0], coordinates_utm["Cam3"][1], 4.08], "rotation": [radians(90), 0, radians(180)]},
    }

    smoke_config = {"location": [-17, 10, 3.00]}
    
    true_angles = {
    "Cam1": 0.10704668519943464,
    "Cam2": 6.787609180070238,
    "Cam3": 8.639565755773964
    }
    

    detection_dict = generate_detection_dataset(true_angles,
                                noise_std=0.03,
                                outlier_ratio=0.3,
                                outlier_range=0.5)
    inliers, best_sample = ransac(camera_config, detection_dict, 100, 1)
    # print("Inliers:")
    # for ray in inliers:    print(ray)
    print(f"Number of inliers: {len(inliers)}")
    # print("Best sample:")
    # print(best_sample)
    print(math.dist((-17, 10), least_squares_triangulate_rays(inliers)))  