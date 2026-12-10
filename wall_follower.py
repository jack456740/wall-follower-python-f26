import time
import numpy as np
from mbot_bridge.api import MBot


def find_min_dist(ranges, thetas):
    """Finds the length and angle of the minimum ray in the scan.

    Make sure you ignore any rays with length 0! Those are invalid.

    Args:
        ranges (list): The length of each ray in the Lidar scan.
        thetas (list): The angle of each ray in the Lidar scan.

    Returns:
        tuple: The length and angle of the shortest ray in the Lidar scan.
    """
    min_dist, min_angle = None, None

    # TODO: Find the length and angle of the shortest distance in the ray.
    for dist, angle in zip(ranges, thetas):
        if not np.isfinite(dist) or dist <=0:
            continue
        if min_dist is None or dist < min_dist:
            min_dist = dist
            min_angle = angle

    return min_dist, min_angle


def cross_product(v1, v2):
    """Compute the Cross Product between two vectors.

    Args:
        v1 (list): First vector of length 3.
        v2 (list): Second vector of length 3.

    Returns:
        list: The result of the cross product operation.
    """
    res = np.zeros(3)
    # TODO: Compute the cross product.
    res[0] = v1[1] * v2[2] - v1[2] * v2[1]
    res[1] = v1[2] * v2[0] - v1[0] * v2[2]
    res[2] = v1[0] * v2[1] - v1[1] * v2[0]
    return res


robot = MBot()
setpoint = 0  # TODO: Pick your setpoint.
# TODO: Declare any other variables you might need here.
setpoint = 0.3048
speed = 0.2        
Kp = 1.0 

try:
    while True:
        # Read the latest lidar scan.
        ranges, thetas = robot.read_lidar()

        # TODO: (P1.2) Write code to follow the nearest wall here.
        # Hint: You should use the functions cross_product and find_min_dist.
        min_dist, min_angle = find_min_dist(ranges, thetas)

        if min_dist is None:
            robot.stop()
            time.sleep(0.1)
            continue
        
        wall_vector = np.array([
            min_dist * np.cos(min_angle),
            min_dist * np.sin(min_angle),
            0.0
        ])
        forward_vector = np.array([1.0, 0.0, 0.0])
        cross = cross_product(forward_vector, wall_vector)
        error = min_dist - setpoint
        angular_speed = Kp * error
        if cross[2] > 0:
            angular_speed = -angular_speed
        robot.drive(speed, 0.0, angular_speed)





        # Optionally, sleep for a bit before reading a new scan.
        time.sleep(0.1)
except:
    # Catch any exception, including the user quitting, and stop the robot.
    robot.stop()
