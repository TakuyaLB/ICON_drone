#!/usr/bin/env python3

import subprocess
import time
import math


MODEL_NAME = "walking_person_1"
WORLD_NAME = "baylands"


# x, y, z, yaw
WAYPOINTS = [
    (-6.0, 2.5, 0.05, 0.0),
    ( 6.0, 2.5, 0.05, 3.1416),
    (-6.0, 2.5, 0.05, 0.0)
]


SEGMENT_TIME = 10.0   # seconds between waypoints
UPDATE_RATE = 60       # Hz


def set_pose(x, y, z, yaw):

    request = (
        f'name: "{MODEL_NAME}" '
        f'position: {{x: {x}, y: {y}, z: {z}}} '
        f'orientation: {{z: {math.sin(yaw/2)}, '
        f'w: {math.cos(yaw/2)}}}'
    )

    cmd = [
        "gz",
        "service",
        "-s",
        f"/world/{WORLD_NAME}/set_pose",
        "--reqtype",
        "gz.msgs.Pose",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        "1000",
        "--req",
        request
    ]

    subprocess.run(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL
    )


def interpolate(p1, p2):

    x1,y1,z1,yaw1 = p1
    x2,y2,z2,yaw2 = p2


    distance = math.sqrt(
        (x2-x1)**2 +
        (y2-y1)**2
    )


    steps = int(
        SEGMENT_TIME * UPDATE_RATE
    )


    for i in range(steps):

        alpha = i / steps


        x = x1 + alpha*(x2-x1)
        y = y1 + alpha*(y2-y1)
        z = z1 + alpha*(z2-z1)

        yaw = yaw1 + alpha*(yaw2-yaw1)


        set_pose(
            x,
            y,
            z,
            yaw
        )


def main():

    print("Starting pedestrian trajectory...")


    while True:

        for i in range(len(WAYPOINTS)-1):

            print(
                f"Moving from waypoint {i} "
                f"to {i+1}"
            )

            interpolate(
                WAYPOINTS[i],
                WAYPOINTS[i+1]
            )


if __name__ == "__main__":
    main()