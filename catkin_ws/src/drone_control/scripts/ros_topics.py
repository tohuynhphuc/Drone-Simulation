"""Shared ROS topics, loaded once per process from the repository configuration."""
from __future__ import print_function

import json
import os
import re

KEYS = (
    "map",
    "dronePose",
    "navigationGoal",
    "movementGoal",
    "keyboardVelocity",
    "commandVelocity",
    "astarPath",
    "rrtPath",
    "arrived",
    "pathDone",
    "obstacleScan",
    "rvizGoal",
)


def load_topics():
    path = os.environ.get("ROS_TOPICS_FILE")
    if not path:
        # Resolve the source file even when launched from another directory.
        directory = os.path.dirname(os.path.realpath(__file__))
        path = os.path.join(directory, "..", "..", "..", "..", "ros_topics.json")
    path = os.path.abspath(path)

    with open(path, "r") as file:
        topics = json.load(file)

    if not isinstance(topics, dict):
        raise ValueError("Invalid ROS topic configuration: " + path)

    names = set()
    for key in KEYS:
        value = topics.get(key)
        if not isinstance(value, type(u"")) and not isinstance(value, str):
            raise ValueError("Invalid or missing ROS topic: " + key)
        if not re.match(r"^/[A-Za-z0-9_]+(/[A-Za-z0-9_]+)*\Z", value):
            raise ValueError("Invalid or missing ROS topic: " + key)
        if value in names:
            raise ValueError("Duplicate ROS topic: " + value)
        names.add(value)

    return topics


_topics = load_topics()

MAP = str(_topics["map"])
DRONE_POSE = str(_topics["dronePose"])
NAVIGATION_GOAL = str(_topics["navigationGoal"])
MOVEMENT_GOAL = str(_topics["movementGoal"])
KEYBOARD_VELOCITY = str(_topics["keyboardVelocity"])
COMMAND_VELOCITY = str(_topics["commandVelocity"])
ASTAR_PATH = str(_topics["astarPath"])
RRT_PATH = str(_topics["rrtPath"])
ARRIVED = str(_topics["arrived"])
PATH_DONE = str(_topics["pathDone"])
OBSTACLE_SCAN = str(_topics["obstacleScan"])
RVIZ_GOAL = str(_topics["rvizGoal"])
