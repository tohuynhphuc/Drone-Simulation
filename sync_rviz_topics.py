"""Synchronize application topic fields in the committed RViz configurations."""
import argparse
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
CONFIGS = (
    ROOT / "catkin_ws/src/drone_control/rviz/warehousemap.rviz",
    ROOT / "rviz/drone_map.rviz",
)
TOPIC_KEYS = {
    "rviz/Map": "map",
    "rviz/Pose": "dronePose",
    "rviz/SetGoal": "rvizGoal",
}


def synchronize(text, topics):
    current_class = None
    result = []
    for line in text.splitlines(keepends=True):
        match = re.match(r"^\s*(?:- )?Class: (rviz/\w+)\s*$", line)
        if match:
            current_class = match.group(1)
        match = re.match(r"^(\s*Topic: )[^\r\n]+", line)
        if match and current_class in TOPIC_KEYS:
            line = match.group(1) + topics[TOPIC_KEYS[current_class]] + line[match.end():]
        result.append(line)
    return "".join(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Check without writing")
    args = parser.parse_args()
    topics = json.loads((ROOT / "ros_topics.json").read_text())
    outdated = []
    for path in CONFIGS:
        original = path.read_text()
        updated = synchronize(original, topics)
        if original != updated:
            outdated.append(str(path.relative_to(ROOT)))
            if not args.check:
                path.write_text(updated)
    if args.check and outdated:
        parser.exit(1, "Outdated RViz topic configuration: " + ", ".join(outdated) + "\n")


if __name__ == "__main__":
    main()
