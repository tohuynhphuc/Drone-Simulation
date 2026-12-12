# Drone-Simulation

## ROS topic configuration

The repository-root `ros_topics.json` is the canonical list of application ROS topics.
Unity scripts use `ROSTopics`; Python nodes import `ros_topics` from the
`drone_control/scripts` directory. Each loads the configuration once (per Unity
Play Mode session or Python process). Topic names are no longer Inspector settings.
Restart Unity Play Mode and the ROS nodes after editing the configuration.

The loaders resolve the file relative to the repository, not the terminal's
working directory. For a standalone Unity build or a relocated Python script,
set `ROS_TOPICS_FILE` to the absolute path of the shared JSON file in both
process environments. The configuration is not automatically packaged into
standalone builds or installed ROS packages.

RViz cannot read the JSON directly. After changing a topic name, run from the
repository root:

```sh
python3 sync_rviz_topics.py
python3 sync_rviz_topics.py --check
```

Commit the synchronized RViz files along with the JSON. Existing RViz launch
commands still work. The unused RViz default initial-pose and clicked-point
tools, ROS frame IDs, and third-party ROS packages are outside this application
topic contract.
