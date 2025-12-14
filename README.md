# SHIVAA — Strawberry Detection Workspace

A ROS 2 workspace containing message definitions and a strawberry detector Action server.

This repository provides the building blocks for a strawberry detection pipeline: custom messages/actions in `shivaa_msgs` and a detector implementation in `strawberry_detector` that exposes an Action server interface for detection requests.

## Contents

- `src/shivaa_msgs` — custom ROS 2 messages, services, and Action definitions used across the project.
- `src/strawberry_detector` — detector node(s), including an Action server implementation.
- `build/`, `install/`, `log/` — standard `colcon` build outputs.

## Key features

- Action-based detection API for asynchronous requests and feedback.
- Clear package separation: message definitions separated from runtime nodes.
- Designed for integration with camera/image topics and perception pipelines.

## Prerequisites

- ROS 2 installed (a supported distribution such as Humble, Iron, or later).
- Python 3 for Python-based nodes and scripts.
- `colcon` to build the workspace.

Ensure you have sourced your ROS 2 installation before building or running (example below).

## Build (example)

From the workspace root directory:

```bash
# Source your ROS 2 distribution (replace <distro>)
source /opt/ros/<distro>/setup.bash

# Build the workspace
colcon build --symlink-install

# Source the workspace overlay
source install/setup.bash
```

Replace `<distro>` with your ROS 2 distribution name (for example: `humble`, `iron`).

## Run the Action server

After building and sourcing the workspace, you can run the detector node. How you run it depends on how the package is installed/registered:

- If the package provides a console entry point, use `ros2 run`:

```bash
ros2 run strawberry_detector detector_Action_Server
```

- Alternatively, run the Python file directly for quick testing (ensure the file is executable and you sourced the workspace):

```bash
python3 src/strawberry_detector/strawberry_detector/detector_Action_Server.py
```

Adjust the above commands if your executable names or entry points differ.

## Example: send an Action goal from the shell

You can use `ros2 action send_goal` to call the detector Action server. Example (replace types/names with the ones used in your project):

```bash
# Example using a Detect action with a JSON goal
ros2 action send_goal shivaa_msgs/action/Detect /detect_strawberries '{"image_topic":"/camera/image_raw","timeout_sec":10}'
```

If your Action uses different field names, replace the JSON with a goal object that matches the action definition in `shivaa_msgs`.

## Testing

- Run package tests with `colcon test` and view results with `colcon test-result --verbose`.

```bash
colcon test
colcon test-result --verbose
```

## Development notes

- If you change message or action definitions in `shivaa_msgs`, run `colcon build` again and `source install/setup.bash` before running nodes.
- Check runtime interfaces with `ros2 topic list`, `ros2 action list`, and `ros2 node list`.

## Contributing

Contributions are welcome. Please open issues to report bugs or suggest enhancements, and submit pull requests for code or documentation improvements.

## License

Add license information here (e.g., MIT, Apache 2.0) and any attribution required for third-party code or datasets.

## Contact

Add contact details or project owner information here.

---

If you'd like, I can also:

- add a small example shell script that wraps `ros2 action send_goal`,
- or add a minimal example Action client in Python and add it to the workspace for demonstration.
