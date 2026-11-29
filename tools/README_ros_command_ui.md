# ROS Command Runner UI

Small PyQt5 GUI to run and persist `sh`, `roslaunch`, `rosrun` and other commands in separate terminal windows.

Files:
- `tools/ros_command_ui.py` — main GUI script
- `tools/ros_command_web.py` — LAN web interface and HTTP API

Quick start:

1. Install dependencies (system terminal):

```bash
pip3 install PyQt5 PyYAML Flask Pillow
```

2. Run the UI from the workspace root:

```bash
python3 tools/ros_command_ui.py
```

Features:
- Add/Edit/Remove named commands
- Save/load commands to `.ros_cmd_ui_config.json` in the workspace
- Run commands in new terminal windows (keeps terminals open)
- Optionally `source devel/setup.bash` before running each command
- Run `catkin_make` in the workspace with one click
- Open the Commands and Config Parameters pages from a browser on the same LAN
- Run commands saved locally from the web interface
- Launch `rqt_image_view` for a selected image topic from the Image View page
- View ROS images in the HTTP Image View page and publish clicked source-image pixels
- Launch native RViz on the desktop and view lidar point clouds in the HTTP RViz Point Cloud page

Notes:
- The app prefers `gnome-terminal`, then `konsole`, then `xterm` to open persistent terminals. Ensure one is installed.
- Saved commands keep their "source workspace" flag and can be executed by double-clicking.
- The HTTP service listens on port `8765`; set a custom access key in the Config Parameters page. It is saved in user settings and takes effect immediately.
- The web Commands page is read-only: it can run locally saved commands, but cannot add, edit, or remove commands. Add or change the allowed commands in the desktop UI and save them first.
- Remote runs start immediately without a desktop confirmation. Keep the access key private, use the service only on a trusted LAN, and allow TCP port `8765` through the host firewall if needed.
- The Image View page opens the native `rqt_image_view` window so its zoom, rotation, and click-publish controls remain available. For the project pixel-selection node, enable click publishing in that window and use `/cam_detection/image_raw_mouse_left` as the output topic.
- The HTTP Image View page subscribes to a ROS image topic and publishes browser clicks as `geometry_msgs/Point` to the configured click topic; the ROS master and image publisher must be running.
- The RViz Point Cloud page defaults to the Livox configuration for `/livox/lidar` with `livox_frame` as the fixed frame. It opens native RViz so orbit, pan, zoom, selection, measurement, pose/goal, and Publish Point mouse tools remain available. A different `.rviz` configuration can be selected from the page.
- The HTTP RViz Point Cloud page discovers active `sensor_msgs/PointCloud2` and `livox_ros_driver/CustomMsg` topics. Check one or several topics to render them together with distinct colors. It supports orbit, pan, zoom, point selection, and publishing selected points as `geometry_msgs/PointStamped` to `/clicked_point`. The browser view intentionally covers point-cloud workflows rather than embedding the native RViz Qt window or all RViz plugins.
- Saving YAML files may reformat them and remove comments.
