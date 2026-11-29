#!/usr/bin/env python3
"""
ROS Command Runner UI

A small PyQt5 GUI that lets the user store commands (sh, roslaunch, rosrun),
run them in separate terminal windows (keeps terminals open), and save/load
the command list to a JSON config in the workspace.

Usage: python3 tools/ros_command_ui.py

Dependencies: PyQt5
"""
import sys
import os
import json
import secrets
import shlex
import shutil
import socket
import subprocess
from pathlib import Path

import yaml
from PyQt5 import QtCore, QtWidgets

from ros_command_web import ParameterWebServer


def find_workspace_root() -> Path:
    # Walk upwards so the script also works when launched outside the workspace.
    for candidate in Path(__file__).resolve().parents:
        if (candidate / "src").is_dir():
            return candidate
    # fallback to current working directory
    return Path.cwd()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("ROS Command Runner")
        self.resize(900, 500)

        self.workspace_root = find_workspace_root()
        self.config_path = self.workspace_root / ".ros_cmd_ui_config.json"
        self.current_parameter_file = None
        self.current_parameter_data = None
        self.loading_parameters = False
        self.web_server = None
        self.commands_dirty = False
        self.command_config_mtime = None
        self.settings = QtCore.QSettings("ifc_plus", "ROSCommandUI")
        self.http_access_key = self.settings.value("http_access_key", "")
        if not self.http_access_key:
            self.http_access_key = secrets.token_urlsafe(24)
            self.settings.setValue("http_access_key", self.http_access_key)
            self.settings.sync()
        self.image_view_process = QtCore.QProcess(self)
        self.rviz_process = QtCore.QProcess(self)

        self.tabs = QtWidgets.QTabWidget()
        self.setCentralWidget(self.tabs)

        command_page = QtWidgets.QWidget()
        self.tabs.addTab(command_page, "Commands")
        layout = QtWidgets.QHBoxLayout(command_page)

        # Left: saved commands list
        left = QtWidgets.QVBoxLayout()
        self.list_widget = QtWidgets.QListWidget()
        self.list_widget.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        left.addWidget(QtWidgets.QLabel("Saved commands:"))
        left.addWidget(self.list_widget)

        btns_h = QtWidgets.QHBoxLayout()
        self.load_btn = QtWidgets.QPushButton("Load")
        self.save_btn = QtWidgets.QPushButton("Save")
        self.set_ws_btn = QtWidgets.QPushButton("Set workspace")
        btns_h.addWidget(self.load_btn)
        btns_h.addWidget(self.save_btn)
        btns_h.addWidget(self.set_ws_btn)
        left.addLayout(btns_h)

        layout.addLayout(left, 2)

        # Right: editor and controls
        right = QtWidgets.QVBoxLayout()
        form = QtWidgets.QFormLayout()
        self.name_edit = QtWidgets.QLineEdit()
        self.cmd_edit = QtWidgets.QPlainTextEdit()
        self.source_checkbox = QtWidgets.QCheckBox("Source workspace before running")
        self.source_checkbox.setChecked(True)
        form.addRow("Name:", self.name_edit)
        form.addRow("Command:", self.cmd_edit)
        form.addRow("", self.source_checkbox)
        right.addLayout(form)

        act_h = QtWidgets.QHBoxLayout()
        self.add_btn = QtWidgets.QPushButton("Add")
        self.update_btn = QtWidgets.QPushButton("Update")
        self.remove_btn = QtWidgets.QPushButton("Remove")
        act_h.addWidget(self.add_btn)
        act_h.addWidget(self.update_btn)
        act_h.addWidget(self.remove_btn)
        right.addLayout(act_h)

        run_h = QtWidgets.QHBoxLayout()
        self.run_sel_btn = QtWidgets.QPushButton("Run Selected")
        self.run_all_btn = QtWidgets.QPushButton("Run All")
        self.catkin_btn = QtWidgets.QPushButton("Run catkin_make")
        run_h.addWidget(self.run_sel_btn)
        run_h.addWidget(self.run_all_btn)
        run_h.addWidget(self.catkin_btn)
        right.addLayout(run_h)

        info = QtWidgets.QLabel("Workspace: {}".format(self.workspace_root))
        info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        right.addWidget(info)
        self.workspace_label = info

        layout.addLayout(right, 3)

        self.create_parameter_page()
        self.create_image_view_page()
        self.create_rviz_page()

        # Connections
        self.add_btn.clicked.connect(self.add_command)
        self.update_btn.clicked.connect(self.update_command)
        self.remove_btn.clicked.connect(self.remove_command)
        self.load_btn.clicked.connect(self.load_config)
        self.save_btn.clicked.connect(self.save_config)
        self.set_ws_btn.clicked.connect(self.set_workspace)
        self.run_sel_btn.clicked.connect(self.run_selected)
        self.run_all_btn.clicked.connect(self.run_all)
        self.catkin_btn.clicked.connect(self.run_catkin_make)
        self.list_widget.itemSelectionChanged.connect(self.on_selection_changed)
        self.list_widget.itemDoubleClicked.connect(self.on_item_double_clicked)
        self.image_view_process.started.connect(self.on_image_view_started)
        self.image_view_process.finished.connect(self.on_image_view_finished)
        self.image_view_process.errorOccurred.connect(self.on_image_view_error)
        self.rviz_process.started.connect(self.on_rviz_started)
        self.rviz_process.finished.connect(self.on_rviz_finished)
        self.rviz_process.errorOccurred.connect(self.on_rviz_error)

        self.terminal_cmd = self.find_terminal_emulator()
        self.command_sync_timer = QtCore.QTimer(self)
        self.command_sync_timer.timeout.connect(self.sync_command_config)
        self.command_sync_timer.start(1000)

        # load existing config if present
        if self.config_path.exists():
            self.load_config(silent=True)
        self.refresh_parameter_files()
        self.start_web_server()

    def create_parameter_page(self):
        page = QtWidgets.QWidget()
        self.tabs.addTab(page, "Config Parameters")
        page_layout = QtWidgets.QVBoxLayout(page)

        toolbar = QtWidgets.QHBoxLayout()
        self.parameter_filter = QtWidgets.QLineEdit()
        self.parameter_filter.setPlaceholderText("Filter config files...")
        self.refresh_parameters_btn = QtWidgets.QPushButton("Refresh")
        self.save_parameters_btn = QtWidgets.QPushButton("Save Changes")
        self.save_parameters_btn.setEnabled(False)
        toolbar.addWidget(self.parameter_filter, 1)
        toolbar.addWidget(self.refresh_parameters_btn)
        toolbar.addWidget(self.save_parameters_btn)
        page_layout.addLayout(toolbar)

        web_toolbar = QtWidgets.QHBoxLayout()
        self.web_status_label = QtWidgets.QLabel("HTTP service is stopped")
        self.web_status_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.start_web_btn = QtWidgets.QPushButton("Start HTTP")
        self.stop_web_btn = QtWidgets.QPushButton("Stop HTTP")
        self.stop_web_btn.setEnabled(False)
        web_toolbar.addWidget(self.web_status_label, 1)
        web_toolbar.addWidget(self.start_web_btn)
        web_toolbar.addWidget(self.stop_web_btn)
        page_layout.addLayout(web_toolbar)

        key_toolbar = QtWidgets.QHBoxLayout()
        self.http_key_edit = QtWidgets.QLineEdit(self.http_access_key)
        self.http_key_edit.setEchoMode(QtWidgets.QLineEdit.Password)
        self.http_key_edit.setPlaceholderText("自定义 HTTP 访问密钥（至少 12 个字符）")
        self.show_http_key_checkbox = QtWidgets.QCheckBox("显示")
        self.apply_http_key_btn = QtWidgets.QPushButton("应用密钥")
        key_toolbar.addWidget(QtWidgets.QLabel("访问密钥:"))
        key_toolbar.addWidget(self.http_key_edit, 1)
        key_toolbar.addWidget(self.show_http_key_checkbox)
        key_toolbar.addWidget(self.apply_http_key_btn)
        page_layout.addLayout(key_toolbar)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.parameter_files = QtWidgets.QTreeWidget()
        self.parameter_files.setHeaderLabels(["Package / config file"])
        self.parameter_files.setMinimumWidth(300)
        splitter.addWidget(self.parameter_files)

        parameter_panel = QtWidgets.QWidget()
        parameter_layout = QtWidgets.QVBoxLayout(parameter_panel)
        self.parameter_file_label = QtWidgets.QLabel("Select a YAML or JSON config file")
        self.parameter_file_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.parameter_tree = QtWidgets.QTreeWidget()
        self.parameter_tree.setHeaderLabels(["Parameter", "Value", "Type"])
        self.parameter_tree.setAlternatingRowColors(True)
        self.parameter_tree.setColumnWidth(0, 280)
        parameter_layout.addWidget(self.parameter_file_label)
        parameter_layout.addWidget(self.parameter_tree)
        splitter.addWidget(parameter_panel)
        splitter.setStretchFactor(1, 1)
        page_layout.addWidget(splitter)

        self.refresh_parameters_btn.clicked.connect(self.refresh_parameter_files)
        self.save_parameters_btn.clicked.connect(self.save_parameter_file)
        self.parameter_filter.textChanged.connect(self.filter_parameter_files)
        self.parameter_files.itemSelectionChanged.connect(self.load_selected_parameter_file)
        self.parameter_tree.itemChanged.connect(self.parameter_value_changed)
        self.start_web_btn.clicked.connect(self.start_web_server)
        self.stop_web_btn.clicked.connect(self.stop_web_server)
        self.show_http_key_checkbox.toggled.connect(self.set_http_key_visible)
        self.apply_http_key_btn.clicked.connect(self.apply_http_access_key)

    def create_image_view_page(self):
        page = QtWidgets.QWidget()
        self.tabs.addTab(page, "Image View")
        layout = QtWidgets.QVBoxLayout(page)

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel("Image topic:"))
        self.image_topic_edit = QtWidgets.QComboBox()
        self.image_topic_edit.setEditable(True)
        self.image_topic_edit.addItems([
            "/cam_detection/image_raw",
            "/usb_cam/image_raw",
        ])
        controls.addWidget(self.image_topic_edit, 1)
        self.open_image_view_btn = QtWidgets.QPushButton("Open rqt_image_view")
        self.stop_image_view_btn = QtWidgets.QPushButton("Stop")
        self.stop_image_view_btn.setEnabled(False)
        controls.addWidget(self.open_image_view_btn)
        controls.addWidget(self.stop_image_view_btn)
        layout.addLayout(controls)

        self.image_view_status = QtWidgets.QLabel("Select an image topic and open the native rqt_image_view window.")
        self.image_view_status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.image_view_status)

        click_help = QtWidgets.QLabel(
            "Native rqt controls remain available. To publish clicks for the project node, "
            "enable Publish Click Location in rqt_image_view and set its output topic to "
            "/cam_detection/image_raw_mouse_left."
        )
        click_help.setWordWrap(True)
        layout.addWidget(click_help)
        layout.addStretch(1)

        self.open_image_view_btn.clicked.connect(self.open_image_view)
        self.stop_image_view_btn.clicked.connect(self.stop_image_view)

    def open_image_view(self):
        topic = self.image_topic_edit.currentText().strip()
        if not topic:
            self.image_view_status.setText("Enter an image topic first.")
            return
        if self.image_view_process.state() != QtCore.QProcess.NotRunning:
            self.stop_image_view()

        setup_files = [
            Path("/opt/ros") / (os.environ.get("ROS_DISTRO") or "noetic") / "setup.bash",
            self.workspace_root / "devel" / "setup.bash",
        ]
        setup_commands = [f"source {shlex.quote(str(path))}" for path in setup_files if path.exists()]
        setup_commands.append(f"exec rosrun rqt_image_view rqt_image_view {shlex.quote(topic)}")
        self.image_view_status.setText(f"Starting rqt_image_view for {topic}...")
        self.image_view_process.start("/bin/bash", ["-lc", " && ".join(setup_commands)])

    def stop_image_view(self):
        if self.image_view_process.state() == QtCore.QProcess.NotRunning:
            return
        self.image_view_process.terminate()
        if not self.image_view_process.waitForFinished(1500):
            self.image_view_process.kill()
            self.image_view_process.waitForFinished(1000)
        self.image_view_status.setText("rqt_image_view stopped.")

    def on_image_view_started(self):
        self.open_image_view_btn.setEnabled(False)
        self.stop_image_view_btn.setEnabled(True)
        self.image_view_status.setText("rqt_image_view is running in its native window.")

    def on_image_view_finished(self, exit_code, exit_status):
        self.open_image_view_btn.setEnabled(True)
        self.stop_image_view_btn.setEnabled(False)
        if exit_code != 0:
            self.image_view_status.setText(f"rqt_image_view exited with code {exit_code}.")

    def on_image_view_error(self, error):
        self.open_image_view_btn.setEnabled(True)
        self.stop_image_view_btn.setEnabled(False)
        self.image_view_status.setText(f"Failed to start rqt_image_view: {self.image_view_process.errorString()}")

    def create_rviz_page(self):
        page = QtWidgets.QWidget()
        self.tabs.addTab(page, "RViz Point Cloud")
        layout = QtWidgets.QVBoxLayout(page)

        config_layout = QtWidgets.QHBoxLayout()
        config_layout.addWidget(QtWidgets.QLabel("RViz config:"))
        self.rviz_config_edit = QtWidgets.QLineEdit(
            str(
                self.workspace_root
                / "src/drivers/livox_ros_driver/livox_ros_driver/config/display_lidar_points.rviz"
            )
        )
        self.rviz_config_edit.setToolTip(
            "Default config displays /livox/lidar in livox_frame and includes native RViz interaction tools."
        )
        self.browse_rviz_config_btn = QtWidgets.QPushButton("Browse")
        config_layout.addWidget(self.rviz_config_edit, 1)
        config_layout.addWidget(self.browse_rviz_config_btn)
        layout.addLayout(config_layout)

        controls = QtWidgets.QHBoxLayout()
        self.open_rviz_btn = QtWidgets.QPushButton("Open RViz")
        self.stop_rviz_btn = QtWidgets.QPushButton("Stop")
        self.stop_rviz_btn.setEnabled(False)
        controls.addWidget(self.open_rviz_btn)
        controls.addWidget(self.stop_rviz_btn)
        controls.addStretch(1)
        layout.addLayout(controls)

        self.rviz_status = QtWidgets.QLabel(
            "The default configuration visualizes /livox/lidar with livox_frame as the fixed frame."
        )
        self.rviz_status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.rviz_status.setWordWrap(True)
        layout.addWidget(self.rviz_status)

        interaction_help = QtWidgets.QLabel(
            "RViz opens in its native window so all mouse interaction remains available: orbit, pan, zoom, "
            "selection, focus, measurement, pose/goal tools, and Publish Point on /clicked_point."
        )
        interaction_help.setWordWrap(True)
        layout.addWidget(interaction_help)
        layout.addStretch(1)

        self.browse_rviz_config_btn.clicked.connect(self.browse_rviz_config)
        self.open_rviz_btn.clicked.connect(self.open_rviz)
        self.stop_rviz_btn.clicked.connect(self.stop_rviz)

    def browse_rviz_config(self):
        selected, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Select RViz configuration",
            self.rviz_config_edit.text() or str(self.workspace_root),
            "RViz configuration (*.rviz)",
        )
        if selected:
            self.rviz_config_edit.setText(selected)

    def open_rviz(self):
        config_path = Path(self.rviz_config_edit.text().strip()).expanduser()
        if not config_path.is_file() or config_path.suffix.lower() != ".rviz":
            self.rviz_status.setText("Select an existing .rviz configuration file first.")
            return
        if self.rviz_process.state() != QtCore.QProcess.NotRunning:
            self.stop_rviz()

        setup_files = [
            Path("/opt/ros") / (os.environ.get("ROS_DISTRO") or "noetic") / "setup.bash",
            self.workspace_root / "devel" / "setup.bash",
        ]
        setup_commands = [f"source {shlex.quote(str(path))}" for path in setup_files if path.exists()]
        setup_commands.append(f"exec rosrun rviz rviz -d {shlex.quote(str(config_path.resolve()))}")
        self.rviz_status.setText(f"Starting RViz with {config_path.name}...")
        self.rviz_process.start("/bin/bash", ["-lc", " && ".join(setup_commands)])

    def stop_rviz(self):
        if self.rviz_process.state() == QtCore.QProcess.NotRunning:
            return
        self.rviz_process.terminate()
        if not self.rviz_process.waitForFinished(2000):
            self.rviz_process.kill()
            self.rviz_process.waitForFinished(1000)
        self.rviz_status.setText("RViz stopped.")

    def on_rviz_started(self):
        self.open_rviz_btn.setEnabled(False)
        self.stop_rviz_btn.setEnabled(True)
        self.rviz_status.setText("RViz is running in its native interactive window.")

    def on_rviz_finished(self, exit_code, exit_status):
        self.open_rviz_btn.setEnabled(True)
        self.stop_rviz_btn.setEnabled(False)
        if exit_code == 0:
            self.rviz_status.setText("RViz stopped.")
        else:
            self.rviz_status.setText(f"RViz exited with code {exit_code}.")

    def on_rviz_error(self, error):
        self.open_rviz_btn.setEnabled(True)
        self.stop_rviz_btn.setEnabled(False)
        self.rviz_status.setText(f"Failed to start RViz: {self.rviz_process.errorString()}")

    def set_http_key_visible(self, visible):
        mode = QtWidgets.QLineEdit.Normal if visible else QtWidgets.QLineEdit.Password
        self.http_key_edit.setEchoMode(mode)

    def apply_http_access_key(self):
        new_key = self.http_key_edit.text().strip()
        if len(new_key) < 12:
            QtWidgets.QMessageBox.warning(self, "Invalid access key", "Please use an access key with at least 12 characters.")
            return
        self.http_access_key = new_key
        self.settings.setValue("http_access_key", new_key)
        self.settings.sync()
        if self.web_server is not None:
            self.web_server.set_access_token(new_key)
        self.web_status_label.setToolTip("Use the access key shown in the field below to sign in from a browser.")

    @staticmethod
    def local_ip_address():
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect(("8.8.8.8", 80))
            return sock.getsockname()[0]
        except OSError:
            return "127.0.0.1"
        finally:
            sock.close()

    def start_web_server(self):
        if self.web_server is not None:
            return
        try:
            self.web_server = ParameterWebServer(
                self.workspace_root,
                launch_callback=self.launch_remote_command,
                access_token=self.http_access_key,
                port=8765,
            )
            self.web_server.start()
            address = f"http://{self.local_ip_address()}:{self.web_server.port}"
            self.web_status_label.setText(f"LAN editor: {address}")
            self.web_status_label.setToolTip("Web commands can only run entries saved locally in this workspace.")
            self.start_web_btn.setEnabled(False)
            self.stop_web_btn.setEnabled(True)
        except OSError as error:
            self.web_server = None
            self.web_status_label.setText(f"HTTP service failed: {error}")
            QtWidgets.QMessageBox.warning(self, "HTTP service failed", str(error))

    def stop_web_server(self):
        if self.web_server is None:
            return
        self.web_server.stop()
        self.web_server = None
        self.web_status_label.setText("HTTP service is stopped")
        self.start_web_btn.setEnabled(True)
        self.stop_web_btn.setEnabled(False)

    def sync_command_config(self):
        if not self.config_path.exists():
            return
        current_mtime = self.config_path.stat().st_mtime_ns
        if current_mtime == self.command_config_mtime:
            return
        if self.commands_dirty:
            self.workspace_label.setToolTip("Command config changed outside the desktop interface; save or reload to resolve changes.")
            return
        self.load_config(silent=True)

    def closeEvent(self, event):
        self.stop_rviz()
        self.stop_image_view()
        self.stop_web_server()
        super().closeEvent(event)

    def refresh_parameter_files(self):
        self.parameter_files.clear()
        self.parameter_tree.clear()
        self.current_parameter_file = None
        self.current_parameter_data = None
        self.save_parameters_btn.setEnabled(False)
        src_dir = self.workspace_root / "src"
        if not src_dir.is_dir():
            self.parameter_file_label.setText(f"Source directory not found: {src_dir}")
            return

        package_items = {}
        config_files = sorted(
            path for path in src_dir.rglob("*")
            if path.is_file()
            and path.suffix.lower() in {".yaml", ".yml", ".json"}
            and "config" in path.parts
        )
        for path in config_files:
            config_index = max(i for i, part in enumerate(path.parts) if part == "config")
            package_dir = self.find_package_dir(path.parent, src_dir)
            package_name = str(package_dir.relative_to(src_dir))
            package_item = package_items.get(package_name)
            if package_item is None:
                package_item = QtWidgets.QTreeWidgetItem([package_name])
                package_item.setData(0, QtCore.Qt.UserRole, None)
                self.parameter_files.addTopLevelItem(package_item)
                package_items[package_name] = package_item
            display_name = str(Path(*path.parts[config_index + 1:]))
            file_item = QtWidgets.QTreeWidgetItem([display_name])
            file_item.setData(0, QtCore.Qt.UserRole, str(path))
            package_item.addChild(file_item)

        self.parameter_files.expandAll()
        self.parameter_file_label.setText(
            f"Found {len(config_files)} editable YAML/JSON config files under {src_dir}"
        )
        self.filter_parameter_files(self.parameter_filter.text())

    @staticmethod
    def find_package_dir(start_dir, src_dir):
        current = start_dir
        while current != src_dir and src_dir in current.parents:
            if (current / "package.xml").exists():
                return current
            current = current.parent
        return start_dir

    def filter_parameter_files(self, text):
        needle = text.strip().lower()
        for index in range(self.parameter_files.topLevelItemCount()):
            package_item = self.parameter_files.topLevelItem(index)
            package_match = needle in package_item.text(0).lower()
            visible_children = 0
            for child_index in range(package_item.childCount()):
                child = package_item.child(child_index)
                visible = package_match or needle in child.text(0).lower()
                child.setHidden(not visible)
                visible_children += int(visible)
            package_item.setHidden(bool(needle) and visible_children == 0)

    def load_selected_parameter_file(self):
        selected = self.parameter_files.selectedItems()
        if not selected:
            return
        file_name = selected[0].data(0, QtCore.Qt.UserRole)
        if not file_name:
            return
        path = Path(file_name)
        try:
            with open(path, "r", encoding="utf-8") as stream:
                if path.suffix.lower() == ".json":
                    data = json.load(stream)
                else:
                    data = yaml.safe_load(stream)
            if data is None:
                data = {}
            if not isinstance(data, (dict, list)):
                raise ValueError("The file root must be a mapping or list")
        except Exception as error:
            QtWidgets.QMessageBox.critical(self, "Load failed", f"{path}\n\n{error}")
            return

        self.current_parameter_file = path
        self.current_parameter_data = data
        self.parameter_file_label.setText(str(path.relative_to(self.workspace_root)))
        self.loading_parameters = True
        self.parameter_tree.clear()
        self.add_parameter_items(self.parameter_tree.invisibleRootItem(), data, ())
        self.parameter_tree.expandToDepth(1)
        self.loading_parameters = False
        self.save_parameters_btn.setEnabled(False)

    def add_parameter_items(self, parent, value, value_path):
        if isinstance(value, dict):
            for key, child_value in value.items():
                self.add_parameter_item(parent, str(key), child_value, value_path + (key,))
        elif isinstance(value, list):
            for index, child_value in enumerate(value):
                self.add_parameter_item(parent, f"[{index}]", child_value, value_path + (index,))

    def add_parameter_item(self, parent, name, value, value_path):
        is_container = isinstance(value, (dict, list))
        display_value = "" if is_container else self.format_parameter_value(value)
        item = QtWidgets.QTreeWidgetItem([name, display_value, self.parameter_type_name(value)])
        item.setData(0, QtCore.Qt.UserRole, value_path)
        item.setData(1, QtCore.Qt.UserRole, value)
        if not is_container:
            item.setFlags(item.flags() | QtCore.Qt.ItemIsEditable)
        parent.addChild(item)
        if is_container:
            self.add_parameter_items(item, value, value_path)

    @staticmethod
    def format_parameter_value(value):
        if value is None:
            return "null"
        if isinstance(value, bool):
            return "true" if value else "false"
        return str(value)

    @staticmethod
    def parameter_type_name(value):
        if value is None:
            return "null"
        if isinstance(value, bool):
            return "bool"
        if isinstance(value, int):
            return "int"
        if isinstance(value, float):
            return "float"
        if isinstance(value, dict):
            return "map"
        if isinstance(value, list):
            return "list"
        return "string"

    def parameter_value_changed(self, item, column):
        if self.loading_parameters or column != 1 or self.current_parameter_data is None:
            return
        old_value = item.data(1, QtCore.Qt.UserRole)
        try:
            new_value = self.convert_parameter_value(item.text(1), old_value)
        except ValueError as error:
            QtWidgets.QMessageBox.warning(self, "Invalid value", str(error))
            self.loading_parameters = True
            item.setText(1, self.format_parameter_value(old_value))
            self.loading_parameters = False
            return

        value_path = item.data(0, QtCore.Qt.UserRole)
        target = self.current_parameter_data
        for key in value_path[:-1]:
            target = target[key]
        target[value_path[-1]] = new_value
        item.setData(1, QtCore.Qt.UserRole, new_value)
        item.setText(2, self.parameter_type_name(new_value))
        self.save_parameters_btn.setEnabled(True)

    @staticmethod
    def convert_parameter_value(text, old_value):
        text = text.strip()
        if isinstance(old_value, bool):
            values = {"true": True, "false": False, "1": True, "0": False}
            if text.lower() not in values:
                raise ValueError("Boolean values must be true, false, 1, or 0.")
            return values[text.lower()]
        if isinstance(old_value, int) and not isinstance(old_value, bool):
            try:
                return int(text)
            except ValueError as error:
                raise ValueError("This parameter requires an integer.") from error
        if isinstance(old_value, float):
            try:
                return float(text)
            except ValueError as error:
                raise ValueError("This parameter requires a number.") from error
        if old_value is None:
            return yaml.safe_load(text)
        return text

    def save_parameter_file(self):
        if self.current_parameter_file is None:
            return
        path = self.current_parameter_file
        try:
            temporary_path = path.with_name(path.name + ".tmp")
            with open(temporary_path, "w", encoding="utf-8") as stream:
                if path.suffix.lower() == ".json":
                    json.dump(self.current_parameter_data, stream, indent=2, ensure_ascii=False)
                    stream.write("\n")
                else:
                    yaml.safe_dump(
                        self.current_parameter_data,
                        stream,
                        default_flow_style=False,
                        allow_unicode=True,
                        sort_keys=False,
                    )
            os.replace(temporary_path, path)
            self.save_parameters_btn.setEnabled(False)
            QtWidgets.QMessageBox.information(self, "Saved", f"Saved parameters to {path}")
        except Exception as error:
            QtWidgets.QMessageBox.critical(self, "Save failed", str(error))

    def find_terminal_emulator(self):
        # Prefer gnome-terminal, konsole, xterm
        for name in ("gnome-terminal", "konsole", "xterm"):
            if shutil.which(name):
                return name
        return None

    def set_workspace(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Select workspace root", str(self.workspace_root))
        if d:
            restart_web_server = self.web_server is not None
            if restart_web_server:
                self.stop_web_server()
            self.workspace_root = Path(d)
            self.config_path = self.workspace_root / ".ros_cmd_ui_config.json"
            self.workspace_label.setText(f"Workspace: {self.workspace_root}")
            self.refresh_parameter_files()
            if restart_web_server:
                self.start_web_server()

    def add_command(self):
        name = self.name_edit.text().strip() or self.cmd_edit.toPlainText().strip()
        cmd = self.cmd_edit.toPlainText().strip()
        if not cmd:
            QtWidgets.QMessageBox.warning(self, "Empty command", "Please enter a command to add.")
            return
        item = QtWidgets.QListWidgetItem(name)
        item.setData(QtCore.Qt.UserRole, {"cmd": cmd, "source": self.source_checkbox.isChecked()})
        self.list_widget.addItem(item)
        self.commands_dirty = True

    def update_command(self):
        items = self.list_widget.selectedItems()
        if not items:
            return
        item = items[0]
        name = self.name_edit.text().strip() or self.cmd_edit.toPlainText().strip()
        cmd = self.cmd_edit.toPlainText().strip()
        if not cmd:
            QtWidgets.QMessageBox.warning(self, "Empty command", "Please enter a command to update.")
            return
        item.setText(name)
        item.setData(QtCore.Qt.UserRole, {"cmd": cmd, "source": self.source_checkbox.isChecked()})
        self.commands_dirty = True

    def remove_command(self):
        selected_items = self.list_widget.selectedItems()
        for it in selected_items:
            self.list_widget.takeItem(self.list_widget.row(it))
        if selected_items:
            self.commands_dirty = True

    def on_selection_changed(self):
        items = self.list_widget.selectedItems()
        if not items:
            return
        data = items[0].data(QtCore.Qt.UserRole)
        self.name_edit.setText(items[0].text())
        self.cmd_edit.setPlainText(data.get("cmd", ""))
        self.source_checkbox.setChecked(bool(data.get("source", True)))

    def on_item_double_clicked(self, item):
        # run the double-clicked command
        self.launch_command(item.data(QtCore.Qt.UserRole)["cmd"], item.data(QtCore.Qt.UserRole).get("source", True))

    def run_selected(self):
        items = self.list_widget.selectedItems()
        if not items:
            QtWidgets.QMessageBox.information(self, "No selection", "Select one or more commands to run.")
            return
        for it in items:
            data = it.data(QtCore.Qt.UserRole)
            self.launch_command(data["cmd"], data.get("source", True))

    def run_all(self):
        for i in range(self.list_widget.count()):
            it = self.list_widget.item(i)
            data = it.data(QtCore.Qt.UserRole)
            self.launch_command(data["cmd"], data.get("source", True))

    def run_catkin_make(self):
        cmd = f"cd {str(self.workspace_root)} && catkin_make"
        self.launch_command(cmd, source=False)

    def launch_remote_command(self, cmd: str, source: bool = True):
        return self.launch_command(cmd, source, show_errors=False)

    def launch_command(self, cmd: str, source: bool = True, show_errors: bool = True):
        commands = []
        if source:
            setup = self.workspace_root / "devel" / "setup.bash"
            if setup.exists():
                commands.append(f"source {shlex.quote(str(setup))}")
        commands.append(cmd)

        if self.terminal_cmd is None:
            message = "No supported terminal emulator found (gnome-terminal, konsole, or xterm)."
            if show_errors:
                QtWidgets.QMessageBox.critical(self, "Launch failed", message)
            return False

        shell_command = " && ".join(commands)
        wrapped_command = (
            f"{shell_command}; status=$?; "
            "printf '\\n[Process finished: %s]\\n' \"$status\"; "
            "exec /bin/bash"
        )
        if self.terminal_cmd == "gnome-terminal":
            terminal_args = [self.terminal_cmd, "--", "/bin/bash", "-ic", wrapped_command]
        elif self.terminal_cmd == "konsole":
            terminal_args = [self.terminal_cmd, "-e", "/bin/bash", "-ic", wrapped_command]
        else:
            terminal_args = [self.terminal_cmd, "-e", "/bin/bash", "-ic", wrapped_command]
        try:
            subprocess.Popen(terminal_args, cwd=str(self.workspace_root))
        except OSError as error:
            if show_errors:
                QtWidgets.QMessageBox.critical(self, "Launch failed", str(error))
            return False
        return True

    def save_config(self):
        data = []
        for i in range(self.list_widget.count()):
            it = self.list_widget.item(i)
            data.append({
                "name": it.text(),
                "cmd": it.data(QtCore.Qt.UserRole)["cmd"],
                "source": it.data(QtCore.Qt.UserRole).get("source", True),
            })
        try:
            with open(self.config_path, "w", encoding="utf-8") as f:
                json.dump({"workspace": str(self.workspace_root), "commands": data}, f, indent=2)
            self.command_config_mtime = self.config_path.stat().st_mtime_ns
            self.commands_dirty = False
            QtWidgets.QMessageBox.information(self, "Saved", f"Saved commands to {self.config_path}")
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Save failed", str(e))

    def load_config(self, silent: bool = False):
        if not self.config_path.exists():
            if not silent:
                QtWidgets.QMessageBox.information(self, "No config", f"No config found at {self.config_path}")
            return
        try:
            with open(self.config_path, "r", encoding="utf-8") as f:
                j = json.load(f)
            self.list_widget.clear()
            for entry in j.get("commands", []):
                item = QtWidgets.QListWidgetItem(entry.get("name", entry.get("cmd", "")))
                item.setData(QtCore.Qt.UserRole, {"cmd": entry.get("cmd", ""), "source": entry.get("source", True)})
                self.list_widget.addItem(item)
            self.workspace_root = Path(j.get("workspace", str(self.workspace_root)))
            self.config_path = self.workspace_root / ".ros_cmd_ui_config.json"
            self.command_config_mtime = self.config_path.stat().st_mtime_ns
            self.commands_dirty = False
            self.workspace_label.setText(f"Workspace: {self.workspace_root}")
            if not silent:
                QtWidgets.QMessageBox.information(self, "Loaded", f"Loaded {len(j.get('commands', []))} commands")
        except Exception as e:
            # show errors even in silent mode because failing to load is important
            QtWidgets.QMessageBox.critical(self, "Load failed", str(e))


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
