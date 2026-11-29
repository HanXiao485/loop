#!/usr/bin/env python3

import importlib.util
import math
from pathlib import Path

import numpy as np
import open3d as o3d
import rospy
from geometry_msgs.msg import Point, Vector3
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray

from pointcloud_detection_map.msg import SteelBarInfo, SteelBarInfoArray


def load_steel_module():
    workspace_root = Path(__file__).resolve().parents[4]
    steel_path = workspace_root / "steel.py"
    spec = importlib.util.spec_from_file_location("steel_module", steel_path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def make_point(values):
    point = Point()
    point.x = float(values[0])
    point.y = float(values[1])
    point.z = float(values[2])
    return point


def make_vector(values):
    vector = Vector3()
    vector.x = float(values[0])
    vector.y = float(values[1])
    vector.z = float(values[2])
    return vector


def build_debug_cloud(header, rails):
    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]

    points = []
    for rail in rails:
        for point in rail["points"]:
            points.append((float(point[0]), float(point[1]), float(point[2])))

    msg = PointCloud2()
    msg.header = header
    msg.height = 1
    msg.width = len(points)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.data = np.asarray(points, dtype=np.float32).tobytes() if points else b""
    return msg


class SteelPyRosNode:
    def __init__(self):
        self.steel = load_steel_module()

        self.pcd_path = rospy.get_param("~pcd_path")
        self.marker_topic = rospy.get_param("~marker_topic", "/steel_bar_markers")
        self.info_topic = rospy.get_param("~info_topic", "/steel_bar_info")
        self.debug_cloud_topic = rospy.get_param("~debug_cloud_topic", "/steel_bar_cloud")
        self.frame_id = rospy.get_param("~frame_id", "map")

        self.voxel_size = float(rospy.get_param("~voxel_size", 0.02))
        self.nb_neighbors = int(rospy.get_param("~nb_neighbors", 20))
        self.std_ratio = float(rospy.get_param("~std_ratio", 2.0))

        self.distance_threshold = float(rospy.get_param("~distance_threshold", 0.1))
        self.ransac_n = int(rospy.get_param("~ransac_n", 3))
        self.num_iterations = int(rospy.get_param("~num_iterations", 1000))

        self.eps = float(rospy.get_param("~eps", 0.08))
        self.min_points = int(rospy.get_param("~min_points", 120))

        self.line_distance_threshold = float(rospy.get_param("~line_distance_threshold", 0.03))
        self.line_ransac_n = int(rospy.get_param("~line_ransac_n", 2))
        self.line_num_iterations = int(rospy.get_param("~line_num_iterations", 500))
        self.max_angle_deg = float(rospy.get_param("~max_angle_deg", 60.0))
        self.min_length = float(rospy.get_param("~min_length", 0.30))

        self.marker_line_width = float(rospy.get_param("~marker_line_width", 0.05))
        self.marker_endpoint_radius = float(rospy.get_param("~marker_endpoint_radius", 0.10))
        self.publish_debug_cloud = bool(rospy.get_param("~publish_debug_cloud", True))

        self.info_pub = rospy.Publisher(self.info_topic, SteelBarInfoArray, queue_size=1, latch=True)
        self.marker_pub = rospy.Publisher(self.marker_topic, MarkerArray, queue_size=1, latch=True)
        self.debug_cloud_pub = rospy.Publisher(self.debug_cloud_topic, PointCloud2, queue_size=1, latch=True)

        rospy.loginfo("[pointcloud_detection_map] use steel.py algorithm on %s", self.pcd_path)
        self.process_once()

    def header(self):
        return Header(stamp=rospy.Time.now(), frame_id=self.frame_id)

    def process_once(self):
        pcd = self.steel.load_and_preprocess(
            self.pcd_path,
            voxel_size=self.voxel_size,
            nb_neighbors=self.nb_neighbors,
            std_ratio=self.std_ratio,
        )
        above_ground, _, _ = self.steel.remove_ground(
            pcd,
            distance_threshold=self.distance_threshold,
            ransac_n=self.ransac_n,
            num_iterations=self.num_iterations,
        )
        clusters = self.steel.cluster_objects(above_ground, eps=self.eps, min_points=self.min_points)

        rails = []
        z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        max_angle_rad = math.radians(self.max_angle_deg)
        rospy.loginfo("[pointcloud_detection_map] steel.py found %d candidate clusters", len(clusters))

        for cluster_id, cluster in enumerate(clusters):
            points = np.asarray(cluster.points)
            if len(points) < 10:
                continue

            direction, point_on_line = self.steel.fit_line_custom_ransac(
                points,
                distance_threshold=self.line_distance_threshold,
                ransac_n=self.line_ransac_n,
                num_iterations=self.line_num_iterations,
            )
            if direction is None:
                continue

            angle = math.acos(np.clip(np.abs(np.dot(direction, z_axis)), 0.0, 1.0))
            if angle > max_angle_rad:
                continue

            start, end = self.steel.get_endpoints(points, direction, point_on_line)
            if start[2] > end[2]:
                start, end = end, start
                direction = -direction

            length = float(np.linalg.norm(end - start))
            if length < self.min_length:
                continue

            center = 0.5 * (start + end)
            rails.append({
                "cluster_id": cluster_id,
                "direction": direction,
                "start": start,
                "end": end,
                "center": center,
                "length": length,
                "points": points,
            })

        rospy.loginfo("[pointcloud_detection_map] accepted %d steel bars using steel.py logic", len(rails))
        self.publish_results(rails)

    def publish_results(self, rails):
        header = self.header()

        info_msg = SteelBarInfoArray()
        info_msg.header = header

        markers = MarkerArray()
        delete_marker = Marker()
        delete_marker.header = header
        delete_marker.action = Marker.DELETEALL
        markers.markers.append(delete_marker)

        marker_id = 1
        for rail in rails:
            info = SteelBarInfo()
            info.header = header
            info.id = rail["cluster_id"]
            info.center = make_point(rail["center"])
            info.endpoint_lower = make_point(rail["start"])
            info.endpoint_upper = make_point(rail["end"])
            info.direction = make_vector(rail["direction"])
            info.length = rail["length"]
            info.radius_hint = 0.0
            info.count = int(len(rail["points"]))
            info_msg.bars.append(info)

            line_marker = Marker()
            line_marker.header = header
            line_marker.ns = "steel_bar_line"
            line_marker.id = marker_id
            marker_id += 1
            line_marker.type = Marker.LINE_LIST
            line_marker.action = Marker.ADD
            line_marker.scale.x = self.marker_line_width
            line_marker.color.g = 1.0
            line_marker.color.a = 1.0
            line_marker.points = [make_point(rail["start"]), make_point(rail["end"])]
            markers.markers.append(line_marker)

            start_marker = Marker()
            start_marker.header = header
            start_marker.ns = "steel_bar_endpoint"
            start_marker.id = marker_id
            marker_id += 1
            start_marker.type = Marker.SPHERE
            start_marker.action = Marker.ADD
            start_marker.pose.position = make_point(rail["start"])
            start_marker.pose.orientation.w = 1.0
            start_marker.scale.x = self.marker_endpoint_radius
            start_marker.scale.y = self.marker_endpoint_radius
            start_marker.scale.z = self.marker_endpoint_radius
            start_marker.color.r = 1.0
            start_marker.color.a = 0.9
            markers.markers.append(start_marker)

            end_marker = Marker()
            end_marker.header = header
            end_marker.ns = "steel_bar_endpoint"
            end_marker.id = marker_id
            marker_id += 1
            end_marker.type = Marker.SPHERE
            end_marker.action = Marker.ADD
            end_marker.pose.position = make_point(rail["end"])
            end_marker.pose.orientation.w = 1.0
            end_marker.scale.x = self.marker_endpoint_radius
            end_marker.scale.y = self.marker_endpoint_radius
            end_marker.scale.z = self.marker_endpoint_radius
            end_marker.color.b = 1.0
            end_marker.color.a = 0.9
            markers.markers.append(end_marker)

            text_marker = Marker()
            text_marker.header = header
            text_marker.ns = "steel_bar_text"
            text_marker.id = marker_id
            marker_id += 1
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position = make_point(rail["end"] + np.array([0.0, 0.0, 0.2]))
            text_marker.pose.orientation.w = 1.0
            text_marker.scale.z = 0.25
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0
            text_marker.text = f"id={rail['cluster_id']} len={rail['length']:.2f}"
            markers.markers.append(text_marker)

        self.info_pub.publish(info_msg)
        self.marker_pub.publish(markers)

        if self.publish_debug_cloud:
            self.debug_cloud_pub.publish(build_debug_cloud(header, rails))


if __name__ == "__main__":
    rospy.init_node("pointcloud_detection_map")
    SteelPyRosNode()
    rospy.spin()