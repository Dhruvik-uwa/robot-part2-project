#!/usr/bin/env python3

import csv
import json
import math
import os
import time
from dataclasses import dataclass, asdict
from datetime import datetime
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy, LaserScan, NavSatFix


EARTH_RADIUS_M = 6371000.0


@dataclass
class WaypointEvent:
    index: int
    latitude: float
    longitude: float
    reached_at: str
    distance_to_target_m: float
    marker_image: Optional[str]
    annotated_image: Optional[str]
    marker_distance_m: Optional[float]
    extra_object_colour: Optional[str]
    extra_object_shape: Optional[str]
    extra_object_distance_from_marker_m: Optional[float]
    extra_object_image: Optional[str]


@dataclass
class Detection:
    colour: str
    shape: str
    bbox: Tuple[int, int, int, int]
    centre: Tuple[int, int]
    area: float
    bearing_rad: float
    lidar_range_m: Optional[float]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def gps_distance_and_bearing(
    lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float
) -> Tuple[float, float]:
    lat1 = math.radians(lat1_deg)
    lat2 = math.radians(lat2_deg)
    dlat = lat2 - lat1
    dlon = math.radians(lon2_deg - lon1_deg)

    a = (
        math.sin(dlat / 2.0) ** 2
        + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2.0) ** 2
    )
    distance = EARTH_RADIUS_M * 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))

    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return distance, math.atan2(y, x)


class MissionController(Node):
    def __init__(self):
        super().__init__("mission_controller")

        self.declare_parameters(
            "",
            [
                ("cmd_vel_topic", "/cmd_vel"),
                ("gps_topic", "/fix"),
                ("scan_topic", "/scan"),
                ("joy_topic", "/joy"),
                ("image_topic", "/camera/image_raw"),
                ("waypoints_flat", [0.0, 0.0]),
                ("waypoint_radius_m", 1.5),
                ("return_radius_m", 1.5),
                ("gps_min_step_for_heading_m", 0.25),
                ("max_linear_speed", 0.28),
                ("max_angular_speed", 0.7),
                ("waypoint_heading_kp", 1.2),
                ("min_auto_linear_speed", 0.08),
                ("obstacle_stop_distance_m", 0.65),
                ("obstacle_slow_distance_m", 1.3),
                ("front_sector_deg", 35.0),
                ("side_sector_deg", 80.0),
                ("weave_enabled", True),
                ("weave_leg_start_index", 0),
                ("weave_leg_end_index", 1),
                ("weave_cone_distance_m", 1.6),
                ("weave_turn_rate", 0.55),
                ("weave_forward_speed", 0.18),
                ("marker_pass_duration_sec", 2.0),
                ("marker_pass_linear_speed", 0.18),
                ("marker_pass_angular_speed", 0.25),
                ("auto_button_index", 0),
                ("manual_button_index", 1),
                ("deadman_axis_indices", [2, 5]),
                ("deadman_pressed_threshold", 0.5),
                ("manual_linear_axis", 1),
                ("manual_angular_axis", 3),
                ("manual_linear_scale", 0.25),
                ("manual_angular_scale", 0.7),
                ("manual_capture_button_index", 2),
                ("save_dir", "/root/ros2_ws/captured_objects"),
                ("camera_horizontal_fov_deg", 69.0),
                ("min_object_area_px", 500.0),
                ("photo_cooldown_sec", 1.0),
                ("capture_objects_in_path", True),
                ("object_in_path_max_distance_m", 2.0),
                ("path_capture_cooldown_sec", 3.0),
            ],
        )

        self.cmd_vel_topic = self.param_str("cmd_vel_topic")
        self.gps_topic = self.param_str("gps_topic")
        self.scan_topic = self.param_str("scan_topic")
        self.joy_topic = self.param_str("joy_topic")
        self.image_topic = self.param_str("image_topic")
        self.waypoints = self.load_waypoints()

        self.waypoint_radius_m = self.param_float("waypoint_radius_m")
        self.return_radius_m = self.param_float("return_radius_m")
        self.gps_min_step_for_heading_m = self.param_float("gps_min_step_for_heading_m")
        self.max_linear_speed = self.param_float("max_linear_speed")
        self.max_angular_speed = self.param_float("max_angular_speed")
        self.waypoint_heading_kp = self.param_float("waypoint_heading_kp")
        self.min_auto_linear_speed = self.param_float("min_auto_linear_speed")
        self.obstacle_stop_distance_m = self.param_float("obstacle_stop_distance_m")
        self.obstacle_slow_distance_m = self.param_float("obstacle_slow_distance_m")
        self.front_sector_rad = math.radians(self.param_float("front_sector_deg"))
        self.side_sector_rad = math.radians(self.param_float("side_sector_deg"))
        self.weave_enabled = self.param_bool("weave_enabled")
        self.weave_leg_start_index = self.param_int("weave_leg_start_index")
        self.weave_leg_end_index = self.param_int("weave_leg_end_index")
        self.weave_cone_distance_m = self.param_float("weave_cone_distance_m")
        self.weave_turn_rate = self.param_float("weave_turn_rate")
        self.weave_forward_speed = self.param_float("weave_forward_speed")
        self.marker_pass_duration_sec = self.param_float("marker_pass_duration_sec")
        self.marker_pass_linear_speed = self.param_float("marker_pass_linear_speed")
        self.marker_pass_angular_speed = self.param_float("marker_pass_angular_speed")
        self.auto_button_index = self.param_int("auto_button_index")
        self.manual_button_index = self.param_int("manual_button_index")
        self.deadman_axis_indices = [
            int(v) for v in self.get_parameter("deadman_axis_indices").value
        ]
        self.deadman_pressed_threshold = self.param_float("deadman_pressed_threshold")
        self.manual_linear_axis = self.param_int("manual_linear_axis")
        self.manual_angular_axis = self.param_int("manual_angular_axis")
        self.manual_linear_scale = self.param_float("manual_linear_scale")
        self.manual_angular_scale = self.param_float("manual_angular_scale")
        self.manual_capture_button_index = self.param_int("manual_capture_button_index")
        self.save_dir = self.param_str("save_dir")
        self.camera_horizontal_fov_rad = math.radians(self.param_float("camera_horizontal_fov_deg"))
        self.min_object_area_px = self.param_float("min_object_area_px")
        self.photo_cooldown_sec = self.param_float("photo_cooldown_sec")
        self.capture_objects_in_path = self.param_bool("capture_objects_in_path")
        self.object_in_path_max_distance_m = self.param_float("object_in_path_max_distance_m")
        self.path_capture_cooldown_sec = self.param_float("path_capture_cooldown_sec")

        os.makedirs(self.save_dir, exist_ok=True)

        self.bridge = CvBridge()
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.create_subscription(NavSatFix, self.gps_topic, self.gps_callback, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(Joy, self.joy_topic, self.joy_callback, 10)
        self.create_subscription(Image, self.image_topic, self.image_callback, 10)

        self.latest_gps: Optional[NavSatFix] = None
        self.previous_gps: Optional[Tuple[float, float]] = None
        self.estimated_heading_rad: Optional[float] = None
        self.latest_scan: Optional[LaserScan] = None
        self.latest_frame: Optional[np.ndarray] = None
        self.latest_joy: Optional[Joy] = None
        self.last_photo_time = 0.0
        self.last_path_capture_time = 0.0
        self.previous_buttons: List[int] = []

        self.mode = "manual"
        self.auto_enabled = False
        self.deadman_pressed = False
        self.current_target_index = 0
        self.returning_home = False
        self.home_position: Optional[Tuple[float, float]] = None
        self.events: List[WaypointEvent] = []
        self.mission_complete = False
        self.pass_until = 0.0
        self.weave_side = 1.0

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Team 15 Part 2 mission controller started.")
        self.get_logger().info(f"Publishing robot velocity to {self.cmd_vel_topic}.")
        self.get_logger().info(f"Loaded {len(self.waypoints)} configured GPS waypoints.")
        self.get_logger().info(
            "Waypoint mission ready. Press X for auto, O for manual. "
            "Hold the back triggers as the dead-man switch in auto mode."
        )

    def param_str(self, name: str) -> str:
        return str(self.get_parameter(name).value)

    def param_float(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def param_int(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def param_bool(self, name: str) -> bool:
        return bool(self.get_parameter(name).value)

    def load_waypoints(self) -> List[Tuple[float, float]]:
        flat = list(self.get_parameter("waypoints_flat").value)
        if len(flat) % 2 != 0:
            self.get_logger().error("waypoints_flat must contain lat/lon pairs.")
            flat = flat[:-1]
        return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]

    def gps_callback(self, msg: NavSatFix):
        if not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude):
            return

        if self.home_position is None:
            self.home_position = (msg.latitude, msg.longitude)
            self.get_logger().info(
                f"Home position captured: {msg.latitude:.8f}, {msg.longitude:.8f}"
            )

        if self.previous_gps is not None:
            dist, bearing = gps_distance_and_bearing(
                self.previous_gps[0], self.previous_gps[1], msg.latitude, msg.longitude
            )
            if dist >= self.gps_min_step_for_heading_m:
                self.estimated_heading_rad = bearing
                self.previous_gps = (msg.latitude, msg.longitude)
        else:
            self.previous_gps = (msg.latitude, msg.longitude)

        self.latest_gps = msg

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def joy_callback(self, msg: Joy):
        self.latest_joy = msg
        if self.button_pressed(msg, self.auto_button_index):
            self.mode = "auto"
            self.auto_enabled = True
            self.get_logger().info("Automated mode enabled.")
        if self.button_pressed(msg, self.manual_button_index):
            self.mode = "manual"
            self.auto_enabled = False
            self.publish_stop()
            self.get_logger().info("Manual mode enabled; automated mode disabled.")

        if self.button_pressed_once(msg, self.manual_capture_button_index):
            self.capture_manual_waypoint()

        self.deadman_pressed = self.deadman_active(msg)
        self.previous_buttons = list(msg.buttons)

    def image_callback(self, msg: Image):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Camera conversion failed: {exc}")

    def button_pressed(self, joy: Joy, index: int) -> bool:
        return 0 <= index < len(joy.buttons) and joy.buttons[index] == 1

    def button_pressed_once(self, joy: Joy, index: int) -> bool:
        if not self.button_pressed(joy, index):
            return False
        if 0 <= index < len(self.previous_buttons):
            return self.previous_buttons[index] == 0
        return True

    def axis(self, joy: Joy, index: int, default: float = 0.0) -> float:
        if 0 <= index < len(joy.axes):
            return float(joy.axes[index])
        return default

    def deadman_active(self, joy: Joy) -> bool:
        if not self.deadman_axis_indices:
            return True
        for index in self.deadman_axis_indices:
            value = self.axis(joy, index, 1.0)
            pressed_amount = (1.0 - value) / 2.0
            if pressed_amount >= self.deadman_pressed_threshold:
                return True
        return False

    def control_loop(self):
        self.maybe_capture_object_in_path()

        if self.mission_complete:
            self.publish_stop()
            return

        if self.mode == "manual":
            self.manual_control()
            return

        if not self.auto_enabled or not self.deadman_pressed:
            self.publish_stop()
            return

        if not self.waypoints:
            self.get_logger().warn("No waypoints configured. Staying stopped.")
            self.publish_stop()
            return

        if self.latest_gps is None:
            self.get_logger().warn("Waiting for GPS fix.")
            self.publish_stop()
            return

        now = time.time()
        if now < self.pass_until:
            self.publish_twist(self.marker_pass_linear_speed, self.marker_pass_angular_speed)
            return

        target = self.current_target()
        if target is None:
            self.finish_mission()
            return

        distance, bearing = gps_distance_and_bearing(
            self.latest_gps.latitude, self.latest_gps.longitude, target[0], target[1]
        )
        radius = self.return_radius_m if self.returning_home else self.waypoint_radius_m
        if distance <= radius:
            self.handle_arrival(distance)
            return

        linear, angular = self.compute_navigation_command(distance, bearing)
        linear, angular = self.apply_weaving(linear, angular)
        linear, angular = self.apply_lidar_safety(linear, angular)
        self.publish_twist(linear, angular)

    def current_target(self) -> Optional[Tuple[float, float]]:
        if self.returning_home:
            return self.home_position
        if self.current_target_index < len(self.waypoints):
            return self.waypoints[self.current_target_index]
        self.returning_home = True
        return self.home_position

    def manual_control(self):
        if self.latest_joy is None:
            self.publish_stop()
            return
        linear = self.axis(self.latest_joy, self.manual_linear_axis) * self.manual_linear_scale
        angular = self.axis(self.latest_joy, self.manual_angular_axis) * self.manual_angular_scale
        linear, angular = self.apply_lidar_safety(linear, angular)
        self.publish_twist(linear, angular)

    def compute_navigation_command(self, distance: float, target_bearing: float) -> Tuple[float, float]:
        if self.estimated_heading_rad is None:
            angular = 0.25
            linear = self.min_auto_linear_speed
            return linear, angular

        heading_error = wrap_angle(target_bearing - self.estimated_heading_rad)
        angular = clamp(
            self.waypoint_heading_kp * heading_error,
            -self.max_angular_speed,
            self.max_angular_speed,
        )
        turn_factor = max(0.25, 1.0 - abs(heading_error) / math.pi)
        distance_factor = clamp(distance / 5.0, 0.25, 1.0)
        linear = max(self.min_auto_linear_speed, self.max_linear_speed * turn_factor * distance_factor)
        return linear, angular

    def apply_weaving(self, linear: float, angular: float) -> Tuple[float, float]:
        if not self.weave_enabled or self.returning_home:
            return linear, angular
        if not (
            self.weave_leg_start_index <= self.current_target_index <= self.weave_leg_end_index
        ):
            return linear, angular

        left = self.sector_min(math.radians(5.0), self.side_sector_rad)
        right = self.sector_min(-self.side_sector_rad, math.radians(-5.0))
        front = self.sector_min(-self.front_sector_rad, self.front_sector_rad)
        closest = min(v for v in [left, right, front] if v is not None) if any(
            v is not None for v in [left, right, front]
        ) else None

        if closest is None or closest > self.weave_cone_distance_m:
            return linear, angular

        if left is not None and right is not None:
            self.weave_side = -1.0 if left < right else 1.0
        angular = self.weave_side * self.weave_turn_rate
        linear = min(linear, self.weave_forward_speed)
        return linear, angular

    def apply_lidar_safety(self, linear: float, angular: float) -> Tuple[float, float]:
        front = self.sector_min(-self.front_sector_rad, self.front_sector_rad)
        if front is None:
            return linear, angular

        if front <= self.obstacle_stop_distance_m and linear > 0.0:
            left = self.sector_min(math.radians(10.0), self.side_sector_rad) or 99.0
            right = self.sector_min(-self.side_sector_rad, math.radians(-10.0)) or 99.0
            turn = -self.max_angular_speed if left < right else self.max_angular_speed
            return 0.0, turn

        if front <= self.obstacle_slow_distance_m and linear > 0.0:
            scale = clamp(
                (front - self.obstacle_stop_distance_m)
                / (self.obstacle_slow_distance_m - self.obstacle_stop_distance_m),
                0.15,
                1.0,
            )
            linear *= scale

        return linear, angular

    def sector_min(self, start_angle: float, end_angle: float) -> Optional[float]:
        if self.latest_scan is None:
            return None

        ranges = self.latest_scan.ranges
        if not ranges:
            return None

        values = []
        for i, value in enumerate(ranges):
            if not math.isfinite(value) or value <= 0.0:
                continue
            angle = self.latest_scan.angle_min + i * self.latest_scan.angle_increment
            if start_angle <= angle <= end_angle:
                values.append(float(value))

        return min(values) if values else None

    def range_at_bearing(self, bearing_rad: float) -> Optional[float]:
        if self.latest_scan is None:
            return None
        index = int(round((bearing_rad - self.latest_scan.angle_min) / self.latest_scan.angle_increment))
        if index < 0 or index >= len(self.latest_scan.ranges):
            return None

        window = self.latest_scan.ranges[max(0, index - 2) : min(len(self.latest_scan.ranges), index + 3)]
        valid = [float(v) for v in window if math.isfinite(v) and v > 0.0]
        return float(np.median(valid)) if valid else None

    def handle_arrival(self, distance_to_target: float):
        if self.returning_home:
            self.get_logger().info("Returned to starting position.")
            self.finish_mission()
            return

        waypoint = self.waypoints[self.current_target_index]
        self.get_logger().info(
            f"Reached waypoint {self.current_target_index + 1}/{len(self.waypoints)} "
            f"within {distance_to_target:.2f} m."
        )
        # For the current milestone we only need waypoint progression, so
        # arrival records are saved without depending on camera captures.
        event = WaypointEvent(
            index=self.current_target_index + 1,
            latitude=waypoint[0],
            longitude=waypoint[1],
            reached_at=datetime.now().isoformat(timespec="seconds"),
            distance_to_target_m=distance_to_target,
            marker_image=None,
            annotated_image=None,
            marker_distance_m=None,
            extra_object_colour=None,
            extra_object_shape=None,
            extra_object_distance_from_marker_m=None,
            extra_object_image=None,
        )
        self.events.append(event)
        self.current_target_index += 1
        self.pass_until = time.time() + self.marker_pass_duration_sec

    def capture_manual_waypoint(self):
        if self.latest_gps is not None:
            waypoint = (self.latest_gps.latitude, self.latest_gps.longitude)
        elif self.home_position is not None:
            waypoint = self.home_position
        else:
            waypoint = (0.0, 0.0)

        event = self.capture_waypoint_event(waypoint, 0.0)
        event.index = len(self.events) + 1
        self.events.append(event)
        self.get_logger().info(
            f"Manual waypoint capture saved as event {event.index}. "
            f"Marker image: {event.marker_image}"
        )

    def maybe_capture_object_in_path(self):
        if not self.capture_objects_in_path:
            return
        if self.latest_frame is None:
            return
        now = time.time()
        if now - self.last_path_capture_time < self.path_capture_cooldown_sec:
            return

        frame = self.latest_frame.copy()
        detections = self.detect_coloured_objects(frame)
        in_path = [
            detection
            for detection in detections
            if abs(detection.bearing_rad) <= self.front_sector_rad
            and detection.lidar_range_m is not None
            and detection.lidar_range_m <= self.object_in_path_max_distance_m
        ]
        if not in_path:
            return

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        annotated = self.annotate_frame(frame.copy(), detections)
        image_path = os.path.join(self.save_dir, f"path_object_{timestamp}.jpg")
        meta_path = os.path.join(self.save_dir, f"path_object_{timestamp}.json")
        cv2.imwrite(image_path, annotated)
        with open(meta_path, "w", encoding="utf-8") as handle:
            json.dump(
                {
                    "captured_at": datetime.now().isoformat(timespec="seconds"),
                    "image": image_path,
                    "objects": [
                        {
                            "colour": detection.colour,
                            "shape": detection.shape,
                            "bearing_rad": detection.bearing_rad,
                            "lidar_range_m": detection.lidar_range_m,
                            "area": detection.area,
                        }
                        for detection in in_path
                    ],
                },
                handle,
                indent=2,
            )
        self.last_path_capture_time = now
        self.get_logger().info(f"Captured coloured object in path: {image_path}")

    def capture_waypoint_event(
        self, waypoint: Tuple[float, float], distance_to_target: float
    ) -> WaypointEvent:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        marker_image = None
        annotated_image = None
        extra_object_image = None
        marker_distance = self.sector_min(-self.front_sector_rad, self.front_sector_rad)
        extra_object = None
        extra_distance = None

        if self.latest_frame is not None and time.time() - self.last_photo_time >= self.photo_cooldown_sec:
            frame = self.latest_frame.copy()
            detections = self.detect_coloured_objects(frame)
            marker = self.best_marker_detection(detections)
            extra_object = self.best_extra_object(detections)

            annotated = self.annotate_frame(frame.copy(), detections)
            prefix = f"wp{self.current_target_index + 1}_{timestamp}"
            marker_image = os.path.join(self.save_dir, f"{prefix}_marker_raw.jpg")
            annotated_image = os.path.join(self.save_dir, f"{prefix}_annotated.jpg")
            cv2.imwrite(marker_image, frame)
            cv2.imwrite(annotated_image, annotated)

            if marker is not None and marker.lidar_range_m is not None:
                marker_distance = marker.lidar_range_m

            if extra_object is not None:
                extra_object_image = os.path.join(self.save_dir, f"{prefix}_extra_object.jpg")
                x, y, w, h = extra_object.bbox
                crop = frame[y : y + h, x : x + w]
                if crop.size > 0:
                    cv2.imwrite(extra_object_image, crop)
                if extra_object.lidar_range_m is not None and marker_distance is not None:
                    extra_distance = abs(extra_object.lidar_range_m - marker_distance)

            self.last_photo_time = time.time()
        else:
            self.get_logger().warn("No camera frame available for waypoint photo.")

        return WaypointEvent(
            index=self.current_target_index + 1,
            latitude=waypoint[0],
            longitude=waypoint[1],
            reached_at=datetime.now().isoformat(timespec="seconds"),
            distance_to_target_m=distance_to_target,
            marker_image=marker_image,
            annotated_image=annotated_image,
            marker_distance_m=marker_distance,
            extra_object_colour=extra_object.colour if extra_object else None,
            extra_object_shape=extra_object.shape if extra_object else None,
            extra_object_distance_from_marker_m=extra_distance,
            extra_object_image=extra_object_image,
        )

    def detect_coloured_objects(self, frame: np.ndarray) -> List[Detection]:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        colour_ranges: Dict[str, List[Tuple[np.ndarray, np.ndarray]]] = {
            "red": [
                (np.array([0, 80, 50]), np.array([10, 255, 255])),
                (np.array([160, 80, 50]), np.array([179, 255, 255])),
            ],
            "orange": [(np.array([5, 100, 80]), np.array([25, 255, 255]))],
            "yellow": [(np.array([25, 80, 80]), np.array([35, 255, 255]))],
            "green": [(np.array([35, 60, 50]), np.array([85, 255, 255]))],
            "blue": [(np.array([90, 60, 50]), np.array([130, 255, 255]))],
            "purple": [(np.array([130, 50, 50]), np.array([160, 255, 255]))],
        }

        detections: List[Detection] = []
        for colour, ranges in colour_ranges.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in ranges:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
            mask = cv2.medianBlur(mask, 5)
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self.min_object_area_px:
                    continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                cx = int(moments["m10"] / moments["m00"])
                cy = int(moments["m01"] / moments["m00"])
                bearing = self.pixel_to_bearing(cx, frame.shape[1])
                detections.append(
                    Detection(
                        colour=colour,
                        shape=self.classify_shape(contour),
                        bbox=(x, y, w, h),
                        centre=(cx, cy),
                        area=float(area),
                        bearing_rad=bearing,
                        lidar_range_m=self.range_at_bearing(bearing),
                    )
                )

        detections.sort(key=lambda d: d.area, reverse=True)
        return detections[:10]

    def pixel_to_bearing(self, x: int, image_width: int) -> float:
        normalised = (float(x) / max(1.0, float(image_width - 1))) - 0.5
        return -normalised * self.camera_horizontal_fov_rad

    def classify_shape(self, contour) -> str:
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0.0:
            return "unknown"
        approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)
        vertices = len(approx)
        if vertices == 3:
            return "triangle"
        if vertices == 4:
            _, _, w, h = cv2.boundingRect(approx)
            ratio = w / float(max(1, h))
            return "square" if 0.85 <= ratio <= 1.15 else "rectangle"
        area = cv2.contourArea(contour)
        circularity = 4.0 * math.pi * area / (perimeter * perimeter)
        if circularity > 0.72:
            return "circle"
        return "polygon"

    def best_marker_detection(self, detections: Sequence[Detection]) -> Optional[Detection]:
        orange = [d for d in detections if d.colour == "orange"]
        return orange[0] if orange else None

    def best_extra_object(self, detections: Sequence[Detection]) -> Optional[Detection]:
        for detection in detections:
            if detection.colour != "orange":
                return detection
        return None

    def annotate_frame(self, frame: np.ndarray, detections: Sequence[Detection]) -> np.ndarray:
        for detection in detections:
            x, y, w, h = detection.bbox
            label = f"{detection.colour} {detection.shape}"
            if detection.lidar_range_m is not None:
                label += f" {detection.lidar_range_m:.2f}m"
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.circle(frame, detection.centre, 5, (0, 0, 255), -1)
            cv2.putText(
                frame,
                label,
                (x, max(22, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2,
            )
        return frame

    def finish_mission(self):
        self.mission_complete = True
        self.publish_stop()
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        json_path = os.path.join(self.save_dir, f"journey_summary_{timestamp}.json")
        csv_path = os.path.join(self.save_dir, f"journey_summary_{timestamp}.csv")
        payload = {
            "completed_at": datetime.now().isoformat(timespec="seconds"),
            "home_position": self.home_position,
            "waypoint_count": len(self.waypoints),
            "events": [asdict(event) for event in self.events],
        }
        with open(json_path, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2)
        with open(csv_path, "w", newline="", encoding="utf-8") as handle:
            fieldnames = list(asdict(self.events[0]).keys()) if self.events else [
                "index",
                "latitude",
                "longitude",
                "reached_at",
            ]
            writer = csv.DictWriter(handle, fieldnames=fieldnames)
            writer.writeheader()
            for event in self.events:
                writer.writerow(asdict(event))
        self.get_logger().info(f"Mission complete. Summary JSON: {json_path}")
        self.get_logger().info(f"Mission complete. Summary CSV: {csv_path}")

    def publish_twist(self, linear: float, angular: float):
        msg = Twist()
        msg.linear.x = float(clamp(linear, -self.max_linear_speed, self.max_linear_speed))
        msg.angular.z = float(clamp(angular, -self.max_angular_speed, self.max_angular_speed))
        self.cmd_pub.publish(msg)

    def publish_stop(self):
        self.publish_twist(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
