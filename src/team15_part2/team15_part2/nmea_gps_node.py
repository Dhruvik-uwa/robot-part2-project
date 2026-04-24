#!/usr/bin/env python3

import math
from typing import Dict, Optional

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


def dm_to_decimal(value: str, hemisphere: str) -> Optional[float]:
    if not value:
        return None
    raw = float(value)
    degrees = math.floor(raw / 100.0)
    minutes = raw - (degrees * 100.0)
    decimal = degrees + (minutes / 60.0)
    if hemisphere in ("S", "W"):
        decimal *= -1.0
    return decimal


class NmeaGpsNode(Node):
    def __init__(self):
        super().__init__("gps_nmea_bridge")

        self.declare_parameters(
            "",
            [
                ("port", "/dev/ttyACM0"),
                ("baud", 9600),
                ("fix_topic", "/fix"),
                ("frame_id", "gps_link"),
                ("read_timeout_sec", 1.0),
            ],
        )

        self.port = str(self.get_parameter("port").value)
        self.baud = int(self.get_parameter("baud").value)
        self.fix_topic = str(self.get_parameter("fix_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.read_timeout_sec = float(self.get_parameter("read_timeout_sec").value)

        self.publisher = self.create_publisher(NavSatFix, self.fix_topic, 10)
        self.serial_conn = serial.Serial(
            self.port,
            self.baud,
            timeout=self.read_timeout_sec,
        )
        self.latest_data: Dict[str, Optional[float]] = {}
        self.timer = self.create_timer(0.05, self.poll_serial)

        self.get_logger().info(
            f"Reading GPS NMEA from {self.port} at {self.baud} baud and publishing {self.fix_topic}."
        )

    def poll_serial(self):
        try:
            raw = self.serial_conn.readline()
        except serial.SerialException as exc:
            self.get_logger().error(f"GPS serial read failed: {exc}")
            return

        if not raw:
            return

        try:
            line = raw.decode("ascii", errors="ignore").strip()
        except Exception:
            return

        if not line.startswith("$"):
            return

        payload = line.split("*", 1)[0]
        fields = payload.split(",")
        sentence = fields[0]

        if sentence.endswith("GGA"):
            self.handle_gga(fields)
        elif sentence.endswith("RMC"):
            self.handle_rmc(fields)

    def handle_gga(self, fields):
        if len(fields) < 10:
            return
        latitude = dm_to_decimal(fields[2], fields[3])
        longitude = dm_to_decimal(fields[4], fields[5])
        fix_quality = int(fields[6] or 0)
        satellites = int(fields[7] or 0)
        hdop = float(fields[8] or 99.99)
        altitude = float(fields[9] or 0.0)

        self.latest_data.update(
            {
                "latitude": latitude,
                "longitude": longitude,
                "fix_quality": fix_quality,
                "satellites": satellites,
                "hdop": hdop,
                "altitude": altitude,
            }
        )
        self.publish_fix()

    def handle_rmc(self, fields):
        if len(fields) < 7:
            return
        latitude = dm_to_decimal(fields[3], fields[4])
        longitude = dm_to_decimal(fields[5], fields[6])
        status = fields[2]

        self.latest_data.update(
            {
                "latitude": latitude,
                "longitude": longitude,
                "rmc_status": status,
            }
        )
        self.publish_fix()

    def publish_fix(self):
        latitude = self.latest_data.get("latitude")
        longitude = self.latest_data.get("longitude")
        fix_quality = int(self.latest_data.get("fix_quality") or 0)
        rmc_status = self.latest_data.get("rmc_status")

        if latitude is None or longitude is None:
            return

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.latitude = float(latitude)
        msg.longitude = float(longitude)
        msg.altitude = float(self.latest_data.get("altitude") or 0.0)

        if fix_quality > 0 and rmc_status != "V":
            msg.status.status = NavSatStatus.STATUS_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS
        else:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS

        hdop = float(self.latest_data.get("hdop") or 99.99)
        variance = max(1.0, hdop * hdop)
        msg.position_covariance = [
            variance,
            0.0,
            0.0,
            0.0,
            variance,
            0.0,
            0.0,
            0.0,
            variance * 4.0,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NmeaGpsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
