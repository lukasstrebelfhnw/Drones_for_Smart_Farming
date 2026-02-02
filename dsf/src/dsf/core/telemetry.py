import threading
import math
from dsf.core import convert

def _safe_cov(mat36, idx, default=0.0):
    try:
        return float(mat36[idx])
    except Exception:
        return float(default)

class TelemetryStore:
    def __init__(self):
        self.data = {
            # --- fused pose odometry/filtered ---
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "fused_yaw": 0.0,         # yaw from odometry/filtered
            "heading_yaw": 0.0,       # yaw from /heading
            "yaw": 0.0,              # final yaw used by nav (choose policy)
            "timestamp": 0.0,        # seconds (float)

            # --- battery ---
            "battery_voltage": 0.0,

            # --- locopos_filtered (PoseWithCovarianceStamped) ---
            "loco_x": 0.0,
            "loco_y": 0.0,
            "loco_z": 0.0,
            "loco_yaw": 0.0,
            "loco_cov_xx": 0.0,
            "loco_cov_yy": 0.0,
            "loco_cov_yaw": 0.0,
            "loco_stamp": 0.0,
            "loco_ok": True,

            # --- imu/data_raw ---
            "imu_wz": 0.0,
            "imu_ax": 0.0,
            "imu_ay": 0.0,
            "imu_stamp": 0.0,

            # --- lidar_yaw_estimate (PoseWithCovarianceStamped) ---
            "lidar_yaw": 0.0,
            "lidar_cov_yaw": 0.0,
            "lidar_stamp": 0.0,
            "lidar_ok": True,

            # --- odom ---
            "odom_stamp": 0.0,
            "odom_x": 0.0,
            "odom_y": 0.0,
            "odom_z": 0.0,
            "odom_yaw": 0.0,
            "odom_vx": 0.0,
            "odom_wz": 0.0,
        }
        self._lock = threading.Lock()

    def update_odometry(self, msg: dict):
        """nav_msgs/msg/Odometry (odometry/filtered)"""
        try:
            stamp = convert._stamp_to_float(msg.get("header", {}).get("stamp"))
            pos = msg["pose"]["pose"]["position"]
            ori = msg["pose"]["pose"]["orientation"]

            x = float(pos["x"])
            y = float(pos["y"])
            z = float(pos.get("z", 0.0))

            qx = float(ori["x"]); qy = float(ori["y"]); qz = float(ori["z"]); qw = float(ori["w"])
            yaw = convert._quat_to_yaw(qx, qy, qz, qw)
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_odometry: invalid message format")
            return

        with self._lock:
            self.data["timestamp"] = stamp
            self.data["x"] = x
            self.data["y"] = y
            self.data["z"] = z
            self.data["fused_yaw"] = yaw
            # Policy: use heading if available; otherwise fused yaw
            self.data["yaw"] = self.data["heading_yaw"] if self.data["heading_yaw"] != 0.0 else yaw

    def update_heading(self, msg: dict):
        """std_msgs/msg/Float64: {"data": <float>}"""
        try:
            yaw = float(msg["data"])
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_heading: invalid message format")
            return

        with self._lock:
            self.data["heading_yaw"] = yaw
            self.data["yaw"] = yaw  # policy: heading wins

    def update_battery(self, msg: dict):
        """sensor_msgs/msg/BatteryState: contains 'voltage'"""
        try:
            v = float(msg["voltage"])
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_battery: invalid message format")
            return

        with self._lock:
            self.data["battery_voltage"] = v

    def update_locopos_filtered(self, msg: dict):
        """geometry_msgs/msg/PoseWithCovarianceStamped"""
        try:
            stamp = convert._stamp_to_float(msg.get("header", {}).get("stamp"))
            pose = msg["pose"]["pose"]
            pos = pose["position"]
            ori = pose["orientation"]
            cov = msg["pose"].get("covariance", [])

            x = float(pos["x"]); y = float(pos["y"]); z = float(pos.get("z", 0.0))
            qx = float(ori["x"]); qy = float(ori["y"]); qz = float(ori["z"]); qw = float(ori["w"])
            yaw = convert._quat_to_yaw(qx, qy, qz, qw)

            cov_xx = _safe_cov(cov, 0, 0.0)
            cov_yy = _safe_cov(cov, 7, 0.0)
            cov_yaw = _safe_cov(cov, 35, 0.0)

            ok = True  # you can implement gating later
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_locopos_filtered: invalid message format")
            return

        with self._lock:
            self.data["loco_stamp"] = stamp
            self.data["loco_x"] = x
            self.data["loco_y"] = y
            self.data["loco_z"] = z
            self.data["loco_yaw"] = yaw
            self.data["loco_cov_xx"] = cov_xx
            self.data["loco_cov_yy"] = cov_yy
            self.data["loco_cov_yaw"] = cov_yaw
            self.data["loco_ok"] = ok

    def update_imu(self, msg: dict):
        """sensor_msgs/msg/Imu"""
        try:
            stamp = convert._stamp_to_float(msg.get("header", {}).get("stamp"))
            av = msg["angular_velocity"]
            la = msg["linear_acceleration"]
            wz = float(av.get("z", 0.0))
            ax = float(la.get("x", 0.0))
            ay = float(la.get("y", 0.0))
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_imu: invalid message format")
            return

        with self._lock:
            self.data["imu_stamp"] = stamp
            self.data["imu_wz"] = wz
            self.data["imu_ax"] = ax
            self.data["imu_ay"] = ay

    def update_lidar_yaw_estimate(self, msg: dict):
        """geometry_msgs/msg/PoseWithCovarianceStamped"""
        try:
            stamp = convert._stamp_to_float(msg.get("header", {}).get("stamp"))
            pose = msg["pose"]["pose"]
            ori = pose["orientation"]
            cov = msg["pose"].get("covariance", [])

            qx = float(ori["x"]); qy = float(ori["y"]); qz = float(ori["z"]); qw = float(ori["w"])
            yaw = convert._quat_to_yaw(qx, qy, qz, qw)
            cov_yaw = _safe_cov(cov, 35, 0.0)

            ok = True  # optionally gate by cov_yaw threshold
        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_lidar_yaw_estimate: invalid message format")
            return

        with self._lock:
            self.data["lidar_stamp"] = stamp
            self.data["lidar_yaw"] = yaw
            self.data["lidar_cov_yaw"] = cov_yaw
            self.data["lidar_ok"] = ok

    def update_odometry_raw(self, msg: dict):
        """
        nav_msgs/msg/Odometry (raw, i.e. /odom)

        Expected JSON shape (Edgeflux/ROS bridge):
        header.stamp.{sec,nanosec}
        pose.pose.position.{x,y,z}
        pose.pose.orientation.{x,y,z,w}
        twist.twist.linear.{x,y,z}
        twist.twist.angular.{x,y,z}
        """
        try:
            stamp = convert._stamp_to_float(msg.get("header", {}).get("stamp"))

            pos = msg["pose"]["pose"]["position"]
            ori = msg["pose"]["pose"]["orientation"]
            tw = msg["twist"]["twist"]
            lin = tw["linear"]
            ang = tw["angular"]

            x = float(pos["x"])
            y = float(pos["y"])
            z = float(pos.get("z", 0.0))

            qx = float(ori["x"])
            qy = float(ori["y"])
            qz = float(ori["z"])
            qw = float(ori["w"])
            yaw = convert._quat_to_yaw(qx, qy, qz, qw)

            vx = float(lin.get("x", 0.0))
            wz = float(ang.get("z", 0.0))

        except (KeyError, TypeError, ValueError):
            print("TelemetryStore.update_odometry_raw: invalid message format")
            return

        with self._lock:
            # pose
            self.data["odom_stamp"] = stamp
            self.data["odom_x"] = x
            self.data["odom_y"] = y
            self.data["odom_z"] = z
            self.data["odom_yaw"] = yaw
            # twist
            self.data["odom_vx"] = vx
            self.data["odom_wz"] = wz


    def get_pose2d_filtered(self):
        with self._lock:
            return {
                "x": self.data["x"],
                "y": self.data["y"],
                "yaw": self.data["yaw"],
                "timestamp": self.data["timestamp"],
            }
    
    def get_heading(self):
        with self._lock:
            return self.data["yaw"]
        
    def get_battery_voltage(self):
        with self._lock:
            return self.data["battery_voltage"]
    
    def get_locopos_filtered(self):
        with self._lock:
            return {
                "x": self.data["loco_x"],
                "y": self.data["loco_y"],
                "z": self.data["loco_z"],
                "yaw": self.data["loco_yaw"],
                "cov_xx": self.data["loco_cov_xx"],
                "cov_yy": self.data["loco_cov_yy"],
                "cov_yaw": self.data["loco_cov_yaw"],
                "timestamp": self.data["loco_stamp"],
                "ok": self.data["loco_ok"],
            }
    
    def get_imu_data(self):
        with self._lock:
            return {
                "wz": self.data["imu_wz"],
                "ax": self.data["imu_ax"],
                "ay": self.data["imu_ay"],
                "timestamp": self.data["imu_stamp"],
            }
    
    def get_lidar_yaw_estimate(self):
        with self._lock:
            return {
                "yaw": self.data["lidar_yaw"],
                "cov_yaw": self.data["lidar_cov_yaw"],
                "timestamp": self.data["lidar_stamp"],
                "ok": self.data["lidar_ok"],
            }
        
    def get_odom_raw(self):
        with self._lock:
            return {
                "x": self.data["odom_x"],
                "y": self.data["odom_y"],
                "z": self.data["odom_z"],
                "yaw": self.data["odom_yaw"],
                "vx": self.data["odom_vx"],
                "wz": self.data["odom_wz"],
                "timestamp": self.data["odom_stamp"],
            }

    def get_latest(self):
        with self._lock:
            return dict(self.data)
