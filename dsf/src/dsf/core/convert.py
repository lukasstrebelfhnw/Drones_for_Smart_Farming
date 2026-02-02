from typing import Any, Dict, Optional
import math


def _stamp_to_float(stamp: Optional[Dict[str, Any]]) -> float:  #ROS2 header.stamp {sec, nanosec}
    if not isinstance(stamp, dict):     #return 0.0 if stamp is None or not a dict
        return 0.0
    sec = float(stamp.get("sec", 0) or 0)
    nsec = float(stamp.get("nanosec", 0) or 0)
    return sec + nsec * 1e-9    # Timestamp in seconds as float

def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:      #Quaternion (x,y,z,w) -> yaw (rad), ROS convention --> yaw (z-axis rotation)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)

def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a

def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))