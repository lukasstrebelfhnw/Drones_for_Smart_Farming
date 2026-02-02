from dataclasses import dataclass

@dataclass(frozen=True)
class CmdStop:
    pass

@dataclass(frozen=True)
class CmdEmergencyStop:
    pass

@dataclass(frozen=True)
class CmdVelocity2D:
    vx: float
    yaw_rate: float

@dataclass(frozen=True)
class CmdGoal2D:
    x: float
    y: float
    z: float = 0.0

@dataclass(frozen=True)
class CmdAudio:
    name: str

@dataclass(frozen=True)
class CmdLed:
    brightness: int

@dataclass(frozen=True)
class CmdSetYaw:
    yaw: float

@dataclass(frozen=True)
class CmdSetPosition:
    x: float
    y: float
    z: float

@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float          # rad
    timestamp: float    # unix time or ROS time
    