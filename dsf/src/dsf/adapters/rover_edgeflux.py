from __future__ import annotations
from dsf.core import telemetry
from dsf.transport_layer.edgeflux_ws import EdgefluxWsClient
from dsf.app.settings import settings

from dsf.core.commands import (
    CmdSetPosition,
    CmdSetYaw,
    CmdStop,
    CmdEmergencyStop,
    CmdVelocity2D,
    CmdGoal2D,
    CmdAudio,
    CmdLed,
    Pose2D,
)


class RoverEdgefluxAdapter:
    def __init__(
        self,
        ws_client: EdgefluxWsClient | None = None,
        telemetry: telemetry.TelemetryStore | None = None,
        namespace: str | None = None,
    ):
        self.ws_client = ws_client or EdgefluxWsClient(settings.EDGEFLUX_WS_URI)
        self.namespace = namespace or settings.ROVER_NAMESPACE
        self.telemetry = telemetry

    def connect(self) -> None:
        self.ws_client.connect()

    def disconnect(self) -> None:
        self.ws_client.close()

    # ---- unified adapter entrypoint (recommended) ----
    def send(self, cmd) -> None:
        if isinstance(cmd, CmdVelocity2D):
            return self.send_velocity_command(cmd)
        if isinstance(cmd, CmdGoal2D):
            return self.send_goal2d_command(cmd)
        if isinstance(cmd, CmdLed):
            return self.send_led_command(cmd)
        if isinstance(cmd, CmdAudio):
            return self.send_audio_command(cmd)
        if isinstance(cmd, (CmdStop, CmdEmergencyStop)):
            return self.send_stop_command(cmd)
        if isinstance(cmd, CmdSetYaw):
            return self.send_set_yaw_command(cmd)
        

        raise ValueError(f"Unsupported command for RoverEdgefluxAdapter: {cmd!r}")

    # ---- command implementations ----
    def send_stop_command(self, cmd: CmdStop | CmdEmergencyStop) -> None:
        topic = f"{self.namespace}/cmd_vel"
        msg = {
            "linear": {"x": 0.0},
            "angular": {"z": 0.0},
        }
        self.ws_client.publish(topic, msg)

    def send_velocity_command(self, cmd: CmdVelocity2D) -> None:
        topic = f"{self.namespace}/cmd_vel"
        if cmd.vx > settings.ROVER_MAX_LINEAR_SPEED or cmd.vx < -settings.ROVER_MAX_LINEAR_SPEED: # limit speed direction staying the same
            direction = cmd.vx / abs(cmd.vx)
            vx = direction * settings.ROVER_MAX_LINEAR_SPEED
        else:
            vx = cmd.vx

        msg = {
            "linear": {"x": vx},
            "angular": {"z": float(cmd.yaw_rate)},
        }
        self.ws_client.publish(topic, msg)

    def send_goal2d_command(self, cmd: CmdGoal2D) -> None:      #TODO: Define an own function to reach a 2D goal
        #geometry_msgs/Point -> {"x": float, "y": float, "z": float}
        topic = f"{self.namespace}/goal_position"
        msg = {"x": float(cmd.x), "y": float(cmd.y), "z": float(getattr(cmd, "z", 0.0))}
        self.ws_client.publish(topic, msg)

    def send_audio_command(self, cmd: CmdAudio) -> None:
        # std_msgs/String -> {"data": "<name>"}
        topic = f"{self.namespace}/audio"
        msg = {"data": str(cmd.name)}
        self.ws_client.publish(topic, msg)

    def send_led_command(self, cmd: CmdLed) -> None:
        # std_msgs/UInt8 -> {"data": 0..255}
        topic = f"{self.namespace}/cmd_led"
        b = max(0, min(255, int(cmd.brightness)))
        msg = {"data": b}
        self.ws_client.publish(topic, msg)

"""
    def getpose2d_command(self) -> Pose2D:
        if self.telemetry is None:
            raise ValueError("TelemetryStore not set in RoverEdgefluxAdapter")

        tele = self.telemetry.get_pose2d_filtered()
        return Pose2D(
            x=float(tele["x"]),
            y=float(tele["y"]),
            yaw=float(tele["yaw"]),
            timestamp=float(tele["timestamp"]),
        )
"""
