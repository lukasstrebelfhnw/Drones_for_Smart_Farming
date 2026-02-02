# dsf/core/mission_controller.py
from dsf.core.commands import CmdSetPosition, CmdVelocity2D, CmdStop
from dsf.missions.goto_point import goto_point_step, DEFAULT_GOTO_PARAMS_ROVER

class MissionController:
    def __init__(self, core_controller, telemetry):
        self.core = core_controller
        self.telemetry = telemetry

        self._mission = "IDLE"          # IDLE | GOTO_POINT
        self._goal_xyz: CmdSetPosition | tuple[float, float, float] | None = None
        self._goto_state: dict = {}
        self._params = DEFAULT_GOTO_PARAMS_ROVER

    def start_goto(self, goal: CmdSetPosition | tuple[float, float, float]):
        if isinstance(goal, CmdSetPosition):
            self._goal_xyz = (goal.x, goal.y, goal.z)
        else:
            self._goal_xyz = goal   
        self._goto_state.clear()
        self._mission = "GOTO_POINT"
        self.core.mode = "AUTO"
        self.core.send(CmdStop())

    def cancel(self):
        self._mission = "IDLE"
        self._goal_xyz = None
        self._goto_state.clear()
        self.core.send(CmdStop())

    def tick(self):
        if self._mission != "GOTO_POINT" or self._goal_xyz is None:
            return

        if self.core.mode != "AUTO":
            self.core.send(CmdStop())
            return

        done, v, w = goto_point_step(
            telemetry=self.telemetry,
            goal=self._goal_xyz,
            state=self._goto_state,
            params=self._params,
        )

        self.core.send(CmdVelocity2D(vx=v, yaw_rate=w))

        if done:
            self.core.send(CmdStop())
            self._mission = "IDLE"
            self._goal_xyz = None
