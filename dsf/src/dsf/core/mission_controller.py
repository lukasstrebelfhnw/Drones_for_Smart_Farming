# dsf/core/mission_controller.py
from dsf.core.commands import CmdSetPosition, CmdVelocity2D, CmdStop
from dsf.missions.goto_point import goto_point_step, DEFAULT_GOTO_PARAMS_ROVER
from dsf.missions.rehkitz_rescue import RehkitzRescueMission, RehkitzParams

class MissionController:
    def __init__(self, core_controller, telemetry):
        self.core = core_controller
        self.telemetry = telemetry

        self._mission = "IDLE"          # IDLE | GOTO_POINT | REHKITZ
        self._goal_xy: CmdSetPosition | tuple[float, float, float] | None = None
        self._goto_state: dict = {}
        self._params = DEFAULT_GOTO_PARAMS_ROVER
        self._rehkitz_mission: RehkitzRescueMission | None = None

    def start_goto(self, goal: CmdSetPosition | tuple[float, float]):
        if isinstance(goal, CmdSetPosition):
            self._goal_xy = (goal.x, goal.y)
        else:
            self._goal_xy = goal   
        self._goto_state.clear()
        self._mission = "GOTO_POINT"
        self.core.mode = "AUTO"
        self.core.send(CmdStop())

    def start_rehkitz(
        self,
        start: tuple[float, float],
        end: tuple[float, float],
        field_corners: list[tuple[float, float]],
        rehkitz_positions: list[tuple[float, float]] | None = None,
        params: RehkitzParams | None = None,
    ):
        self._rehkitz_mission = RehkitzRescueMission(
            telemetry=self.telemetry,
            start=start,
            end=end,
            field_corners=field_corners,
            rehkitz_positions=rehkitz_positions or [],
            params=params,
        )
        self._mission = "REHKITZ"
        self.core.mode = "AUTO"
        self.core.send(CmdStop())

    def add_rehkitz_position(self, x: float, y: float):
        if self._rehkitz_mission is not None:
            self._rehkitz_mission.add_rehkitz(x, y)

    def remove_rehkitz_position(self, index: int):
        if self._rehkitz_mission is not None:
            self._rehkitz_mission.remove_rehkitz(index)

    def cancel(self):
        self._mission = "IDLE"
        self._goal_xy = None
        self._goto_state.clear()
        self._rehkitz_mission = None
        self.core.send(CmdStop())

    def tick(self):
        if self._mission == "REHKITZ":
            if self.core.mode != "AUTO" or self._rehkitz_mission is None:
                self.core.send(CmdStop())
                return

            done, v, w = self._rehkitz_mission.tick()
            self.core.send(CmdVelocity2D(vx=v, yaw_rate=w))
            if done:
                self.core.send(CmdStop())
                self._mission = "IDLE"
                self._rehkitz_mission = None
            return

        if self._mission != "GOTO_POINT" or self._goal_xy is None:
            return

        if self.core.mode != "AUTO":
            self.core.send(CmdStop())
            return

        done, v, w = goto_point_step(
            telemetry=self.telemetry,
            goal=self._goal_xy,
            state=self._goto_state,
            params=self._params,
        )

        self.core.send(CmdVelocity2D(vx=v, yaw_rate=w))

        if done:
            self.core.send(CmdStop())
            self._mission = "IDLE"
            self._goal_xy = None

    def get_status(self):
        status = {"mission": self._mission}
        if self._mission == "GOTO_POINT" and self._goal_xy is not None:
            status["goal"] = {"x": self._goal_xy[0], "y": self._goal_xy[1]}
        if self._mission == "REHKITZ" and self._rehkitz_mission is not None:
            status["rehkitz"] = self._rehkitz_mission.get_state()
        return status
