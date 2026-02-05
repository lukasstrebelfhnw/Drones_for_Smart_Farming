from dsf.app.settings import AudioName, settings
from fastapi import FastAPI, HTTPException, Body, Form
from fastapi.staticfiles import StaticFiles
from pathlib import Path
from dsf.missions.rehkitz_rescue import RehkitzParams
from dsf.core.commands import CmdAudio, CmdLed, CmdSetPosition, CmdSetYaw, CmdVelocity2D, CmdStop, CmdGoal2D


def create_api(controller, telemetry, mission_controller):
    app = FastAPI()
    static_dir = Path(__file__).resolve().parent / "static"
    if static_dir.exists():
        app.mount("/dashboard", StaticFiles(directory=str(static_dir), html=True), name="dashboard")

    @app.get("/")
    def root():
        return {
        "service": "dsf-control",
        "status": "ok",
        "endpoints": ["/docs", "/cmd/vel", "/cmd/stop", "/mission/goal", "/health"]
        }


    @app.get("/health")
    def health():
        return {"ok": True} # TODO: Implement more detailed health checks --> battery, connectivity, etc.
    
    #TODO: get Odometry, battery, heading endpoints
    @app.get("/telemetry/pose")
    def get_pose():
        pose = telemetry.get_pose2d_filtered()
        if pose["timestamp"] == 0.0:
            raise HTTPException(404, "pose_not_available_yet")
        return pose  

    @app.get("/telemetry/battery")
    def get_battery():
        battery = telemetry.get_battery_voltage()
        if battery is None:
            raise HTTPException(404, "battery_not_available_yet")
        return {"battery_voltage": battery}
    
    @app.get("/telemetry/heading")
    def get_heading():
        yaw = telemetry.get_heading()
        if yaw is None:
            raise HTTPException(404, "heading_not_available_yet")
        return {"yaw": yaw}
    
    @app.get("/telemetry/locopos_filtered")
    def get_locopos_filtered():
        locopos = telemetry.get_locopos_filtered()
        if not locopos["ok"]:
            raise HTTPException(404, "locopos_filtered_not_available_yet")
        return locopos

    @app.get("/telemetry/imu")
    def get_imu_data():
        imu = telemetry.get_imu_data()
        return imu

    @app.get("/telemetry/lidar_yaw_estimate")
    def get_lidar_yaw_estimate():
        lidar = telemetry.get_lidar_yaw_estimate()
        if not lidar["ok"]:
            raise HTTPException(404, "lidar_yaw_estimate_not_available_yet")
        return lidar
    
    @app.get("/telemetry/odom_raw")
    def get_odom_raw():
        odom = telemetry.get_odom_raw()
        return odom

    @app.post("/cmd/vel")
    def cmd_vel(vx: float, yaw_rate: float):
        controller.send(CmdVelocity2D(vx, yaw_rate))
        return {"status": "ok"}

    @app.post("/cmd/stop")
    def stop():
        controller.send(CmdStop())
        return {"status": "stopped"}

    @app.post("/mission/goal")
    def goal(x: float, y: float):
        mission_controller.start_goto(CmdSetPosition(x=x, y=y))  
        return {"status": "goal_started", "goal": {"x": x, "y": y}}

    @app.post("/mission/cancel")
    def cancel_mission():
        mission_controller.cancel()
        return {"status": "mission_cancelled"}

    # Optional: Status endpoint
    @app.get("/mission/status")
    def mission_status():
        return mission_controller.get_status() if hasattr(mission_controller, "get_status") else {"status": "ok"}

    @app.post("/mission/rehkitz/start")
    def rehkitz_start(payload: dict = Body(...)):
        try:
            start = payload["start"]
            end = payload["end"]
            corners = payload["field_corners"]
            rehkitz = payload.get("rehkitz_positions", [])
            params_in = payload.get("params", {})

            start = (float(start[0]), float(start[1]))
            end = (float(end[0]), float(end[1]))
            corners = [(float(p[0]), float(p[1])) for p in corners]
            rehkitz = [(float(p[0]), float(p[1])) for p in rehkitz]

            base = RehkitzParams()
            params = RehkitzParams(
                lane_spacing=float(params_in.get("lane_spacing", base.lane_spacing)),
                avoid_radius=float(params_in.get("avoid_radius", base.avoid_radius)),
                avoid_margin=float(params_in.get("avoid_margin", base.avoid_margin)),
                avoid_hysteresis=float(params_in.get("avoid_hysteresis", base.avoid_hysteresis)),
                lidar_forward_deg=float(params_in.get("lidar_forward_deg", base.lidar_forward_deg)),
                lidar_detect_dist=float(params_in.get("lidar_detect_dist", base.lidar_detect_dist)),
                lidar_side_offset=float(params_in.get("lidar_side_offset", base.lidar_side_offset)),
                lidar_min_points=int(params_in.get("lidar_min_points", base.lidar_min_points)),
            )
        except Exception:
            raise HTTPException(400, "invalid_payload")

        mission_controller.start_rehkitz(
            start=start,
            end=end,
            field_corners=corners,
            rehkitz_positions=rehkitz,
            params=params,
        )
        return {"status": "rehkitz_started"}

    @app.post("/mission/rehkitz/start_form")
    def rehkitz_start_form(
        field_corners: str = Form(...),
        lane_spacing: float = Form(...),
        avoid_radius: float = Form(0.5),
        enable_lidar_avoid: str | None = Form(None),
        enable_rehkitz_avoid: str | None = Form(None),
        rehkitz_positions: str = Form(""),
        start: str | None = Form(None),
        end: str | None = Form(None),
    ):
        def _parse_points(text: str):
            pts = []
            for raw in text.replace(";", "\n").splitlines():
                s = raw.strip()
                if not s:
                    continue
                s = s.replace(",", " ").replace("/", " ")
                parts = [p for p in s.split() if p]
                if len(parts) < 2:
                    continue
                pts.append((float(parts[0]), float(parts[1])))
            return pts

        corners = _parse_points(field_corners)
        if len(corners) != 4:
            raise HTTPException(400, "field_corners_need_4_points")

        rehkitz = _parse_points(rehkitz_positions)

        def _parse_optional(pt: str | None, fallback: tuple[float, float]):
            if not pt:
                return fallback
            pts = _parse_points(pt)
            return pts[0] if pts else fallback

        start_pt = _parse_optional(start, corners[0])
        end_pt = _parse_optional(end, corners[0])

        base = RehkitzParams()
        lidar_on = enable_lidar_avoid in ("on", "1", "true", "True")
        rehkitz_on = enable_rehkitz_avoid in ("on", "1", "true", "True")
        params = RehkitzParams(
            lane_spacing=float(lane_spacing),
            avoid_radius=float(avoid_radius),
            enable_lidar_avoid=lidar_on,
            enable_rehkitz_avoid=rehkitz_on,
        )

        mission_controller.start_rehkitz(
            start=start_pt,
            end=end_pt,
            field_corners=corners,
            rehkitz_positions=rehkitz,
            params=params,
        )
        return {"status": "rehkitz_started"}

    @app.post("/mission/rehkitz/add")
    def rehkitz_add(x: float, y: float):
        mission_controller.add_rehkitz_position(x, y)
        return {"status": "rehkitz_added", "x": x, "y": y}

    @app.post("/mission/rehkitz/remove")
    def rehkitz_remove(index: int):
        mission_controller.remove_rehkitz_position(index)
        return {"status": "rehkitz_removed", "index": index}

    
    @app.post("/led/set")
    def led_set(brightness: int):
        controller.send(CmdLed(brightness=brightness))
        return {"status": f"led_set_to_{brightness}"}
    
    @app.post("/led/off")
    def led_off():
        controller.send(CmdLed(brightness=0))
        return {"status": "led_turned_off"}
    
    @app.post("/led/on")
    def led_on():
        controller.send(CmdLed(brightness=255))
        return {"status": "led_turned_on"}
    
    @app.post("/set_yaw")
    def set_yaw(yaw: float):
        controller.send(CmdSetYaw(yaw=yaw))
        return {"status": f"yaw_set_to_{yaw}"}
    
    @app.post("/audio/play")
    def play_audio(name: AudioName):
        print(f"Playing audio: {name.value}")
        controller.send(CmdAudio(name=name.value))
        return {"status": f"audio_{name}_played"}

    @app.post("/settings/rover_max_speed")
    def set_rover_max_speed(value: float):
        try:
            settings.ROVER_MAX_LINEAR_SPEED = float(value)
        except Exception:
            raise HTTPException(400, "invalid_value")
        return {"status": "ok", "rover_max_linear_speed": settings.ROVER_MAX_LINEAR_SPEED}

    @app.post("/settings/pose_source")
    def set_pose_source(value: str):
        if value not in ("odom_filtered", "locopos_filtered"):
            raise HTTPException(400, "invalid_value")
        settings.POSE_SOURCE = value
        return {"status": "ok", "pose_source": settings.POSE_SOURCE}

    @app.post("/settings/yaw_source")
    def set_yaw_source(value: str):
        if value not in ("heading", "lidar", "odom"):
            raise HTTPException(400, "invalid_value")
        settings.YAW_SOURCE = value
        return {"status": "ok", "yaw_source": settings.YAW_SOURCE}

    return app
