from dsf.app.settings import AudioName, settings
from fastapi import FastAPI, HTTPException, Body
from dsf.core.commands import CmdAudio, CmdLed, CmdSetPosition, CmdSetYaw, CmdVelocity2D, CmdStop, CmdGoal2D


def create_api(controller, telemetry, mission_controller):
    app = FastAPI()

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
    def goal(x: float, y: float, z: float = Body(0.0)):
        mission_controller.start_goto(CmdSetPosition(x=x, y=y, z=z))  
        return {"status": "goal_started", "goal": {"x": x, "y": y, "z": z}}

    @app.post("/mission/cancel")
    def cancel_mission():
        mission_controller.cancel()
        return {"status": "mission_cancelled"}

    # Optional: Status endpoint
    @app.get("/mission/status")
    def mission_status():
        return mission_controller.get_status() if hasattr(mission_controller, "get_status") else {"status": "ok"}

    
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

    return app