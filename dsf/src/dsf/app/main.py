import threading
import time
import uvicorn

from dsf.transport_layer.edgeflux_ws import EdgefluxWsClient
from dsf.adapters.rover_edgeflux import RoverEdgefluxAdapter
from dsf.core.controller import CoreController
from dsf.core.telemetry import TelemetryStore
from dsf.core.mission_controller import MissionController
from dsf.dashboard.api import create_api
from dsf.app.settings import settings

def control_loop(controller: CoreController, mission: MissionController, rate_hz: float = 20.0):
    dt = 1.0 / rate_hz
    while True:
        t0 = time.time()

        # Safety first
        controller.tick()

        # Mission logic (only acts if mode == AUTO etc.)
        mission.tick()

        time.sleep(max(0.0, dt - (time.time() - t0)))

def main():
    telemetry_rover = TelemetryStore()
    ws_rover = EdgefluxWsClient(settings.EDGEFLUX_WS_URI)

    rover = RoverEdgefluxAdapter(ws_client=ws_rover, telemetry=telemetry_rover)
    rover.connect()

    controller = CoreController(rover)
    mission_controller = MissionController(controller, telemetry_rover)

    ns = settings.ROVER_NAMESPACE
    ws_rover.subscribe(f"{ns}{settings.TOPIC_ODOM_FILTERED}", telemetry_rover.update_odometry)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_HEADING}", telemetry_rover.update_heading)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_BATTERY}", telemetry_rover.update_battery)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_ODOM}", telemetry_rover.update_odometry_raw)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_LIDAR}", telemetry_rover.update_lidar_yaw_estimate)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_LIDAR_SCAN}", telemetry_rover.update_lidar_scan)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_IMU}", telemetry_rover.update_imu)
    ws_rover.subscribe(f"{ns}{settings.TOPIC_LOCOPOS}", telemetry_rover.update_locopos_filtered)

    threading.Thread(
        target=control_loop,
        args=(controller, mission_controller, 20.0),
        daemon=True
    ).start()

    app = create_api(controller, telemetry_rover, mission_controller)
    uvicorn.run(app, host=settings.UVICORN_HOST, port=settings.UVICORN_PORT)

if __name__ == "__main__":
    main()
