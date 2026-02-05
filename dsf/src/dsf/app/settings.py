from enum import Enum
from pydantic_settings import BaseSettings, SettingsConfigDict
from typing import ClassVar

# --- Audio names ---
class AudioName(str, Enum):
    CAT: str = "cat-meow"
    COW: str = "cow-moo"
    MOWER: str = "lawn-mower"
    STARWARS: str = "StarWars-TheImperialMarch"
    TRACTOR: str = "tractor-engine"

class Settings(BaseSettings):
    model_config = SettingsConfigDict(env_file=".env", extra="ignore")
    # --- Edgeflux / Rover ---
    EDGEFLUX_WS_URI: str = "ws://192.168.42.103:9500"   #Test-Node-Red"ws://127.0.0.1:1880/edgeflux" #Rover WebSocket "ws://192.168.42.103:9500"
    ROVER_NAMESPACE: str = "/iastrasprover103"

    # Rover limits
    ROVER_MAX_LINEAR_SPEED: float = 0.65  # m/s

    # --- Drone / Crazyflie ---
    DRONE_GRPC_HOST: str = "127.0.0.1"
    DRONE_GRPC_PORT: int = 50051
    DRONE_WATCHDOG_INTERVAL: float = 1.0  # seconds

    # --- Uvicorn / API ---
    UVICORN_HOST: str = "0.0.0.0"
    UVICORN_PORT: int = 8082

    # --- Safety ---
    STATE_TIMEOUT: float = 0.5  # seconds

    # --- Audio ---
    AUDIO_TOPIC: str = "/audio"

    # --- LED ---
    LED_TOPIC: str = "/cmd_led"
    LED_OFF: ClassVar[int] = 0
    LED_ON: ClassVar[int] = 255

    # --- Telemetry ---
    TOPIC_ODOM_FILTERED: str = "/odometry/filtered"
    TOPIC_HEADING: str = "/heading"
    TOPIC_BATTERY: str = "/battery_state"
    TOPIC_SET_YAW: str = "/set_yaw" 
    TOPIC_ODOM: str = "/odom"
    TOPIC_LIDAR: str = "/lidar_yaw_estimate"
    TOPIC_LIDAR_SCAN: str = "/scan"
    TOPIC_IMU: str = "/imu/data_raw"
    TOPIC_LOCOPOS: str = "/locopos_filtered"

    # --- Pose selection (GUI configurable) ---
    POSE_SOURCE: str = "odom_filtered"   # "odom_filtered" | "locopos_filtered"
    YAW_SOURCE: str = "heading"          # "heading" | "lidar" | "odom"

    # --- Pose stabilization ---
    POSE_STABILIZE_ENABLE: bool = True
    POSE_LPF_ALPHA: float = 0.15        # [0..1] low-pass smoothing
    POSE_JUMP_MPS: float = 0.6          # [m/s] reject faster jumps
    YAW_JUMP_RPS: float = 2.0           # [rad/s] reject faster jumps
settings = Settings()
