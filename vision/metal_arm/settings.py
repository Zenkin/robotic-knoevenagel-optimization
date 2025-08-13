
from dataclasses import dataclass
import os

@dataclass
class Settings:
    teensy_port: str | None = None
    arduino_port: str | None = None
    baud: int = 115200
    camera_index: int = 0
    camera_enabled: bool = True
    controller_enabled: bool = True

    @classmethod
    def from_env(cls):
        def _get(name, default=None):
            v = os.getenv(name, default)
            return None if v in ("", "None", None) else v
        return cls(
            teensy_port=_get("TEENSY_PORT"),
            arduino_port=_get("ARDUINO_PORT"),
            baud=int(os.getenv("BAUD", "115200")),
            camera_index=int(os.getenv("CAMERA_INDEX", "0")),
            camera_enabled=os.getenv("CAMERA_ENABLED", "1") == "1",
            controller_enabled=os.getenv("CONTROLLER_ENABLED", "1") == "1",
        )
