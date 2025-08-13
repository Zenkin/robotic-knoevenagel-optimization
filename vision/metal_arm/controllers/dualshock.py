
from loguru import logger
try:
    from ..robot import manipulator_legacy  # ensure legacy types import
    from ..robot.manipulator_legacy import Controller as _LegacyController
except Exception as e:
    _LegacyController = None
    _IMPORT_ERR = e

class DualShockController:
    def __init__(self):
        if _LegacyController is None:
            raise RuntimeError(f"Controller backend unavailable: {_IMPORT_ERR}")
        self.impl = _LegacyController()

    def start(self):
        logger.info("Controller: DualShock started")
        try:
            self.impl.run()
        except Exception as e:
            logger.error(f"Controller: error {e}")
