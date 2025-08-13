
from .base import BaseController
from loguru import logger

class NullController(BaseController):
    def start(self):
        logger.warning("Controller: running in NO-HARDWARE mode")
