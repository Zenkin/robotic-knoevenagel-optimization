
from loguru import logger
import sys, datetime

def setup_logging(verbose: bool = True):
    fmt = "{time:YYYY-MM-DD HH:mm:ss} | {level:<8} | {message}"
    logger.remove()
    logger.add(sys.stdout, level="DEBUG" if verbose else "INFO", format=fmt, enqueue=False, backtrace=False, diagnose=False)
    logger.opt(colors=False)
    logger.info("Startup")
    return logger
