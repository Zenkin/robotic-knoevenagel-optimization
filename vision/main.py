
import argparse
from metal_arm.logging_config import setup_logging
from metal_arm.settings import Settings
from loguru import logger

def main():
    p = argparse.ArgumentParser(description="Metal Arm control (best-practice)")
    p.add_argument("--no-hardware", action="store_true", help="Run without Teensy/Arduino/controllers (vision-only)")
    p.add_argument("--no-camera", action="store_true", help="Disable camera")
    p.add_argument("--camera-index", type=int, default=None, help="Camera index (default from env)")
    p.add_argument("-v", "--verbose", action="store_true", help="Verbose logging")
    p.add_argument("--hold-sec", type=float, default=None,
                   help="Seconds to hold last pose when marker lost (overrides env ARUCO_HOLD_SEC)")
    args = p.parse_args()

    setup_logging(verbose=True if args.verbose else False)
    s = Settings.from_env()
    if args.camera_index is not None:
        s.camera_index = args.camera_index
    if args.no_camera:
        s.camera_enabled = False

    # Ports presence checks (service-like messages)
    if s.teensy_port is None:
        logger.error("Controller: Teensy port not set")
    if s.arduino_port is None:
        logger.error("Controller: Arduino port not set")

    if args.no_hardware:
        # No hardware mode: skip controller/serial init
        logger.info("Run mode: NO-HARDWARE (vision-only)")
    else:
        logger.info("Run mode: hardware")
        # Here you could init serial/controller when available (kept out for safety)

    # Camera / vision
    if s.camera_enabled:
        try:
            from metal_arm.vision.aruco_runner import ArucoRunner
            runner = ArucoRunner(camera_index=s.camera_index)
            if args.hold_sec is not None:
                try:
                    runner.cfg.hold_sec = float(args.hold_sec)
                except Exception:
                    pass
            runner.start()
        except Exception as e:
            logger.error(f"Camera: failed to start ({e})")
    else:
        logger.info("Camera: disabled")

if __name__ == "__main__":
    main()
