# ==============================================================================
# @file    logger.py
# @brief   Logging utility module for OWL MD-860 Camera Interface
# @version 1.2
# @date    2025-04-29
#
# @details
# Logs events to both a central file (`logs/owl_camera.log`) and a module-specific
# log file (e.g., `logs/camera_serial.log`) based on logger name.
# ==============================================================================

import logging
import os

DEFAULT_LOG_FILE = "logs/owl_camera.log"
LOG_DIR = "logs"

def get_logger(name: str = "owl_camera", level=logging.INFO) -> logging.Logger:
    """
    Get a configured logger instance with timestamped messages.
    Logs to both a shared file and a module-specific file.

    Args:
        name (str): Logger name (also used for module-specific log file).
        level (int): Logging level (e.g., logging.INFO, logging.DEBUG).

    Returns:
        logging.Logger: Configured logger instance
    """
    logger = logging.getLogger(name)
    logger.setLevel(level)

    if not logger.handlers:
        os.makedirs(LOG_DIR, exist_ok=True)

        formatter = logging.Formatter(
            "[%(asctime)s] [%(levelname)s] %(message)s",
            datefmt="%Y-%m-%d %H:%M:%S"
        )

        # Console handler
        ch = logging.StreamHandler()
        ch.setFormatter(formatter)
        logger.addHandler(ch)

        # Global log file handler (shared)
        global_log = logging.FileHandler(DEFAULT_LOG_FILE, mode='a')
        global_log.setFormatter(formatter)
        logger.addHandler(global_log)

        # Module-specific log file handler
        module_log_path = os.path.join(LOG_DIR, f"{name}.log")
        module_log = logging.FileHandler(module_log_path, mode='a')
        module_log.setFormatter(formatter)
        logger.addHandler(module_log)

    return logger
