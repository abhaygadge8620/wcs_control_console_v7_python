"""
@file       main.py
@brief      Desktop application entry point for the WCS control console.
@details    This module creates the Qt application object, assigns the user-facing
            application name, and then hands control to the higher-level startup
            routine in @ref wcs_hmi.app.run_app. It is intentionally small so that
            process bootstrap remains easy to reason about and easy to test.
@author
@date
@version
"""

import sys

from PyQt6.QtWidgets import QApplication

from wcs_hmi.app import run_app


def main() -> int:
    """
    @brief      Start the Qt application and delegate to the main bootstrap routine.
    @details    The function constructs the shared QApplication instance required by
                all Qt widgets, applies the visible application name, and then calls
                @ref wcs_hmi.app.run_app to assemble transports, controllers, and the
                main window. The integer returned by the Qt event loop is forwarded to
                the caller so the process can exit with an appropriate status code.
    @return     int Qt process exit status code.
    @see        wcs_hmi.app.run_app
    """
    app = QApplication(sys.argv)
    app.setApplicationName("WCS Control Console V4News")
    return run_app(app)


if __name__ == "__main__":
    raise SystemExit(main())
