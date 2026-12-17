from __future__ import annotations

import argparse
import sys
import time


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Exercise local beep/audio paths used by the tracker settle alert."
    )
    parser.add_argument("--hz", type=int, default=1500, help="Primary beep frequency in Hz.")
    parser.add_argument("--duration-ms", type=int, default=3000, help="Primary beep duration in milliseconds.")
    parser.add_argument("--repeat", type=int, default=3, help="Number of primary beep repetitions.")
    parser.add_argument("--gap-ms", type=int, default=500, help="Gap between repetitions in milliseconds.")
    parser.add_argument(
        "--no-qt",
        action="store_true",
        help="Skip the Qt fallback beep test.",
    )
    return parser.parse_args()


def _test_winsound(hz: int, duration_ms: int, repeat: int, gap_ms: int) -> bool:
    try:
        import winsound
    except Exception as exc:
        print(f"[winsound] unavailable: {exc}")
        return False

    print(f"[winsound] playing {repeat} beep(s) at {hz} Hz for {duration_ms} ms")
    for idx in range(repeat):
        print(f"[winsound] beep {idx + 1}/{repeat}")
        winsound.Beep(int(hz), int(duration_ms))
        if idx + 1 < repeat:
            time.sleep(max(0, gap_ms) / 1000.0)
    print("[winsound] done")
    return True


def _test_qt() -> bool:
    try:
        from PyQt6.QtWidgets import QApplication
    except Exception as exc:
        print(f"[qt] unavailable: {exc}")
        return False

    app = QApplication.instance()
    created = app is None
    if created:
        app = QApplication([])
    print("[qt] triggering QApplication.beep()")
    QApplication.beep()
    if created and app is not None:
        app.quit()
    print("[qt] done")
    return True


def main() -> int:
    args = _parse_args()
    any_ok = False

    print("Beep test starting")
    print(f"Python: {sys.executable}")
    print("")

    if _test_winsound(args.hz, args.duration_ms, args.repeat, args.gap_ms):
        any_ok = True

    if not args.no_qt:
        print("")
        if _test_qt():
            any_ok = True

    print("")
    if any_ok:
        print("Beep test finished")
        return 0

    print("No beep backend was available")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
