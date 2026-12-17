from __future__ import annotations

import argparse
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.production_check import ReadinessMode, run_tracking_production_checks


def main() -> int:
    parser = argparse.ArgumentParser(description="Run scheduled tracking production-readiness checks.")
    parser.add_argument("--config", default="config.ini")
    parser.add_argument(
        "--mode",
        choices=[mode.value for mode in ReadinessMode],
        default=ReadinessMode.PRODUCTION.value,
        help="Readiness policy to apply.",
    )
    args = parser.parse_args()

    cfg = AppConfig.load(str(Path(args.config)))
    results = run_tracking_production_checks(cfg, mode=args.mode)

    print("STATUS | CHECK | DETAILS")
    failed = False
    for result in results:
        print(f"{result.status:<4} | {result.name:<32} | {result.message}")
        if result.status == "FAIL":
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
