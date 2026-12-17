import pytest

from wcs_hmi.config import AppConfig
from wcs_hmi.tracker.profiles import PROFILE_NAMES, TrackerProfileController

pytestmark = pytest.mark.legacy


def test_legacy_profile_controller_honors_manual_selection() -> None:
    cfg = AppConfig()
    cfg.tracker_profile_selection.mode = "manual"
    cfg.tracker_profile_selection.manual_profile = "very_fast"

    controller = TrackerProfileController(cfg)

    assert controller.selected_profile == "very_fast"
    assert controller.active_profile == "very_fast"


def test_legacy_profile_name_catalog_is_retained() -> None:
    assert "medium" in PROFILE_NAMES
    assert "very_fast" in PROFILE_NAMES
