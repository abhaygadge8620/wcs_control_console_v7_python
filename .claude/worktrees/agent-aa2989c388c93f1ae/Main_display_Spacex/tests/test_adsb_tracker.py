from modules.adsb_tracker import ADSBTrackerModule


def test_adsb_track_survives_temporary_ownship_nav_drop():
    tracker = ADSBTrackerModule(max_track_age_sec=15.0, max_radius_km=100.0)
    tracker.configure_display_smoothing(
        smoothing_sec=0.0,
        prediction_hold_sec=5.0,
        drop_after_sec=5.0,
    )

    tracker.set_own_gps(lat=24.0, lon=67.0, alt_m=0.0, course_deg=0.0)
    tracker._ingest_basesation_line(
        "MSG,3,1,1,ABC123,1,2026/06/29,00:00:00.000,2026/06/29,00:00:00.000,"
        ",10000,200,90,24.0100,67.0000,0,1234,0,0,0,0"
    )

    initial = tracker.get_snapshot()
    assert len(initial["aircraft"]) == 1

    tracker.set_own_gps(lat=None, lon=None, alt_m=0.0, course_deg=0.0)
    tracker._ingest_basesation_line(
        "MSG,1,1,1,ABC123,1,2026/06/29,00:00:01.000,2026/06/29,00:00:01.000,"
        "TEST123,,,,,,,,,,"
    )

    after_nav_drop = tracker.get_snapshot()
    assert len(after_nav_drop["aircraft"]) == 1
    assert after_nav_drop["aircraft"][0]["hex"] == "ABC123"
