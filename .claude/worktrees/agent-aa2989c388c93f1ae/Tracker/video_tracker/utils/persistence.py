import csv
import json
from pathlib import Path


def ensure_output_dir(output_dir):
    path = Path(output_dir)
    path.mkdir(parents=True, exist_ok=True)
    return path


def save_tracks_to_json(tracks, output_path):
    output_path = Path(output_path)
    payload = [track.to_dict() for track in tracks]
    output_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def save_tracks_to_csv(tracks, output_path):
    output_path = Path(output_path)
    with output_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "track_id",
                "label",
                "frame_index",
                "center_x",
                "center_y",
                "speed_px_s",
                "direction_deg",
                "bbox_x",
                "bbox_y",
                "bbox_w",
                "bbox_h",
            ]
        )

        for track in tracks:
            for point in track.trajectory:
                writer.writerow(
                    [
                        track.track_id,
                        getattr(track, "label", "object"),
                        point["frame_index"],
                        point["center_x"],
                        point["center_y"],
                        point["speed_px_s"],
                        point["direction_deg"],
                        point["bbox"][0],
                        point["bbox"][1],
                        point["bbox"][2],
                        point["bbox"][3],
                    ]
                )
