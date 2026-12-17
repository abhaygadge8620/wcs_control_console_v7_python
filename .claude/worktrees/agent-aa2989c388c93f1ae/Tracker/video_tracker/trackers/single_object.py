import cv2

from utils.drawing import (
    filter_recent_trajectory,
    draw_help_text,
    get_track_color,
    draw_status_text,
    draw_tracking_box,
    draw_trajectory,
)
from utils.geometry import (
    bbox_center,
    center_to_bbox,
    clamp_bbox_to_frame,
    direction_degrees,
    point_distance,
    point_in_bbox,
)
from utils.kalman import create_center_kalman_filter, smooth_center
from utils.persistence import ensure_output_dir, save_tracks_to_csv, save_tracks_to_json


def create_csrt_tracker():
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
        return cv2.legacy.TrackerCSRT_create()
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()

    raise RuntimeError(
        "CSRT tracker is not available in this OpenCV build. "
        "Install opencv-contrib-python."
    )


class Track:
    def __init__(
        self,
        track_id,
        frame,
        bbox,
        fps,
        frame_index=0,
        max_failed_frames=10,
        use_kalman=True,
    ):
        self.track_id = track_id
        self.label = "manual_csrt"
        self.tracker = create_csrt_tracker()
        self.bbox = tuple(int(v) for v in bbox)
        self.failed_frames = 0
        self.max_failed_frames = max_failed_frames
        self.fps = fps if fps and fps > 0 else 30.0
        self.use_kalman = use_kalman
        self.kalman = create_center_kalman_filter(bbox_center(self.bbox)) if use_kalman else None
        self.speed_px_s = 0.0
        self.direction_deg = None
        self.trajectory = []
        self.color = get_track_color(track_id)
        self.is_active = self.tracker.init(frame, self.bbox)

        if self.is_active:
            self._append_history(frame_index=frame_index, bbox=self.bbox)

    def _append_history(self, frame_index, bbox):
        center_x, center_y = bbox_center(bbox)
        if self.trajectory:
            last_point = self.trajectory[-1]
            last_center = (last_point["center_x"], last_point["center_y"])
            current_center = (center_x, center_y)
            self.speed_px_s = point_distance(last_center, current_center) * self.fps
            self.direction_deg = direction_degrees(last_center, current_center)
        else:
            self.speed_px_s = 0.0
            self.direction_deg = None

        self.trajectory.append(
            {
                "frame_index": frame_index,
                "center_x": round(center_x, 2),
                "center_y": round(center_y, 2),
                "speed_px_s": round(self.speed_px_s, 2),
                "direction_deg": None if self.direction_deg is None else round(self.direction_deg, 2),
                "bbox": [int(v) for v in bbox],
            }
        )

    def update(self, frame, frame_index):
        if not self.is_active:
            self.failed_frames += 1
            return False

        ok, bbox = self.tracker.update(frame)
        if not ok:
            self.failed_frames += 1
            return False

        x, y, w, h = bbox
        center_x, center_y = bbox_center((x, y, w, h))
        if self.kalman is not None:
            center_x, center_y = smooth_center(self.kalman, (center_x, center_y))

        smoothed_bbox = center_to_bbox(center_x, center_y, w, h)
        frame_height, frame_width = frame.shape[:2]
        self.bbox = clamp_bbox_to_frame(smoothed_bbox, frame_width, frame_height)
        self.failed_frames = 0
        self._append_history(frame_index=frame_index, bbox=self.bbox)
        return True

    def should_remove(self):
        return self.failed_frames > self.max_failed_frames

    def to_dict(self):
        return {
            "track_id": self.track_id,
            "label": self.label,
            "speed_px_s": round(self.speed_px_s, 2),
            "direction_deg": None if self.direction_deg is None else round(self.direction_deg, 2),
            "trajectory": self.trajectory,
        }


class TrackerManager:
    def __init__(self, fps=30.0, max_failed_frames=10, default_box_size=80, use_kalman=True):
        self.fps = fps if fps and fps > 0 else 30.0
        self.max_failed_frames = max_failed_frames
        self.default_box_size = default_box_size
        self.use_kalman = use_kalman
        self.tracks = []
        self.finished_tracks = []
        self.next_track_id = 1
        self.frame_index = 0

    def add_track(self, frame, bbox):
        x, y, w, h = [int(v) for v in bbox]
        if w <= 0 or h <= 0:
            print("Object selection cancelled.")
            return None

        track = Track(
            track_id=self.next_track_id,
            frame=frame,
            bbox=(x, y, w, h),
            fps=self.fps,
            frame_index=self.frame_index,
            max_failed_frames=self.max_failed_frames,
            use_kalman=self.use_kalman,
        )

        if not track.is_active:
            print("Tracker initialization failed.")
            return None

        self.tracks.append(track)
        self.next_track_id += 1
        print(f"Added track {track.track_id} at x={x}, y={y}, w={w}, h={h}")
        return track

    def add_track_at_point(self, frame, center_x, center_y, box_size=None):
        if box_size is None:
            box_size = self.default_box_size

        frame_height, frame_width = frame.shape[:2]
        half_size = box_size // 2
        x = max(0, center_x - half_size)
        y = max(0, center_y - half_size)
        w = min(box_size, frame_width - x)
        h = min(box_size, frame_height - y)
        self.add_track(frame, (x, y, w, h))

    def remove_track_at_point(self, point_x, point_y):
        for index in range(len(self.tracks) - 1, -1, -1):
            track = self.tracks[index]
            if point_in_bbox(point_x, point_y, track.bbox):
                removed_track = self.tracks.pop(index)
                self.finished_tracks.append(removed_track)
                print(f"Cancelled track {removed_track.track_id}.")
                return removed_track

        print("No tracker found under the mouse.")
        return None

    def find_track_at_point(self, point_x, point_y):
        for index in range(len(self.tracks) - 1, -1, -1):
            track = self.tracks[index]
            if point_in_bbox(point_x, point_y, track.bbox):
                return track
        return None

    def update(self, frame):
        self.frame_index += 1
        active_tracks = []

        for track in self.tracks:
            track.update(frame, self.frame_index)
            if track.should_remove():
                self.finished_tracks.append(track)
                print(f"Removed track {track.track_id} after repeated tracking failures.")
                continue
            active_tracks.append(track)

        self.tracks = active_tracks

    def draw(self, frame):
        output = frame.copy()
        trail_frames = max(1, int(round(self.fps * 5)))

        for track in self.tracks:
            label = (
                f"ID {track.track_id} | "
                f"{track.speed_px_s:.1f}px/s | "
                f"{'n/a' if track.direction_deg is None else f'{track.direction_deg:.0f}deg'}"
            )
            draw_tracking_box(output, track.bbox, color=track.color, label=label)
            draw_trajectory(
                output,
                filter_recent_trajectory(track.trajectory, self.frame_index, trail_frames),
                color=track.color,
            )

        if self.tracks:
            status = f"Tracking {len(self.tracks)} object(s)"
            color = (0, 255, 0)
        else:
            status = "Idle"
            color = (0, 255, 255)

        draw_status_text(output, status, color=color)
        draw_help_text(
            output,
            "Double-click to track, right-click for tracking menu, q to quit",
        )
        return output

    def save_results(self, output_dir):
        all_tracks = self.finished_tracks + self.tracks
        if not all_tracks:
            print("No CSRT trajectories to save.")
            return

        output_path = ensure_output_dir(output_dir)
        save_tracks_to_json(all_tracks, output_path / "csrt_tracks.json")
        save_tracks_to_csv(all_tracks, output_path / "csrt_tracks.csv")
        print(f"Saved CSRT results to {output_path}")
