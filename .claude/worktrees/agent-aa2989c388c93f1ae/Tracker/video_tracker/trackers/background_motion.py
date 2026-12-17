import cv2

from utils.drawing import (
    draw_help_text,
    draw_status_text,
    draw_tracking_box,
    draw_trajectory,
    filter_recent_trajectory,
    get_track_color,
)
from utils.geometry import (
    bbox_center,
    center_to_bbox,
    clamp_bbox_to_frame,
    direction_degrees,
    point_distance,
)
from utils.kalman import create_center_kalman_filter, smooth_center
from utils.persistence import ensure_output_dir, save_tracks_to_csv, save_tracks_to_json


class MotionTrack:
    def __init__(self, track_id, bbox, fps, frame_index=0, label="motion", use_kalman=True):
        self.track_id = track_id
        self.label = label
        self.bbox = tuple(int(v) for v in bbox)
        self.fps = fps if fps and fps > 0 else 30.0
        self.use_kalman = use_kalman
        self.kalman = create_center_kalman_filter(bbox_center(self.bbox)) if use_kalman else None
        self.missed_frames = 0
        self.speed_px_s = 0.0
        self.direction_deg = None
        self.trajectory = []
        self.color = get_track_color(track_id)
        self._append_history(frame_index, self.bbox)

    def _append_history(self, frame_index, bbox):
        center_x, center_y = bbox_center(bbox)
        if self.trajectory:
            last = self.trajectory[-1]
            previous_center = (last["center_x"], last["center_y"])
            current_center = (center_x, center_y)
            self.speed_px_s = point_distance(previous_center, current_center) * self.fps
            self.direction_deg = direction_degrees(previous_center, current_center)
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

    def update_from_bbox(self, bbox, frame_shape, frame_index):
        x, y, w, h = bbox
        center_x, center_y = bbox_center((x, y, w, h))
        if self.kalman is not None:
            center_x, center_y = smooth_center(self.kalman, (center_x, center_y))

        smoothed_bbox = center_to_bbox(center_x, center_y, w, h)
        frame_height, frame_width = frame_shape[:2]
        self.bbox = clamp_bbox_to_frame(smoothed_bbox, frame_width, frame_height)
        self.missed_frames = 0
        self._append_history(frame_index, self.bbox)

    def to_dict(self):
        return {
            "track_id": self.track_id,
            "label": self.label,
            "speed_px_s": round(self.speed_px_s, 2),
            "direction_deg": None if self.direction_deg is None else round(self.direction_deg, 2),
            "trajectory": self.trajectory,
        }


class BackgroundMotionTracker:
    def __init__(
        self,
        fps=30.0,
        min_area=900,
        max_missed_frames=10,
        max_match_distance=90,
        use_kalman=True,
    ):
        self.fps = fps if fps and fps > 0 else 30.0
        self.min_area = min_area
        self.max_missed_frames = max_missed_frames
        self.max_match_distance = max_match_distance
        self.use_kalman = use_kalman
        self.subtractor = cv2.createBackgroundSubtractorMOG2(
            history=500,
            varThreshold=25,
            detectShadows=True,
        )
        self.tracks = []
        self.finished_tracks = []
        self.next_track_id = 1
        self.frame_index = 0
        self.latest_mask = None

    def _detect_motion(self, frame):
        fg_mask = self.subtractor.apply(frame)
        _, thresh = cv2.threshold(fg_mask, 200, 255, cv2.THRESH_BINARY)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        cleaned = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)
        cleaned = cv2.dilate(cleaned, kernel, iterations=2)
        self.latest_mask = cleaned

        detections = []
        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_area:
                continue
            detections.append(cv2.boundingRect(contour))

        return detections

    def _match_tracks(self, detections, frame_shape):
        unmatched = detections[:]

        for track in self.tracks:
            if not unmatched:
                track.missed_frames += 1
                continue

            track_center = bbox_center(track.bbox)
            best_index = -1
            best_distance = self.max_match_distance

            for index, bbox in enumerate(unmatched):
                distance = point_distance(track_center, bbox_center(bbox))
                if distance < best_distance:
                    best_distance = distance
                    best_index = index

            if best_index >= 0:
                bbox = unmatched.pop(best_index)
                track.update_from_bbox(bbox, frame_shape, self.frame_index)
            else:
                track.missed_frames += 1

        for bbox in unmatched:
            track = MotionTrack(
                track_id=self.next_track_id,
                bbox=bbox,
                fps=self.fps,
                frame_index=self.frame_index,
                label="motion",
                use_kalman=self.use_kalman,
            )
            self.tracks.append(track)
            self.next_track_id += 1

    def update(self, frame):
        self.frame_index += 1
        detections = self._detect_motion(frame)
        self._match_tracks(detections, frame.shape)

        active_tracks = []
        for track in self.tracks:
            if track.missed_frames > self.max_missed_frames:
                self.finished_tracks.append(track)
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

        if self.latest_mask is not None:
            mask_small = cv2.cvtColor(self.latest_mask, cv2.COLOR_GRAY2BGR)
            mask_small = cv2.resize(mask_small, (200, 150))
            output[10:160, 10:210] = mask_small

        status = f"Motion tracks: {len(self.tracks)}"
        draw_status_text(output, status, color=(0, 200, 255))
        draw_help_text(output, "Background subtraction auto-detects moving objects, q to quit")
        return output

    def save_results(self, output_dir):
        all_tracks = self.finished_tracks + self.tracks
        if not all_tracks:
            print("No background-motion trajectories to save.")
            return

        output_path = ensure_output_dir(output_dir)
        save_tracks_to_json(all_tracks, output_path / "background_tracks.json")
        save_tracks_to_csv(all_tracks, output_path / "background_tracks.csv")
        print(f"Saved background-motion results to {output_path}")
