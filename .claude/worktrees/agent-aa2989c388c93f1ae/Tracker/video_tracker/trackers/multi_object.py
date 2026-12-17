from pathlib import Path

import cv2

from trackers.background_motion import MotionTrack
from utils.drawing import draw_help_text, draw_status_text, draw_tracking_box, draw_trajectory, filter_recent_trajectory
from utils.geometry import bbox_center, point_distance
from utils.persistence import ensure_output_dir, save_tracks_to_csv, save_tracks_to_json


DEFAULT_TARGET_LABELS = {"car", "truck", "bus", "bird"}
DEFAULT_TARGET_CLASS_IDS = {2, 5, 7, 14}
DEFAULT_ULTRALYTICS_IMAGE_SIZE = 960
DEFAULT_OPENCV_DNN_IMAGE_SIZE = 832
DEFAULT_NMS_THRESHOLD = 0.5


class DetectorBasedTracker:
    def __init__(
        self,
        model_path,
        config_path=None,
        class_names_path=None,
        fps=30.0,
        confidence_threshold=0.25,
        max_missed_frames=10,
        max_match_distance=140,
        use_kalman=True,
    ):
        self.model_path = Path(model_path)
        self.config_path = Path(config_path) if config_path else None
        self.class_names = self._load_class_names(class_names_path)
        self.fps = fps if fps and fps > 0 else 30.0
        self.confidence_threshold = confidence_threshold
        self.max_missed_frames = max_missed_frames
        self.max_match_distance = max_match_distance
        self.use_kalman = use_kalman
        self.target_labels = sorted(DEFAULT_TARGET_LABELS)
        self.backend = self._resolve_backend()
        self.input_size = (
            DEFAULT_ULTRALYTICS_IMAGE_SIZE
            if self.backend == "ultralytics"
            else DEFAULT_OPENCV_DNN_IMAGE_SIZE
        )
        self.detector = self._create_detector()
        self.tracks = []
        self.finished_tracks = []
        self.next_track_id = 1
        self.frame_index = 0
        self._warned_missing_class_names = False

    def _resolve_backend(self):
        suffix = self.model_path.suffix.lower()
        if suffix == ".pt":
            return "ultralytics"
        return "opencv_dnn"

    def _load_class_names(self, class_names_path):
        if not class_names_path:
            return []
        return [line.strip() for line in Path(class_names_path).read_text(encoding="utf-8").splitlines() if line.strip()]

    def _create_detector(self):
        if not self.model_path.exists():
            raise FileNotFoundError(f"Detector model not found: {self.model_path}")

        if self.backend == "ultralytics":
            try:
                from ultralytics import YOLO
            except ImportError as exc:
                raise RuntimeError(
                    "Ultralytics is required to run .pt detector models such as YOLOE. "
                    "Install it with: pip install ultralytics"
                ) from exc

            model = YOLO(str(self.model_path))
            if "yoloe" in self.model_path.stem.lower():
                model.set_classes(self.target_labels)
            return model

        if self.config_path:
            print("Config path is ignored for YOLOv8 ONNX models loaded via readNetFromONNX.")
        return cv2.dnn.readNetFromONNX(str(self.model_path))

    def _class_name(self, class_id):
        index = int(class_id) - 1
        if 0 <= index < len(self.class_names):
            return self.class_names[index].lower()
        return str(class_id)

    def _is_target_class(self, zero_based_class_id):
        if self.backend == "ultralytics" and hasattr(self.detector, "names"):
            names = getattr(self.detector, "names", {})
            if isinstance(names, dict):
                label = str(names.get(int(zero_based_class_id), zero_based_class_id)).lower()
            else:
                label = str(names[int(zero_based_class_id)]).lower()
            return label in DEFAULT_TARGET_LABELS, label

        if self.class_names:
            label = self._class_name(zero_based_class_id + 1)
            return label in DEFAULT_TARGET_LABELS, label

        if not self._warned_missing_class_names:
            print(
                "No class names file provided. Falling back to default COCO IDs for "
                "car, bus, truck, and bird."
            )
            self._warned_missing_class_names = True

        if zero_based_class_id in DEFAULT_TARGET_CLASS_IDS:
            coco_labels = {
                2: "car",
                5: "bus",
                7: "truck",
                14: "bird",
            }
            return True, coco_labels[zero_based_class_id]

        return False, str(zero_based_class_id + 1)

    def _normalize_predictions(self, outputs):
        predictions = outputs
        if hasattr(predictions, "shape") and len(predictions.shape) == 3 and predictions.shape[0] == 1:
            predictions = predictions[0]

        if len(predictions.shape) != 2:
            raise ValueError(f"Unexpected YOLO output shape: {outputs.shape}")

        if predictions.shape[0] < predictions.shape[1] and predictions.shape[0] in {84, 85}:
            predictions = predictions.T

        if predictions.shape[1] < 5:
            raise ValueError(f"Unexpected YOLO prediction layout: {predictions.shape}")

        return predictions

    def _detect_with_ultralytics(self, frame):
        try:
            results = self.detector.predict(
                source=frame,
                conf=self.confidence_threshold,
                verbose=False,
                imgsz=self.input_size,
                iou=DEFAULT_NMS_THRESHOLD,
            )
        except Exception as exc:
            raise RuntimeError(
                f"Ultralytics could not run detector model '{self.model_path.name}'."
            ) from exc

        if not results:
            return []

        result = results[0]
        boxes = getattr(result, "boxes", None)
        if boxes is None:
            return []

        xyxy = boxes.xyxy
        conf = boxes.conf
        cls = boxes.cls
        if xyxy is None or conf is None or cls is None:
            return []

        xyxy = xyxy.cpu().numpy()
        conf = conf.cpu().numpy()
        cls = cls.cpu().numpy()

        detections = []
        frame_h, frame_w = frame.shape[:2]
        for bbox_xyxy, confidence, class_id in zip(xyxy, conf, cls):
            class_id = int(class_id)
            is_target, label = self._is_target_class(class_id)
            if not is_target:
                continue

            x1, y1, x2, y2 = bbox_xyxy
            x1 = max(0, min(int(round(x1)), frame_w - 1))
            y1 = max(0, min(int(round(y1)), frame_h - 1))
            x2 = max(x1 + 1, min(int(round(x2)), frame_w))
            y2 = max(y1 + 1, min(int(round(y2)), frame_h))

            detections.append(
                {
                    "bbox": (x1, y1, x2 - x1, y2 - y1),
                    "label": label,
                    "confidence": float(confidence),
                }
            )

        return detections

    def _detect(self, frame):
        if self.backend == "ultralytics":
            return self._detect_with_ultralytics(frame)

        frame_h, frame_w = frame.shape[:2]
        blob = cv2.dnn.blobFromImage(
            frame,
            scalefactor=1.0 / 255.0,
            size=(self.input_size, self.input_size),
            swapRB=True,
            crop=False,
        )
        self.detector.setInput(blob)
        try:
            outputs = self.detector.forward()
        except cv2.error as exc:
            raise RuntimeError(
                f"OpenCV DNN could not run detector model '{self.model_path.name}'. "
                "This model is likely incompatible with the current OpenCV ONNX runtime."
            ) from exc
        predictions = self._normalize_predictions(outputs)

        boxes = []
        confidences = []
        labels = []

        scale_x = frame_w / float(self.input_size)
        scale_y = frame_h / float(self.input_size)

        for row in predictions:
            x_center, y_center, width, height = row[:4]
            class_scores = row[4:]
            class_id = int(class_scores.argmax())
            confidence = float(class_scores[class_id])

            if confidence < self.confidence_threshold:
                continue

            is_target, label = self._is_target_class(class_id)
            if not is_target:
                continue

            x1 = (x_center - (width / 2.0)) * scale_x
            y1 = (y_center - (height / 2.0)) * scale_y
            box_w = width * scale_x
            box_h = height * scale_y

            x1 = max(0, min(int(round(x1)), frame_w - 1))
            y1 = max(0, min(int(round(y1)), frame_h - 1))
            box_w = max(1, min(int(round(box_w)), frame_w - x1))
            box_h = max(1, min(int(round(box_h)), frame_h - y1))

            boxes.append([x1, y1, box_w, box_h])
            confidences.append(confidence)
            labels.append(label)

        if not boxes:
            return []

        indices = cv2.dnn.NMSBoxes(
            boxes,
            confidences,
            self.confidence_threshold,
            DEFAULT_NMS_THRESHOLD,
        )

        if indices is None or len(indices) == 0:
            return []

        detections = []
        for index in indices.flatten():
            detections.append(
                {
                    "bbox": tuple(int(v) for v in boxes[index]),
                    "label": labels[index],
                    "confidence": float(confidences[index]),
                }
            )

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

            for index, detection in enumerate(unmatched):
                if detection["label"] != track.label:
                    continue
                distance = point_distance(track_center, bbox_center(detection["bbox"]))
                if distance < best_distance:
                    best_distance = distance
                    best_index = index

            if best_index >= 0:
                detection = unmatched.pop(best_index)
                track.update_from_bbox(detection["bbox"], frame_shape, self.frame_index)
                track.label = detection["label"]
            else:
                track.missed_frames += 1

        for detection in unmatched:
            track = MotionTrack(
                track_id=self.next_track_id,
                bbox=detection["bbox"],
                fps=self.fps,
                frame_index=self.frame_index,
                label=detection["label"],
                use_kalman=self.use_kalman,
            )
            self.tracks.append(track)
            self.next_track_id += 1

    def update(self, frame):
        self.frame_index += 1
        detections = self._detect(frame)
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
                f"ID {track.track_id} {track.label} | "
                f"{track.speed_px_s:.1f}px/s | "
                f"{'n/a' if track.direction_deg is None else f'{track.direction_deg:.0f}deg'}"
            )
            draw_tracking_box(output, track.bbox, color=track.color, label=label)
            draw_trajectory(
                output,
                filter_recent_trajectory(track.trajectory, self.frame_index, trail_frames),
                color=track.color,
            )

        draw_status_text(output, f"Detector tracks: {len(self.tracks)}", color=(255, 160, 0))
        draw_help_text(
            output,
            f"Detector mode ({self.model_path.name}) tracks labels: car, truck, bus, bird. q to quit",
        )
        return output

    def save_results(self, output_dir):
        all_tracks = self.finished_tracks + self.tracks
        if not all_tracks:
            print("No detector-based trajectories to save.")
            return

        output_path = ensure_output_dir(output_dir)
        save_tracks_to_json(all_tracks, output_path / "detector_tracks.json")
        save_tracks_to_csv(all_tracks, output_path / "detector_tracks.csv")
        print(f"Saved detector-based results to {output_path}")
