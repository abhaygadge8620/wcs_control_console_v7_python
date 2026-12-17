import cv2
import numpy as np
from cv2_enumerate_cameras import enumerate_cameras

class CameraSelector:
    def __init__(self, max_devices=10):
        self.max_devices = max_devices
        self.available_cams = []
        self.selected_index = 0
        self.window_name = "Select Camera"
        self.current_cap = None

    def scan_cameras(self):
        self.available_cams.clear()

        unique_names = set()

        try:
            for cam_info in enumerate_cameras():
                if cam_info.index is not None and cam_info.name not in unique_names:
                    self.available_cams.append(cam_info)
                    unique_names.add(cam_info.name)
        except Exception as e:
            print(f"[WARNING] Could not enumerate cameras using external library: {e}")
            for i in range(self.max_devices):
                cap = cv2.VideoCapture(i)
                if cap.isOpened():
                    self.available_cams.append({'index': i, 'name': f"Camera {i}"})
                    cap.release()

    def update_preview(self):
        if self.current_cap:
            self.current_cap.release()
            self.current_cap = None

        if self.available_cams:
            selected_info = self.available_cams[self.selected_index]

            self.current_cap = cv2.VideoCapture(selected_info.index, selected_info.backend)
            if not self.current_cap.isOpened():
                print(f"Warning: Could not open camera {selected_info.name}. Trying DSHOW fallback.")
                self.current_cap = cv2.VideoCapture(selected_info.index, cv2.CAP_DSHOW)
                if not self.current_cap.isOpened():
                    print(f"Warning: DSHOW fallback failed. Trying MSMF.")
                    self.current_cap = cv2.VideoCapture(selected_info.index, cv2.CAP_MSMF)

    def draw_osd(self):
        height = 500
        width = 900
        canvas = 255 * np.ones((height, width, 3), dtype=np.uint8)

        y_offset = 50
        for i, cam_info in enumerate(self.available_cams):
            text = cam_info.name
            if i == self.selected_index:
                color = (0, 255, 0)
                cv2.putText(canvas, "> " + text, (50, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
            else:
                color = (0, 0, 0)
                cv2.putText(canvas, text, (70, y_offset), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 1)
            y_offset += 40

        if self.current_cap and self.current_cap.isOpened():
            ret, frame = self.current_cap.read()
            if ret:
                frame_width = int(self.current_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                frame_height = int(self.current_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                aspect_ratio = frame_width / frame_height

                preview_height = 400
                preview_width = int(preview_height * aspect_ratio)

                preview_frame = cv2.resize(frame, (preview_width, preview_height))

                x_offset = width - preview_width - 20
                y_offset = (height - preview_height) // 2

                canvas[y_offset:y_offset + preview_height, x_offset:x_offset + preview_width] = preview_frame

        cv2.imshow(self.window_name, canvas)

    def select_camera(self):
        self.scan_cameras()
        if not self.available_cams:
            raise RuntimeError("No camera devices found.")

        cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
        self.update_preview()

        while True:
            self.draw_osd()
            key = cv2.waitKey(1) & 0xFF

            if key == 27:  # ESC key
                if self.current_cap:
                    self.current_cap.release()
                cv2.destroyWindow(self.window_name)
                return None

            elif key == ord('w') or key == ord('W'):
                self.selected_index = (self.selected_index - 1) % len(self.available_cams)
                self.update_preview()

            elif key == ord('s') or key == ord('S'):
                self.selected_index = (self.selected_index + 1) % len(self.available_cams)
                self.update_preview()

            elif key == 13 or key == 10:  # ENTER key
                cv2.destroyWindow(self.window_name)
                return self.current_cap, self.available_cams[self.selected_index]