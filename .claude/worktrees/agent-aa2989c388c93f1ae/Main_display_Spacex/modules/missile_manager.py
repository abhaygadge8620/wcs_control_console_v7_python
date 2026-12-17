import cv2
import numpy as np
import time
from typing import Optional

from modules.config_loader import MissileSettings

class MissileManager:
    def __init__(self, settings: Optional[MissileSettings] = None):
        self._settings = settings or MissileSettings()

        # 0: Available, 1: Selected, 2: Activated, 3: Target Acquired, 4: Fired, 5: Misfire
        self.missile_states = [0, 0, 0, 0]

        # Color Mapping (BGR)
        self.state_colors = {
            0: (255, 255, 255),  # Available - White
            1: (255, 0, 0),      # Selected - Blue
            2: (0, 165, 255),    # Activated - Orange
            3: (0, 255, 0),      # Target Acquired - Green
            4: (0, 0, 0),        # Fired - Black
            5: (0, 0, 255),      # Misfire - Red
        }

        # State Labels
        self.state_labels = {
            0: "AVAIL",
            1: "SEL",
            2: "ACT",
            3: "LOCK",
            4: "FIRED",
            5: "MISFIRE",
        }

        # Missile launch countdown
        self.led_total = max(0, int(self._settings.led_total))
        self.led_active = self.led_total
        self.led_last_update = time.time()
        self.led_running = False
        self.led_step_interval = max(1e-3, float(self._settings.led_update_interval))
        self.led_enabled = bool(self._settings.led_enabled)
        self.led_off = not self.led_enabled  # when True, no LED is shown

        # Apply configured initial states
        for idx, state in enumerate(self._settings.initial_states[:len(self.missile_states)]):
            if 0 <= state <= 5:
                self.missile_states[idx] = state
            else:
                print(f"[WARNING] Ignoring invalid missile state {state} for index {idx}")

    def start_led_countdown(self):
        if not self.led_enabled:
            return
        self.led_active = self.led_total
        self.led_last_update = time.time()
        self.led_running = True
        self.led_off = False

    def stop_led_countdown(self):
        self.led_running = False

    def hide_led_bar(self):
        self.led_off = True


    def set_missile_state(self, missile_index, state_code):
        if 0 <= missile_index < len(self.missile_states) and 0 <= state_code <= 5:
            self.missile_states[missile_index] = state_code
        else:
            print(f"[WARNING] Invalid missile index {missile_index} or state code {state_code}")


    def draw_led_bar(self, frame, x: Optional[int] = None, y: Optional[int] = None):
        # === LED Bargraph Countdown ===
        if self.led_off or not self.led_enabled or self.led_total <= 0:
            return

        # Get frame height
        h = frame.shape[0]

        # Update countdown
        elapsed = time.time() - self.led_last_update
        if self.led_running and elapsed >= self.led_step_interval:
            self.led_active = max(0, self.led_active - 1)
            self.led_last_update = time.time()

        # LED bar layout
        bar_x = 22 if x is None else int(x)
        bar_y = (h - 50) if y is None else int(y)
        led_width = 7
        led_height = 20
        led_spacing = 3

        for i in range(self.led_total):
            x = bar_x + i * (led_width + led_spacing)
            if i < 10:
                color = (0, 0, 255)       # red
            elif i < 20:
                color = (0, 165, 255)     # orange
            else:
                color = (0, 255, 0)       # green

            if i >= self.led_active:
                color = (40, 40, 40)  # dimmed/off

            # Draw filled rectangle and border
            cv2.rectangle(frame, (x, bar_y), (x + led_width, bar_y + led_height), color, -1)
            cv2.rectangle(frame, (x, bar_y), (x + led_width, bar_y + led_height), (50, 50, 50), 1)

    def draw_missiles(self, frame):
        h, w, _ = frame.shape

        # Layout
        margin_bottom = 100
        center_y = h - margin_bottom
        spacing = 80
        start_x = 50
        radius_outer = 20
        radius_inner = 14
        fin_size = 10

        # Flashing control
        blink = int(time.time() * 2) % 2 == 0  # Blink at 2Hz

        for idx, state in enumerate(self.missile_states):
            center_x = start_x + idx * spacing

            # Outer circle
            olive_green = (34, 139, 34)
            cv2.circle(frame, (center_x, center_y), radius_outer, olive_green, thickness=2)

            # Determine inner circle color
            color = self.state_colors[state]

            # Flash if Activated (2) or Misfire (5)
            if state in [2, 5] and not blink:
                color = (0, 0, 0)  # black while blinking off

            # Inner circle
            cv2.circle(frame, (center_x, center_y), radius_inner, color, thickness=-1)

            # Side fins
            pts_left = np.array([
                [center_x - radius_outer, center_y],
                [center_x - radius_outer - fin_size, center_y - fin_size],
                [center_x - radius_outer - fin_size, center_y + fin_size]
            ], np.int32)
            pts_left = pts_left.reshape((-1, 1, 2))
            cv2.fillPoly(frame, [pts_left], olive_green)

            pts_right = np.array([
                [center_x + radius_outer, center_y],
                [center_x + radius_outer + fin_size, center_y - fin_size],
                [center_x + radius_outer + fin_size, center_y + fin_size]
            ], np.int32)
            pts_right = pts_right.reshape((-1, 1, 2))
            cv2.fillPoly(frame, [pts_right], olive_green)

            # Status label below
            label = self.state_labels[state]
            font_scale = 0.5
            font_thickness = 1
            text_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, font_thickness)
            text_x = center_x - text_size[0] // 2
            text_y = center_y + radius_outer + 20

            cv2.putText(frame, label, (text_x, text_y),
                        cv2.FONT_HERSHEY_SIMPLEX, font_scale, color, font_thickness, cv2.LINE_AA)

            # Missile ID above
            missile_id = f"M{idx+1}"
            id_font_scale = 0.5
            id_font_thickness = 1
            id_size, _ = cv2.getTextSize(missile_id, cv2.FONT_HERSHEY_SIMPLEX, id_font_scale, id_font_thickness)
            id_x = center_x - id_size[0] // 2
            id_y = center_y - radius_outer - 10

            cv2.putText(frame, missile_id, (id_x, id_y),
                        cv2.FONT_HERSHEY_SIMPLEX, id_font_scale, (255, 255, 255), id_font_thickness, cv2.LINE_AA)
