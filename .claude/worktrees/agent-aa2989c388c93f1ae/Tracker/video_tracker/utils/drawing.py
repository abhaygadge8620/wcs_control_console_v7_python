import cv2


TRACK_COLOR_PALETTE = [
    (57, 220, 205),
    (62, 142, 255),
    (255, 170, 66),
    (156, 99, 255),
    (76, 217, 100),
    (255, 99, 132),
    (0, 204, 255),
    (180, 120, 31),
    (214, 112, 218),
    (45, 192, 251),
]


def get_track_color(track_id):
    if track_id is None:
        return TRACK_COLOR_PALETTE[0]
    return TRACK_COLOR_PALETTE[(int(track_id) - 1) % len(TRACK_COLOR_PALETTE)]


def filter_recent_trajectory(trajectory, current_frame_index, max_age_frames):
    if len(trajectory) < 2:
        return trajectory

    cutoff_frame = max(0, current_frame_index - max_age_frames)
    recent_points = [point for point in trajectory if point["frame_index"] >= cutoff_frame]
    if len(recent_points) >= 2:
        return recent_points

    if recent_points:
        start_index = max(0, len(trajectory) - 2)
        return trajectory[start_index:]

    return trajectory[-2:]


def draw_tracking_box(frame, bbox, color=(0, 255, 0), label="Object"):
    x, y, w, h = [int(v) for v in bbox]
    cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
    cv2.putText(
        frame,
        label,
        (x, max(25, y - 10)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_trajectory(frame, trajectory, color=(255, 255, 0)):
    if len(trajectory) < 2:
        return

    for index in range(1, len(trajectory)):
        point_a = trajectory[index - 1]
        point_b = trajectory[index]
        pt1 = (int(point_a["center_x"]), int(point_a["center_y"]))
        pt2 = (int(point_b["center_x"]), int(point_b["center_y"]))
        cv2.line(frame, pt1, pt2, color, 2, cv2.LINE_AA)


def draw_status_text(frame, text, color=(255, 255, 255)):
    cv2.putText(
        frame,
        f"Status: {text}",
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_help_text(frame, text):
    cv2.putText(
        frame,
        text,
        (10, frame.shape[0] - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )


def draw_context_menu(frame, menu_state):
    if not menu_state or not menu_state.get("visible"):
        return

    items = menu_state.get("items", [])
    if not items:
        return

    padding = 10
    line_height = 26
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.55
    thickness = 1

    max_width = 220
    for item in items:
        if item.get("separator"):
            continue
        text = item["label"]
        text_width, _ = cv2.getTextSize(text, font, font_scale, thickness)[0]
        max_width = max(max_width, text_width + (padding * 2))

    menu_height = len(items) * line_height + (padding * 2)
    frame_height, frame_width = frame.shape[:2]
    x = int(menu_state.get("x", 0))
    y = int(menu_state.get("y", 0))

    x = max(0, min(x, frame_width - max_width - 1))
    y = max(0, min(y, frame_height - menu_height - 1))

    menu_state["x"] = x
    menu_state["y"] = y
    menu_state["width"] = max_width
    menu_state["height"] = menu_height

    overlay = frame.copy()
    cv2.rectangle(
        overlay,
        (x, y),
        (x + max_width, y + menu_height),
        (32, 32, 32),
        -1,
    )
    cv2.addWeighted(overlay, 0.88, frame, 0.12, 0, frame)
    cv2.rectangle(frame, (x, y), (x + max_width, y + menu_height), (210, 210, 210), 1)

    for index, item in enumerate(items):
        top = y + padding + index * line_height
        bottom = top + line_height
        item["bounds"] = (x, top, max_width, line_height)

        if item.get("separator"):
            cv2.line(
                frame,
                (x + 8, top + (line_height // 2)),
                (x + max_width - 8, top + (line_height // 2)),
                (110, 110, 110),
                1,
                cv2.LINE_AA,
            )
            continue

        if item.get("enabled", True):
            color = (255, 255, 255)
        else:
            color = (140, 140, 140)

        if item.get("kind") == "header":
            color = (110, 220, 255)

        cv2.putText(
            frame,
            item["label"],
            (x + padding, bottom - 8),
            font,
            font_scale,
            color,
            thickness,
            cv2.LINE_AA,
        )
