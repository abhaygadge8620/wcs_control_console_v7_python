def bbox_center(bbox):
    x, y, w, h = bbox
    return x + (w / 2.0), y + (h / 2.0)


def center_to_bbox(center_x, center_y, width, height):
    x = int(center_x - (width / 2.0))
    y = int(center_y - (height / 2.0))
    return x, y, int(width), int(height)


def clamp_bbox_to_frame(bbox, frame_width, frame_height):
    x, y, w, h = bbox
    x = max(0, min(int(x), frame_width - 1))
    y = max(0, min(int(y), frame_height - 1))
    w = max(1, min(int(w), frame_width - x))
    h = max(1, min(int(h), frame_height - y))
    return x, y, w, h


def point_in_bbox(point_x, point_y, bbox):
    x, y, w, h = bbox
    return x <= point_x <= x + w and y <= point_y <= y + h


def point_distance(point_a, point_b):
    dx = point_a[0] - point_b[0]
    dy = point_a[1] - point_b[1]
    return (dx * dx + dy * dy) ** 0.5


def direction_degrees(point_a, point_b):
    dx = point_b[0] - point_a[0]
    dy = point_b[1] - point_a[1]
    if dx == 0 and dy == 0:
        return None

    import math

    angle = math.degrees(math.atan2(-dy, dx))
    return (angle + 360.0) % 360.0
