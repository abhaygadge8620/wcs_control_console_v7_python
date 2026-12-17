import argparse
from pathlib import Path

import cv2

from trackers.background_motion import BackgroundMotionTracker
from trackers.multi_object import DetectorBasedTracker
from trackers.single_object import TrackerManager
from utils.drawing import draw_context_menu
from video_source import choose_video_source, discover_detector_models, open_video_source


SUPPORTED_MODES = {
    "csrt": "Single object tracking using CSRT",
    "background": "Background subtraction",
    "red": "Red/light blob tracking (coming in Step 4)",
    "multi": "Detector-based tracking for cars/birds",
}
OUTPUT_DIR = Path(__file__).resolve().parent / "output"


def build_tracking_context_menu(
    mode,
    click_x,
    click_y,
    has_track_under_cursor=False,
    detector_models=None,
    selected_detector_model_path=None,
):
    mode_labels = {
        "csrt": "CSRT single-object",
        "background": "Background motion",
        "multi": "Detector multi-object",
    }
    items = [
        {
            "label": "Tracking Methods",
            "kind": "header",
            "enabled": False,
        },
        {
            "label": f"{'[Active] ' if mode == 'csrt' else ''}CSRT single-object",
            "action": "mode_csrt",
            "enabled": mode != "csrt",
        },
        {
            "label": f"{'[Active] ' if mode == 'background' else ''}Background motion",
            "action": "mode_background",
            "enabled": mode != "background",
        },
        {
            "label": f"{'[Active] ' if mode == 'multi' else ''}Detector multi-object",
            "action": "mode_multi",
            "enabled": mode != "multi",
        },
        {"separator": True},
        {
            "label": "Options",
            "kind": "header",
            "enabled": False,
        },
        {
            "label": "Close menu",
            "action": "close_menu",
            "enabled": True,
        },
    ]

    if mode == "csrt":
        items.insert(
            4,
            {
                "label": "Track here with current mode",
                "action": "track_here",
                "enabled": True,
            },
        )
        items.insert(
            7,
            {
                "label": "Cancel tracker under cursor",
                "action": "cancel_track",
                "enabled": has_track_under_cursor,
            },
        )

    if mode == "multi" and detector_models:
        items.insert(
            5,
            {
                "label": "Detector Models",
                "kind": "header",
                "enabled": False,
            },
        )
        insert_index = 6
        for index, model in enumerate(detector_models):
            is_active = model["model_path"] == selected_detector_model_path
            items.insert(
                insert_index + index,
                {
                    "label": f"{'[Active] ' if is_active else ''}{model['name']}",
                    "action": f"detector_model_{index}",
                    "enabled": not is_active,
                },
            )

    return {
        "visible": True,
        "x": click_x,
        "y": click_y,
        "click_x": click_x,
        "click_y": click_y,
        "mode": mode,
        "title": mode_labels.get(mode, mode),
        "items": items,
    }


def context_menu_action_at(menu_state, click_x, click_y):
    if not menu_state or not menu_state.get("visible"):
        return None

    for item in menu_state.get("items", []):
        bounds = item.get("bounds")
        if not bounds or not item.get("enabled", True):
            continue
        left, top, width, height = bounds
        if left <= click_x <= left + width and top <= click_y <= top + height:
            return item.get("action")
    return None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Simple OpenCV video tracking prototype"
    )
    parser.add_argument(
        "--source",
        default=None,
        help="Video source. Use webcam index like 0, a video file path, or leave empty for a picker dialog.",
    )
    parser.add_argument(
        "--mode",
        default="csrt",
        choices=SUPPORTED_MODES.keys(),
        help="Tracking mode to run.",
    )
    parser.add_argument(
        "--model",
        default=None,
        help="Detector model path for multi mode.",
    )
    parser.add_argument(
        "--config",
        default=None,
        help="Optional detector config path for multi mode.",
    )
    parser.add_argument(
        "--classes",
        default=None,
        help="Optional class names file for multi mode.",
    )
    return parser.parse_args()


def normalize_source(source_text: str):
    if source_text is None:
        return choose_video_source()

    if source_text.startswith("screen:"):
        return source_text

    if source_text.isdigit():
        return int(source_text)

    return str(Path(source_text))


def print_mode_help() -> None:
    print("Available tracking modes:")
    for key, label in SUPPORTED_MODES.items():
        print(f"  {key:10} {label}")


def capture_fps(cap) -> float:
    fps = cap.get(cv2.CAP_PROP_FPS)
    if fps is None or fps <= 0 or fps != fps:
        return 30.0
    return fps


def resolve_menu_mode_action(action):
    if action == "mode_csrt":
        return "csrt"
    if action == "mode_background":
        return "background"
    if action == "mode_multi":
        return "multi"
    return None


def resolve_detector_model_action(action, detector_models):
    if not action or not action.startswith("detector_model_"):
        return None

    try:
        index = int(action.rsplit("_", 1)[1])
    except ValueError:
        return None

    if index < 0 or index >= len(detector_models):
        return None

    return detector_models[index]


def choose_fallback_detector_model(detector_state, failed_model_path):
    detector_state["failed_model_paths"].add(failed_model_path)
    for model in detector_state["models"]:
        model_path = model["model_path"]
        if model_path in detector_state["failed_model_paths"]:
            continue
        return model
    return None


def run_csrt(source):
    cap = open_video_source(source)
    tracker_manager = TrackerManager(fps=capture_fps(cap), max_failed_frames=10)

    window_name = "Video Tracker - CSRT"
    ui_state = {"frame": None, "menu": None}

    def on_mouse(event, x, y, flags, param):
        del flags, param

        frame = ui_state["frame"]
        if frame is None:
            return

        if event == cv2.EVENT_LBUTTONDOWN and ui_state["menu"]:
            action = context_menu_action_at(ui_state["menu"], x, y)
            if action == "track_here":
                tracker_manager.add_track_at_point(frame, ui_state["menu"]["click_x"], ui_state["menu"]["click_y"])
            elif action == "cancel_track":
                tracker_manager.remove_track_at_point(
                    ui_state["menu"]["click_x"],
                    ui_state["menu"]["click_y"],
                )
            elif resolve_menu_mode_action(action) is not None:
                ui_state["next_mode"] = resolve_menu_mode_action(action)

            if action is not None:
                ui_state["menu"] = None
                return

            menu = ui_state["menu"]
            if menu["x"] <= x <= menu["x"] + menu["width"] and menu["y"] <= y <= menu["y"] + menu["height"]:
                return

            ui_state["menu"] = None
            return

        if event == cv2.EVENT_LBUTTONDBLCLK:
            tracker_manager.add_track_at_point(frame, x, y)
        elif event == cv2.EVENT_RBUTTONDOWN:
            ui_state["menu"] = build_tracking_context_menu(
                "csrt",
                x,
                y,
                has_track_under_cursor=tracker_manager.find_track_at_point(x, y) is not None,
            )

    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, on_mouse)

    print("Controls:")
    print("  double-click = add a new tracked object")
    print("  right-click = open tracking methods and options menu")
    print("  q = quit")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("No more frames available or video source could not be read.")
            break

        ui_state["frame"] = frame.copy()
        tracker_manager.update(frame)
        display_frame = tracker_manager.draw(frame)
        draw_context_menu(display_frame, ui_state["menu"])
        cv2.imshow(window_name, display_frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        next_mode = ui_state.get("next_mode")
        if next_mode:
            cap.release()
            cv2.destroyAllWindows()
            tracker_manager.save_results(OUTPUT_DIR)
            return next_mode

    cap.release()
    cv2.destroyAllWindows()
    tracker_manager.save_results(OUTPUT_DIR)
    return None


def run_background(source):
    cap = open_video_source(source)
    tracker = BackgroundMotionTracker(fps=capture_fps(cap))
    window_name = "Video Tracker - Background Motion"
    ui_state = {"menu": None}

    def on_mouse(event, x, y, flags, param):
        del flags, param

        if event == cv2.EVENT_RBUTTONDOWN:
            ui_state["menu"] = build_tracking_context_menu("background", x, y)
            return

        if event == cv2.EVENT_LBUTTONDOWN and ui_state["menu"]:
            action = context_menu_action_at(ui_state["menu"], x, y)
            next_mode = resolve_menu_mode_action(action)
            if next_mode is not None:
                ui_state["next_mode"] = next_mode
            if action is not None:
                ui_state["menu"] = None
                return

            menu = ui_state["menu"]
            if menu["x"] <= x <= menu["x"] + menu["width"] and menu["y"] <= y <= menu["y"] + menu["height"]:
                return
            ui_state["menu"] = None

    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, on_mouse)

    print("Controls:")
    print("  right-click = switch tracking method")
    print("  q = quit")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("No more frames available or video source could not be read.")
            break

        tracker.update(frame)
        display_frame = tracker.draw(frame)
        draw_context_menu(display_frame, ui_state["menu"])
        cv2.imshow(window_name, display_frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        next_mode = ui_state.get("next_mode")
        if next_mode:
            cap.release()
            cv2.destroyAllWindows()
            tracker.save_results(OUTPUT_DIR)
            return next_mode

    cap.release()
    cv2.destroyAllWindows()
    tracker.save_results(OUTPUT_DIR)
    return None


def run_detector(source, detector_state):
    cap = open_video_source(source)
    detector_models = detector_state["models"]
    selected_model = detector_state.get("selected")
    if selected_model is None:
        if not detector_models:
            cap.release()
            cv2.destroyAllWindows()
            raise RuntimeError("No compatible detector .onnx models found in video_tracker/models.")
        selected_model = detector_models[0]
        detector_state["selected"] = selected_model

    tracker = DetectorBasedTracker(
        model_path=selected_model["model_path"],
        config_path=selected_model["config_path"],
        class_names_path=selected_model["class_names_path"],
        fps=capture_fps(cap),
    )
    window_name = "Video Tracker - Detector Mode"
    ui_state = {"menu": None}

    def on_mouse(event, x, y, flags, param):
        del flags, param

        if event == cv2.EVENT_RBUTTONDOWN:
            ui_state["menu"] = build_tracking_context_menu(
                "multi",
                x,
                y,
                detector_models=detector_models,
                selected_detector_model_path=detector_state["selected"]["model_path"],
            )
            return

        if event == cv2.EVENT_LBUTTONDOWN and ui_state["menu"]:
            action = context_menu_action_at(ui_state["menu"], x, y)
            next_mode = resolve_menu_mode_action(action)
            selected_menu_model = resolve_detector_model_action(action, detector_models)
            if next_mode is not None:
                ui_state["next_mode"] = next_mode
            elif selected_menu_model is not None:
                detector_state["selected"] = selected_menu_model
                ui_state["reload_detector"] = True
            if action is not None:
                ui_state["menu"] = None
                return

            menu = ui_state["menu"]
            if menu["x"] <= x <= menu["x"] + menu["width"] and menu["y"] <= y <= menu["y"] + menu["height"]:
                return
            ui_state["menu"] = None

    cv2.namedWindow(window_name)
    cv2.setMouseCallback(window_name, on_mouse)

    print("Controls:")
    print("  right-click = switch tracking method or detector model")
    print("  q = quit")
    print(f"Detector model: {Path(detector_state['selected']['model_path']).name}")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("No more frames available or video source could not be read.")
            break

        try:
            tracker.update(frame)
        except RuntimeError as exc:
            failed_model_path = detector_state["selected"]["model_path"]
            print(exc)
            fallback_model = choose_fallback_detector_model(detector_state, failed_model_path)
            cap.release()
            cv2.destroyAllWindows()
            tracker.save_results(OUTPUT_DIR)

            if fallback_model is None:
                print("No more compatible detector models are available in video_tracker/models.")
                return None

            detector_state["selected"] = fallback_model
            print(f"Falling back to detector model: {Path(fallback_model['model_path']).name}")
            return "reload_multi"

        display_frame = tracker.draw(frame)
        draw_context_menu(display_frame, ui_state["menu"])
        cv2.imshow(window_name, display_frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        next_mode = ui_state.get("next_mode")
        if next_mode:
            cap.release()
            cv2.destroyAllWindows()
            tracker.save_results(OUTPUT_DIR)
            return next_mode
        if ui_state.get("reload_detector"):
            cap.release()
            cv2.destroyAllWindows()
            tracker.save_results(OUTPUT_DIR)
            print(f"Switched detector model to {Path(detector_state['selected']['model_path']).name}")
            return "reload_multi"

    cap.release()
    cv2.destroyAllWindows()
    tracker.save_results(OUTPUT_DIR)
    return None


def main() -> None:
    args = parse_args()
    source = normalize_source(args.source)
    current_mode = args.mode
    detector_models = discover_detector_models()
    detector_state = {
        "models": detector_models,
        "failed_model_paths": set(),
        "selected": None,
    }

    if args.model:
        explicit_model = Path(args.model).resolve()
        detector_state["selected"] = {
            "name": explicit_model.name,
            "model_path": str(explicit_model),
            "config_path": args.config,
            "class_names_path": args.classes,
        }
    elif detector_models:
        detector_state["selected"] = detector_models[0]

    print_mode_help()
    print(f"\nSelected mode: {current_mode}")

    while True:
        if current_mode == "csrt":
            next_mode = run_csrt(source)
        elif current_mode == "background":
            next_mode = run_background(source)
        elif current_mode == "multi":
            next_mode = run_detector(source, detector_state)
        else:
            print(f"Mode '{current_mode}' is not implemented yet.")
            return

        if next_mode == "reload_multi":
            current_mode = "multi"
            continue

        if not next_mode or next_mode == current_mode:
            return

        current_mode = next_mode
        print(f"\nSwitched mode: {current_mode}")


if __name__ == "__main__":
    main()
