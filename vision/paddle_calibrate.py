"""Live tuner for the three-face paddle angle.

    .venv\\Scripts\\python vision\\paddle_calibrate.py
    .venv\\Scripts\\python vision\\paddle_calibrate.py --once
    .venv\\Scripts\\python vision\\paddle_calibrate.py --image vision\\captures\\baseline.png

0 degrees is the red face parallel to the camera. Positive rotation
goes to black (120), then blue (240), then red again. The outline of
each face, not how full a small box is, sets the angle.

Keys
    1 2 3 4 5 6   lock the current view as 0, 60, 120, 180, 240, 300 degrees
    f             flip which centroid direction is positive rotation
    a             switch the centroid axis (y follows the horizontal axle)
    n             set the face-on centroid of the strongest color from this view
    m             set the strongest color's full-face scale from this view
    c             clear locked poses
    w             save the calibration
    arrows        move the bottom-half box
    [ ]           narrower / wider box
    ; '           shorter / taller box
    q             quit
"""

import argparse
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from frame_source import build_source
from paddle_angle import (
    draw_overlay,
    estimate_view,
    load_calibration,
    measure,
    record_sample,
    replay_errors,
    roi_bounds,
    save_calibration,
)
from paddle_sweep import SweepModel

WINDOW = "Paddle angle"
LOCK_ANGLES = {
    ord("1"): 0.0,
    ord("2"): 60.0,
    ord("3"): 120.0,
    ord("4"): 180.0,
    ord("5"): 240.0,
    ord("6"): 300.0,
}
ARROW_LEFT = 2424832
ARROW_UP = 2490368
ARROW_RIGHT = 2555904
ARROW_DOWN = 2621440


def _trackbar(name, value, maximum):
    cv2.createTrackbar(name, WINDOW, int(value), maximum, lambda _pos: None)


def _read_trackbars(cal):
    cal.red_h_low_max = cv2.getTrackbarPos("R H max", WINDOW)
    cal.red_h_high_min = cv2.getTrackbarPos("R H wrap", WINDOW)
    cal.red_s_min = cv2.getTrackbarPos("R S min", WINDOW)
    cal.red_v_min = cv2.getTrackbarPos("R V min", WINDOW)
    cal.blue_h_low = cv2.getTrackbarPos("B H low", WINDOW)
    cal.blue_h_high = cv2.getTrackbarPos("B H high", WINDOW)
    cal.blue_s_min = cv2.getTrackbarPos("B S min", WINDOW)
    cal.blue_v_min = cv2.getTrackbarPos("B V min", WINDOW)
    cal.black_s_max = cv2.getTrackbarPos("K S max", WINDOW)
    cal.black_v_max = cv2.getTrackbarPos("K V max", WINDOW)


def _nudge_roi(cal, frame_w, frame_h, dx, dy, dw, dh):
    x, y, w, h = roi_bounds(frame_w, frame_h, cal.roi)
    x = min(max(0, x + dx), frame_w - 2)
    y = min(max(0, y + dy), frame_h - 2)
    w = min(max(8, w + dw), frame_w - x)
    h = min(max(8, h + dh), frame_h - y)
    cal.roi = {
        "x": x / float(frame_w),
        "y": y / float(frame_h),
        "w": w / float(frame_w),
        "h": h / float(frame_h),
    }


def _status_after_lock(cal, labeled):
    errors = replay_errors(cal)
    if not errors:
        return "locked {0:.0f} deg".format(labeled)
    mean = sum(errors) / float(len(errors))
    return "locked {0:.0f} deg   replay {1:.1f} deg".format(labeled, mean)


def analyze(frame, cal):
    view = measure(frame, cal)
    return view, estimate_view(view, cal, correct=True)


def run_once(frame, cal, overlay_path):
    view, result = analyze(frame, cal)
    if overlay_path:
        folder = os.path.dirname(overlay_path)
        if folder and not os.path.isdir(folder):
            os.makedirs(folder)
        cv2.imwrite(overlay_path, draw_overlay(frame, view, result, cal, "baseline"))
    _print_result(view, result, cal)
    return result


def _print_result(view, result, cal):
    x0, y0, roi_w, roi_h = view.bounds
    print("roi pixels x={0} y={1} w={2} h={3}".format(x0, y0, roi_w, roi_h))
    print("fractions red={0:.4f} black={1:.4f} blue={2:.4f}".format(
        view.fractions["red"], view.fractions["black"], view.fractions["blue"]))
    print("balances red={0:.3f} black={1:.3f} blue={2:.3f} axis={3}".format(
        view.balances["red"], view.balances["black"], view.balances["blue"], cal.balance_axis))
    if result.valid:
        print("angle {0:.2f} deg  confidence {1:.2f}  present {2}".format(
            result.angle_deg, result.confidence, ",".join(result.present)))
    else:
        print("no paddle face in the ROI")


def run_live(source, cal):
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    _trackbar("R H max", cal.red_h_low_max, 40)
    _trackbar("R H wrap", cal.red_h_high_min, 179)
    _trackbar("R S min", cal.red_s_min, 255)
    _trackbar("R V min", cal.red_v_min, 255)
    _trackbar("B H low", cal.blue_h_low, 179)
    _trackbar("B H high", cal.blue_h_high, 179)
    _trackbar("B S min", cal.blue_s_min, 255)
    _trackbar("B V min", cal.blue_v_min, 255)
    _trackbar("K S max", cal.black_s_max, 255)
    _trackbar("K V max", cal.black_v_max, 255)
    status = "bottom half of the blade. 1 locks this view as 0 deg if red is full"
    paused = None
    try:
        while True:
            frame = paused if paused is not None else source.read()
            if frame is None:
                if cv2.waitKey(50) & 0xFF in (ord("q"), 27):
                    break
                continue
            _read_trackbars(cal)
            view, result = analyze(frame, cal)
            cv2.imshow(WINDOW, draw_overlay(frame, view, result, cal, status))
            key = cv2.waitKeyEx(1)
            if key < 0:
                continue
            low = key & 0xFF
            if low in (ord("q"), 27):
                break
            if low == ord(" "):
                paused = None if paused is not None else frame.copy()
                status = "paused" if paused is not None else "live"
                continue
            if low == ord("w"):
                written = save_calibration(cal)
                status = "saved {0}".format(os.path.basename(written[0]))
                print("saved")
                for path in written:
                    print(path)
                continue
            if low == ord("f"):
                cal.perspective_sign = -cal.perspective_sign
                status = "perspective sign {0:+d}".format(cal.perspective_sign)
                continue
            if low == ord("a"):
                cal.balance_axis = "x" if cal.balance_axis == "y" else "y"
                status = "centroid axis {0}".format(cal.balance_axis)
                continue
            if low == ord("c"):
                cal.samples = []
                status = "cleared locked poses"
                continue
            if low == ord("n"):
                strongest = max(view.fractions, key=lambda color: view.fractions[color])
                if view.counts[strongest] > 0:
                    cal.active_neutral()[strongest] = view.balances[strongest]
                    status = "{0} face-on center {1:.3f}".format(strongest, view.balances[strongest])
                continue
            if low == ord("m"):
                strongest = max(view.fractions, key=lambda color: view.fractions[color])
                if view.fractions[strongest] > 0.05:
                    cal.scales[strongest] = view.fractions[strongest]
                    status = "{0} full-face scale {1:.3f}".format(strongest, view.fractions[strongest])
                continue
            if low in LOCK_ANGLES:
                labeled = LOCK_ANGLES[low]
                stored = record_sample(cal, view, labeled)
                if stored is None:
                    status = "not enough color to lock {0:.0f} deg".format(labeled)
                else:
                    status = _status_after_lock(cal, labeled)
                    print(status)
                continue
            frame_h, frame_w = frame.shape[:2]
            if key == ARROW_LEFT:
                _nudge_roi(cal, frame_w, frame_h, -2, 0, 0, 0)
            elif key == ARROW_RIGHT:
                _nudge_roi(cal, frame_w, frame_h, 2, 0, 0, 0)
            elif key == ARROW_UP:
                _nudge_roi(cal, frame_w, frame_h, 0, -2, 0, 0)
            elif key == ARROW_DOWN:
                _nudge_roi(cal, frame_w, frame_h, 0, 2, 0, 0)
            elif low == ord("["):
                _nudge_roi(cal, frame_w, frame_h, 0, 0, -2, 0)
            elif low == ord("]"):
                _nudge_roi(cal, frame_w, frame_h, 0, 0, 2, 0)
            elif low == ord(";"):
                _nudge_roi(cal, frame_w, frame_h, 0, 0, 0, -2)
            elif low == ord("'"):
                _nudge_roi(cal, frame_w, frame_h, 0, 0, 0, 2)
    finally:
        source.close()
        cv2.destroyAllWindows()


def run_sweep_model(args):
    model = SweepModel.load(args.sweep_model)

    def label(frame):
        angle = model.estimate(frame)
        return "Unknown pose" if angle is None else f"Camera command-equivalent: {angle:+.2f} deg"

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            raise SystemExit("Could not read " + args.image)
        print(label(frame))
        return
    source, _cameras = build_source(args)
    try:
        while True:
            frame = source.read()
            if frame is None:
                raise SystemExit("The camera did not return a frame.")
            text = label(frame)
            if args.once:
                print(text)
                return
            cv2.putText(frame, text, (20, frame.shape[0] - 30), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow(WINDOW, frame)
            if cv2.waitKey(1) & 0xff in (ord("q"), 27):
                return
    finally:
        source.close()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="Tune the paddle angle estimator.")
    parser.add_argument("--image", help="Analyze one saved frame instead of the camera.")
    parser.add_argument("--video", help="Loop a video file.")
    parser.add_argument("--camera", type=int, default=None, help="Camera index override.")
    parser.add_argument("--once", action="store_true", help="Print one live frame and exit.")
    parser.add_argument("--config", default=None, help="Calibration JSON to load.")
    parser.add_argument("--sweep-model", help="Use a fitted Gate Servo Sweep model.")
    args = parser.parse_args()
    if args.sweep_model:
        run_sweep_model(args)
        return
    cal = load_calibration(args.config)
    if args.image or args.once:
        if args.image:
            frame = cv2.imread(args.image)
            if frame is None:
                raise SystemExit("Could not read " + args.image)
            overlay = os.path.splitext(args.image)[0] + "_overlay.png"
            run_once(frame, cal, overlay)
            print("overlay " + overlay)
            return
        source, _cameras = build_source(args)
        try:
            frame = None
            for _attempt in range(8):
                frame = source.read()
            if frame is None:
                raise SystemExit("The camera did not return a frame.")
            overlay = os.path.join(os.path.dirname(os.path.abspath(__file__)), "captures", "live_overlay.png")
            run_once(frame, cal, overlay)
            print("overlay " + overlay)
        finally:
            source.close()
        return
    source, _cameras = build_source(args)
    print("Camera:", getattr(source, "name", "image"))
    print("0 deg = maximal red, then black at 120, blue at 240.")
    print("Put the red face parallel to the camera and press 1. Then rotate positive.")
    run_live(source, cal)


if __name__ == "__main__":
    main()
