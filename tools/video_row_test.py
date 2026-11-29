#!/usr/bin/env python3
"""Test crop-row detection on a video file — no ROS, no Docker.

Dependencies are managed by uv (see pyproject.toml in this directory).
First run will auto-create a venv and install opencv + numpy.

Usage:
    cd tools
    uv run video_row_test.py /path/to/video.mp4
    uv run video_row_test.py /path/to/video.mp4 --detector tsm
    uv run video_row_test.py /path/to/video.mp4 --detector both --output annotated.mp4
    uv run video_row_test.py /path/to/video.mp4 --csv /tmp/nav.csv   # export metrics

Keys while running:
    Space       pause / resume
    S           step one frame (while paused)
    D           cycle detector: scanwin → tsm → both
    N           toggle navigation metrics overlay
    ESC / Q     quit
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Import the detection modules (ROS-free — no rclpy, no cv_bridge).
# They live alongside this script in tools/.
# ---------------------------------------------------------------------------
import crop_row_detector as detector
import triangle_scan as tsm


# ═══════════════════════════════════════════════════════════════════════════
# Navigation metrics  (same values crop_row_node publishes to ROS)
# ═══════════════════════════════════════════════════════════════════════════

@dataclass
class NavMetrics:
    """Mirrors topics: /aoc/conditions/row_offset and
    /aoc/conditions/row_heading_error."""
    row_offset: float          # [-1, 1]  0 = centred, ±1 = at image edge
    heading_error_rad: float   # radians  0 = vertical, + = row leans right
    bottom_x_px: float         # row x at bottom of image
    valid: bool

    @staticmethod
    def from_scanwin_row(row: tuple, img_w: int) -> NavMetrics:
        """Row is (bottom_x, slope_m, intercept_b) from detect_crop_rows."""
        bx, m, _b = row
        return NavMetrics(
            row_offset=(bx - img_w / 2) / (img_w / 2),
            heading_error_rad=math.atan(m),
            bottom_x_px=bx,
            valid=True,
        )
    @staticmethod
    def from_tsm(result, img_w: int) -> NavMetrics:
        return NavMetrics(
            row_offset=(result.bottom_x - img_w / 2) / (img_w / 2),
            heading_error_rad=math.atan(result.slope),
            bottom_x_px=result.bottom_x,
            valid=result.valid,
        )

    @staticmethod
    def invalid() -> NavMetrics:
        return NavMetrics(row_offset=0.0, heading_error_rad=0.0, bottom_x_px=0.0, valid=False)

    def fmt_str(self) -> str:
        if not self.valid:
            return "offset=N/A   heading=N/A"
        heading_deg = math.degrees(self.heading_error_rad)
        return (f"offset={self.row_offset:+.3f}  "
                f"heading={self.heading_error_rad:+.4f} rad ({heading_deg:+.1f}°)  "
                f"bottom_x={self.bottom_x_px:.0f} px")

    def csv_header(self) -> str:
        return "frame,row_offset,heading_error_rad,heading_error_deg,bottom_x_px,valid"

    def csv_row(self, frame_idx: int) -> str:
        return (f"{frame_idx},{self.row_offset:.6f},{self.heading_error_rad:.6f},"
                f"{math.degrees(self.heading_error_rad):.4f},{self.bottom_x_px:.2f},{int(self.valid)}")


# ===========================================================================
# Default parameters  (mirrors crop_row_params.yaml)
# ===========================================================================
DEFAULT_PARAMS = {
    # ExG segmentation
    "close_kernel": 21,
    "min_threshold": 15.0,
    # Plant centroids
    "neighborhood_px": 30,
    "min_dist_px": 10.0,
    "min_area": 50.0,
    # Scanwin
    "n_windows": 10,
    "win_w": 80,
    # TSM
    "tsm_anchor_select": "spatial_prior",
    "tsm_n_rows": 1,
    "tsm_max_angle_deg": 30.0,
    "tsm_filter_alpha": 0.4,
    "tsm_morph_kernel": 5,
    "tsm_prior_lambda": 0.01,
    "tsm_prior_init_frac": 0.3,
}


# ===========================================================================
# Pipeline
# ===========================================================================

def run_scanwin(bgr: np.ndarray, params: dict) -> tuple[list, np.ndarray]:
    """Run the ExG + scanwin pipeline.  Returns (rows, centers)."""
    mask, otsu_t = detector.compute_exg_mask(
        bgr,
        close_kernel=params["close_kernel"],
        min_threshold=params["min_threshold"],
    )
    centers = detector.get_plant_centers(
        mask,
        min_area=params["min_area"],
        neighborhood_px=params["neighborhood_px"],
        min_dist_px=params["min_dist_px"],
    )
    h, w = bgr.shape[:2]
    rows = detector.detect_crop_rows(
        centers, w, h,
        n_windows=params["n_windows"],
        win_w=params["win_w"],
    )
    return rows, centers


class TSMState:
    """Persistent state for TSM temporal filtering across frames."""

    def __init__(self, params: dict):
        self.params = params
        self.filter = tsm.TSMFilter(tsm.TSMFilterParams(
            alpha=params["tsm_filter_alpha"],
            max_hold=2,
        ))
        self.prev_anchor: Optional[float] = None

    def process(self, bgr: np.ndarray) -> tuple[Optional[tsm.TSMResult], np.ndarray, np.ndarray]:
        mask, _otsu_t = detector.compute_exg_mask(
            bgr,
            close_kernel=self.params["close_kernel"],
            min_threshold=self.params["min_threshold"],
        )
        h, w = bgr.shape[:2]
        tsm_params = tsm.TSMParams(
            anchor_select=self.params["tsm_anchor_select"],
            morph_kernel=self.params["tsm_morph_kernel"],
            max_angle_deg=self.params["tsm_max_angle_deg"],
            prior_lambda=self.params["tsm_prior_lambda"],
            prior_init_frac=self.params["tsm_prior_init_frac"],
        )
        raw_result = tsm.detect_central_row(
            mask,
            tsm_params,
            prev_anchor=self.prev_anchor,
        )
        filtered = self.filter.update(raw_result, w, h)
        self.prev_anchor = filtered.anchor_xy[0]
        return (filtered if filtered.valid else None), mask, raw_result


# ═══════════════════════════════════════════════════════════════════════════
# UI
# ═══════════════════════════════════════════════════════════════════════════

DETECTOR_LABELS = ["scanwin", "tsm", "both"]
COLOUR_BG = (30, 30, 30)
COLOUR_TEXT = (200, 200, 200)
COLOUR_ACCENT = (0, 255, 255)
COLOUR_NAV = (0, 255, 128)   # green-ish for nav metrics


def _draw_hud(frame: np.ndarray, detector_mode: int, fps: float,
              paused: bool, scanwin_rows: list, tsm_result,
              scanwin_centers, img_w: int,
              nav: Optional[NavMetrics] = None,
              show_nav: bool = True) -> np.ndarray:
    """Overlay a status bar at the bottom with optional nav metrics."""
    h, w = frame.shape[:2]
    bar_h = 40 if not show_nav else 56
    hud = np.zeros((h + bar_h, w, 3), dtype=np.uint8)
    hud[:h, :] = frame
    hud[h:, :] = COLOUR_BG

    y = h + 16
    mode_str = DETECTOR_LABELS[detector_mode]
    label = f"detector: {mode_str}  |  {fps:.0f} fps" + ("  [PAUSED]" if paused else "")
    cv2.putText(hud, label, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                0.45, COLOUR_TEXT, 1, cv2.LINE_AA)
    y += 14

    if detector_mode in (0, 2) and scanwin_rows:
        cv2.putText(hud, f"scanwin: {len(scanwin_rows)} row(s)  centres: {len(scanwin_centers)}",
                    (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLOUR_TEXT, 1, cv2.LINE_AA)
        y += 14

    if detector_mode in (1, 2) and tsm_result is not None:
        r = tsm_result
        cv2.putText(hud,
                    f"TSM: anchor=({r.anchor_xy[0]:.0f},{r.anchor_xy[1]:.0f})  "
                    f"base_x={r.bottom_x:.0f}  slope={r.slope:.4f}",
                    (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLOUR_TEXT, 1, cv2.LINE_AA)
        y += 14

    if show_nav and nav is not None:
        cv2.putText(hud, nav.fmt_str(),
                    (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLOUR_NAV, 1, cv2.LINE_AA)

    return hud


# ===========================================================================
# Main
# ===========================================================================

def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Test crop-row detection on a video file (no ROS required)",
    )
    parser.add_argument("video", help="Path to video file")
    parser.add_argument(
        "--detector", "-d", choices=["scanwin", "tsm", "both"],
        default="both",
        help="Detection method (default: both)",
    )
    parser.add_argument(
        "--output", "-o",
        help="Save annotated video to this path",
    )
    parser.add_argument(
        "--no-gui", action="store_true",
        help="Headless mode: print per-frame stats, don't open a window",
    )
    parser.add_argument(
        "--csv",
        help="Export navigation metrics to a CSV file",
    )
    parser.add_argument(
        "--print-nav", action="store_true",
        help="Print navigation metrics to console every frame (even in GUI mode)",
    )
    args = parser.parse_args(argv)

    if not Path(args.video).is_file():
        print(f"ERROR: video not found: {args.video}", file=sys.stderr)
        sys.exit(1)

    detector_mode = DETECTOR_LABELS.index(args.detector)
    params = dict(DEFAULT_PARAMS)
    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print(f"ERROR: cannot open video: {args.video}", file=sys.stderr)
        sys.exit(1)

    native_fps = cap.get(cv2.CAP_PROP_FPS) or 10.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    frame_delay_ms = int(1000.0 / native_fps)

    print(f"Video: {width}x{height}  {native_fps:.1f} fps  {total_frames} frames")
    print(f"Detector: {args.detector}")
    print("Keys: Space=pause  S=step  D=cycle detector  N=toggle nav overlay  ESC/Q=quit")
    # Print CSV-style header for console
    print(f"{'frame':>5s}  {'offset':>8s}  {'heading_rad':>11s}  {'heading_deg':>11s}  {'bottom_x':>9s}  {'valid':>5s}")
    print(f"{'-----':>5s}  {'------':>8s}  {'-----------':>11s}  {'-----------':>11s}  {'---------':>9s}  {'-----':>5s}")
    print()

    tsm_state = TSMState(params)
    paused = False
    show_nav_overlay = True
    out_writer = None
    csv_file = None

    if args.output:
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        out_writer = cv2.VideoWriter(args.output, fourcc, native_fps, (width, height + 40))
        print(f"Saving output to: {args.output}")

    if args.csv:
        csv_file = open(args.csv, "w")
        csv_file.write(NavMetrics.csv_header() + "\n")
        print(f"Writing nav metrics to: {args.csv}")

    frame_idx = 0
    last_fps_update = time.monotonic()
    fps_frame_count = 0
    display_fps = native_fps
    nav = None

    if not args.no_gui:
        cv2.namedWindow("Row Detection", cv2.WINDOW_NORMAL)

    while True:
        if not paused:
            ret, bgr = cap.read()
            if not ret:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ret, bgr = cap.read()
                if not ret:
                    break
                tsm_state = TSMState(params)  # reset TSM filter on loop
                print("--- loop ---")
            frame_idx += 1
        else:
            cap.set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
            ret, bgr = cap.read()
            if not ret:
                break

        if bgr is None:
            break

        # --- Run detectors ---
        scanwin_rows: list = []
        scanwin_centers: np.ndarray = np.empty((0, 2), dtype=int)
        tsm_result: Optional[tsm.TSMResult] = None

        if detector_mode in (0, 2):  # scanwin or both
            scanwin_rows, scanwin_centers = run_scanwin(bgr, params)

        if detector_mode in (1, 2):  # TSM or both
            tsm_result, _tsm_mask, _raw = tsm_state.process(bgr)

        # --- Compute navigation metrics ---
        if detector_mode in (0, 2) and scanwin_rows:
            nav = NavMetrics.from_scanwin_row(scanwin_rows[0], width)
        elif detector_mode in (1, 2) and tsm_result is not None:
            nav = NavMetrics.from_tsm(tsm_result, width)
        else:
            nav = NavMetrics.invalid()

        # --- Print nav metrics to console ---
        # Print every frame in headless or --print-nav mode; otherwise
        # print only every 30th frame (or when nav changes validity).
        do_print = args.no_gui or args.print_nav
        if do_print or frame_idx % 30 == 0 or (frame_idx > 0 and getattr(main, '_last_valid', None) != nav.valid):
            print(f"  {frame_idx:5d}  {nav.row_offset:+8.4f}  {nav.heading_error_rad:+11.6f}  "
                  f"{math.degrees(nav.heading_error_rad):+11.2f}  {nav.bottom_x_px:9.1f}  {str(nav.valid):>5s}")
        main._last_valid = nav.valid  # type: ignore[attr-defined]

        # --- Write CSV ---
        if csv_file is not None:
            csv_file.write(nav.csv_row(frame_idx) + "\n")

        # --- Draw ---
        if args.no_gui:
            # headless: nothing more to do
            pass
        else:
            if detector_mode in (0, 2) and (scanwin_rows or len(scanwin_centers)):
                debug = detector.draw_debug(
                    bgr, scanwin_centers, scanwin_rows, width, height,
                )
            else:
                debug = bgr.copy()

            # TSM overlay: draw the detected line in red/yellow
            if detector_mode in (1, 2) and tsm_result is not None:
                r = tsm_result
                x_top = int(r.anchor_xy[0])
                y_top = int(r.anchor_xy[1])
                x_bot = int(r.bottom_x)
                cv2.line(debug, (x_top, y_top), (x_bot, height - 1),
                         (0, 0, 255), 2)
                cv2.circle(debug, (x_top, y_top), 6, (0, 255, 255), -1)

            # HUD bar with nav metrics
            display = _draw_hud(debug, detector_mode, display_fps,
                                paused, scanwin_rows, tsm_result,
                                scanwin_centers, width,
                                nav=nav, show_nav=show_nav_overlay)

            cv2.imshow("Row Detection", display)

            if out_writer is not None:
                out_writer.write(display)

        # --- FPS counter ---
        fps_frame_count += 1
        now = time.monotonic()
        if now - last_fps_update >= 1.0:
            display_fps = fps_frame_count / (now - last_fps_update)
            fps_frame_count = 0
            last_fps_update = now

        # --- Keyboard ---
        if not args.no_gui:
            key = cv2.waitKey(frame_delay_ms if not paused else 0) & 0xFF
            if key == 27 or key == ord("q"):       # ESC or Q
                break
            elif key == ord(" "):                   # Space
                paused = not paused
            elif key == ord("s"):                   # S — step forward
                if paused:
                    frame_idx += 1
            elif key == ord("d"):                   # D — cycle detector
                detector_mode = (detector_mode + 1) % 3
                tsm_state = TSMState(params)
                print(f"  detector → {DETECTOR_LABELS[detector_mode]}")
            elif key == ord("n"):                   # N — toggle nav overlay
                show_nav_overlay = not show_nav_overlay
                print(f"  nav overlay: {'ON' if show_nav_overlay else 'OFF'}")
        else:
            # Headless: small delay so we don't spin at 100% CPU
            time.sleep(frame_delay_ms / 1000.0)

    cap.release()
    if out_writer is not None:
        out_writer.release()
        print(f"Output saved: {args.output}")
    if csv_file is not None:
        csv_file.close()
        print(f"CSV saved: {args.csv}")
    cv2.destroyAllWindows()
    print(f"\nDone — {frame_idx} frames processed.")


if __name__ == "__main__":
    main()