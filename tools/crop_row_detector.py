#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright 2022 Agricultural-Robotics-Bonn
# Copyright 2026 Agroecology Lab Ltd
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# crop_row_detector.py
# ====================
# ROS-free crop-row detection functions extracted from crop_row_node.py.
#
# This module has ZERO ROS dependencies — only numpy, opencv, and the
# standard library.  It can be imported and tested without a ROS 2
# installation, e.g. in a plain `uv run` script or a pytest session.
#
# Functions:
#   Camera                — pinhole camera model
#   wrap_to_pi            — angle normalisation
#   visual_servoing_ctl   — Cherubini & Chaumette interaction matrix
#   compute_exg_mask      — ExG + Otsu vegetation segmentation
#   get_plant_centers     — distance-transform local maxima
#   fit_line              — polyfit through (x,y) points
#   detect_crop_rows      — scanwin sliding-window line finder
#   draw_debug            — annotated overlay for visual inspection
#
# When this module is present, crop_row_node.py can drop its own copies
# of these definitions and import them:
#   from sowbot_row_follow.crop_row_detector import (
#       Camera, wrap_to_pi, visual_servoing_ctl,
#       compute_exg_mask, get_plant_centers,
#       fit_line, detect_crop_rows, draw_debug,
#   )
# ---------------------------------------------------------------------------
from __future__ import annotations, division, print_function

import math
from typing import Optional

import cv2 as cv
import numpy as np


# ===========================================================================
# Camera model  (from camera.py — BSD-2)
# ===========================================================================
class Camera:
    def __init__(self, f=1, deltaz=1.2, deltay=0, scale=1,
                 tilt_angle=np.deg2rad(-80), pixel_size=0.96,
                 cx=0, cy=0, ar=1):
        self.f = f
        self.deltaz = deltaz
        self.deltay = deltay
        self.scale = scale
        self.tilt_angle = tilt_angle
        self.pixel_size = pixel_size
        self.cx = cx
        self.cy = cy
        self.ar = ar


# ===========================================================================
# Visual servoing controller  (from controller.py — BSD-2)
# Cherubini & Chaumette interaction matrix, preserved exactly.
# ===========================================================================
def wrap_to_pi(theta: float) -> float:
    while theta < -math.pi:
        theta += 2 * math.pi
    while theta > math.pi:
        theta -= 2 * math.pi
    return theta


def visual_servoing_ctl(camera: Camera,
                        desired_state: np.ndarray,
                        actual_state: np.ndarray,
                        v_des: float) -> float:
    x = actual_state[0]
    y = actual_state[1]
    theta = actual_state[2]
    lambda_x_1 = 10
    lambda_w_1 = 3000
    lambdavec = np.array([lambda_x_1, lambda_w_1])
    controller_type = 0
    angle = camera.tilt_angle
    delta_z = camera.deltaz
    IntMat = np.array([
        [(-np.sin(angle) - y * np.cos(angle)) / delta_z, 0,
         x * (np.sin(angle) + y * np.cos(angle)) / delta_z,
         x * y, -1 - x**2, y],
        [0, -(np.sin(angle) + y * np.cos(angle)) / delta_z,
         y * (np.sin(angle) + y * np.cos(angle)) / delta_z,
         1 + y**2, -x * y, -x],
        [np.cos(angle) * np.cos(theta)**2 / delta_z,
         np.cos(angle) * np.cos(theta) * np.sin(theta) / delta_z,
         -(np.cos(angle) * np.cos(theta) * (y * np.sin(theta) + x * np.cos(theta))) / delta_z,
         -(y * np.sin(theta) + x * np.cos(theta)) * np.cos(theta),
         -(y * np.sin(theta) + x * np.cos(theta)) * np.sin(theta), -1]
    ])
    delta_y = camera.deltay
    TransfMat = np.array([
        [0,               -delta_y],
        [-np.sin(angle),   0],
        [np.cos(angle),    0],
        [0,                0],
        [0,               -np.cos(angle)],
        [0,               -np.sin(angle)],
    ])
    Trans_vel = TransfMat[:, 0]
    Trans_ang = TransfMat[:, 1]
    Jac = np.array([IntMat[controller_type, :], IntMat[2, :]])
    Jac_vel = np.matmul(Jac, Trans_vel)
    Jac_ang = np.matmul(Jac, Trans_ang)
    Jac_ang_pi = np.linalg.pinv([Jac_ang])
    trans_delta = actual_state[controller_type] - desired_state[controller_type]
    ang_delta = actual_state[2] - desired_state[2]
    delta = np.array([trans_delta, wrap_to_pi(ang_delta)])
    temp = lambdavec * delta
    ang_fb = np.matmul(-Jac_ang_pi.T, (temp + Jac_vel * v_des))
    return float(np.squeeze(ang_fb))


# ===========================================================================
# ExG vegetation index + contour extraction  (from imageProc.py — BSD-2)
# ===========================================================================
def compute_exg_mask(bgr_img: np.ndarray, close_kernel: int = 21,
                      min_threshold: float = 15.0):
    """ExG + Otsu vegetation mask.

    close_kernel (engineering addition, NOT in the original imageProc.py):
    a morphological CLOSE pass (dilate-then-erode) applied after the
    existing dilate step, to reconnect fragments of the SAME plant that the
    binary threshold splits apart — leaf-vein shadow, partial occlusion, or
    canopy texture can break one physical plant into several disconnected
    blobs. Without this, get_plant_centers() returns one centroid per
    fragment instead of one per plant: a large/textured plant ends up with
    several scattered dots near its edges instead of one dot near its
    centre, while a uniform small plant (one solid blob already) is
    unaffected and still gets exactly one dot.

    Unlike plain dilate (which only grows the mask and never shrinks it
    back), CLOSE dilates then erodes by the same amount — small gaps between
    nearby fragments get bridged, but the mask's outer boundary returns
    close to its original extent rather than growing every frame.

    close_kernel trades off two failure modes and has no value that is safe
    for every gap size:
      too small — leaves intra-plant fragments unmerged (the bug above).
      too large — bridges the gap between two DISTINCT neighbouring plants,
                  silently merging them into one false centroid.
    21 was chosen empirically (see triangle_scan fit-mode test harness notes)
    as large enough to close typical leaf-vein/shadow gaps (validated up to
    ~25px gaps) while requiring an edge-to-edge plant spacing below ~25-30px
    before two real plants would merge — narrower than any reasonable
    in-row lettuce spacing at this camera's working distance. Re-validate
    against your own field footage if camera height/FOV changes
    significantly. Set to 0 to disable and get the original dilate-only mask.

    min_threshold (engineering addition, NOT in the original imageProc.py):
    Otsu's method finds the ExG cut that best splits THIS FRAME's histogram
    into two classes — it is global and per-frame adaptive, with no
    awareness of what "real vegetation" looks like in absolute terms. On a
    low-vegetation frame (end-of-row: mostly bare soil, little/no real
    canopy) there's no strong green mass to anchor the split, so Otsu can
    settle on a low threshold and classify weak background noise — soil
    colour variation, shadow, render/compression artefacts — as
    "vegetation" simply because it's marginally greener than the rest of an
    already-green-starved frame. This is most dangerous exactly at row-end,
    when correctly reporting "no vegetation" matters most.
    min_threshold floors Otsu's choice: if the frame doesn't have enough
    real green content to justify a cut at or above this value, fall back
    to a fixed threshold instead of an increasingly permissive adaptive one.

    15.0 is an UNVALIDATED PLACEHOLDER, not a calibrated value — same
    situation as tsm_line_min_sum before you had real numbers for it.

    Returns (mask, otsu_threshold) — otsu_threshold is Otsu's own choice
    BEFOR any floor was applied, for calibration logging.
    """
    img = bgr_img.astype("int32")
    b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
    exg = 2 * g - r - b
    exg[exg < 0] = 0
    exg = exg.astype("uint8")
    blur = cv.GaussianBlur(exg, (5, 5), 0)
    otsu_t, mask = cv.threshold(blur, 0, 255, cv.THRESH_BINARY + cv.THRESH_OTSU)
    if min_threshold > 0 and otsu_t < min_threshold:
        _, mask = cv.threshold(blur, min_threshold, 255, cv.THRESH_BINARY)
    kernel = np.ones((10, 10), np.uint8)
    mask = cv.dilate(mask, kernel, iterations=1)
    if close_kernel and close_kernel > 0:
        ck = np.ones((close_kernel, close_kernel), np.uint8)
        mask = cv.morphologyEx(mask, cv.MORPH_CLOSE, ck)
    return mask, float(otsu_t)


def get_plant_centers(mask: np.ndarray, min_area: float,
                      neighborhood_px: int = 30,
                      min_dist_px: float = 10.0) -> np.ndarray:
    """Find plant centres via distance-transform local maxima.

    The distance transform assigns each foreground pixel its distance to the
    nearest background edge.  Local maxima of that field are maximally-interior
    points — one per convex lobe, i.e. one per plant even when several plants
    have merged.  A non-maximum suppression radius of ``neighborhood_px``
    prevents multiple peaks from the same plant.

    ``min_dist_px``  — reject artefacts at blob edges (noise pixels whose
    distance value is tiny).  ~half the dilation kernel radius works well.

    ``min_area``  — kept for API compatibility; ignored in this implementation.
    """
    dist = cv.distanceTransform(mask, cv.DIST_L2, 5)
    nb = int(neighborhood_px) * 2 + 1
    dilated = cv.dilate(dist, np.ones((nb, nb), np.float32))
    local_max = (dist >= dilated - 0.5) & (dist > min_dist_px)
    ys, xs = np.nonzero(local_max)
    if xs.size == 0:
        return np.empty((0, 2), dtype=int)
    return np.stack([xs, ys], axis=1).astype(int)


# ===========================================================================
# Scanwin sliding-window line fit  (from imageProc.findLinesInImage — BSD-2)
# ===========================================================================
def fit_line(points_xy: np.ndarray):
    if len(points_xy) < 2:
        return None, None
    y = points_xy[:, 1].astype(float)
    x = points_xy[:, 0].astype(float)
    if np.std(y) < 1.0:
        return None, None
    m, b = np.polyfit(y, x, 1)
    return m, b


def detect_crop_rows(centers: np.ndarray,
                     img_w: int, img_h: int,
                     n_windows: int, win_w: int) -> list:
    if len(centers) == 0:
        return []
    step = img_w / n_windows
    rows = []
    for i in range(n_windows):
        left = i * step
        right = left + win_w
        in_win = centers[(centers[:, 0] >= left) & (centers[:, 0] < right)]
        if len(in_win) < 2:
            continue
        m, b = fit_line(in_win)
        if m is None:
            continue
        bx = m * img_h + b
        if 0 <= bx <= img_w:
            rows.append((bx, m, b))
    return rows


# ===========================================================================
# Debug overlay  (from imageProc.drawGraphics — BSD-2)
# ===========================================================================
def draw_debug(bgr: np.ndarray, centers: np.ndarray,
               rows: list, img_w: int, img_h: int,
               held: bool = False, swap_remaining_s: float = 0.0,
               avg_row: Optional[tuple] = None,
               row_offset_active: bool = False) -> np.ndarray:
    """Draw debug overlay.

    rows             — individual detected rows; green, amber when swap-hold active.
    avg_row          — (bx, m, b) averaged heading. Supplied only for tsm_n_rows > 1;
                       None for single-row and scanwin paths.
                         red    — all bands valid, heading is a true average.
                         yellow — single-row offset active (one band missing; heading
                                  is the detected row shifted by _last_row_spacing_px/2
                                  toward the missing band).
    row_offset_active — True when the single-row offset has been applied this frame.
    The vertical centre reference is drawn in grey so it does not clash with
    the averaged-heading line.
    """
    out = bgr.copy()
    for (cx, cy) in centers:
        cv.circle(out, (cx, cy), 4, (255, 0, 255), -1)
    # Individual rows: green, amber if swap-hold active
    line_colour = (0, 165, 255) if held else (0, 255, 0)
    for (bx, m, b) in rows:
        x_top = int(m * 0 + b)
        x_bot = int(bx)
        cv.line(out, (x_top, 0), (x_bot, img_h), line_colour, 2)
    # Averaged heading (multi-row TSM only):
    #   red    — full average (all bands valid)
    #   yellow — single-row offset applied (one or more bands missing)
    if avg_row is not None:
        bx, m, b = avg_row
        avg_colour = (0, 255, 255) if row_offset_active else (0, 0, 255)
        cv.line(out, (int(b), 0), (int(bx), img_h), avg_colour, 2)
    # Vertical centre reference: thin grey (offset reference, not heading)
    cv.line(out, (img_w // 2, 0), (img_w // 2, img_h), (128, 128, 128), 1)
    if held and swap_remaining_s > 0.0:
        label = "HOLD %.1fs" % swap_remaining_s
        cv.putText(out, label, (8, 24),
                   cv.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2, cv.LINE_AA)
    if row_offset_active:
        cv.putText(out, "1-ROW", (8, 48),
                   cv.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv.LINE_AA)
    return out