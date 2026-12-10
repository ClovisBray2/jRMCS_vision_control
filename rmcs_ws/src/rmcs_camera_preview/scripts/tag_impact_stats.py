#!/usr/bin/env python3
"""复写纸弹着点（ArUco 标签命中印记）统计工具。

用法 1：处理一张照片（推荐，宿主机/容器内都能跑）
    python3 tag_impact_stats.py --image /path/tag_after_shoot.jpg --marker-size 0.12

用法 2：直接订阅相机话题（在车上实时看）
    python3 tag_impact_stats.py --topic /camera/image_raw --marker-size 0.12

用法 3：画面里没有 ArUco 图案、只有复写纸点迹（点迹模式）
    python3 tag_impact_stats.py --image 背面照片.jpg --dots-only
    python3 tag_impact_stats.py --topic /camera/image_raw --dots-only

原理
    1. 用 OpenCV ArUco 检测画面里的标签（默认 DICT_4X4_50、id 0、黑边 12cm）；
       —— 若画面里没有标签图案（只有复写纸点迹），加 --dots-only 走「纸面点迹」模式：
          用纸面（默认 A4 210x297mm）的四个角建立坐标系（原点=纸面中心、x 右、y 上、mm），
          再检测深色点迹；标签居中打印在 A4 上时，纸面中心就是标签中心。
    2. 用标签/纸面四角做单应变换，把图像「拉平」成坐标系下的俯视图
       （x 向右、y 向上，原点为标签中心/纸面中心，单位毫米）；
    3. 在标签区域（可外扩 --search-margin-mm）里找深色印记：
       - 默认模式：按亮度阈值找暗斑，并用「标签自身应有的黑白格」掩膜排除印刷图案；
       - 参考模式（--reference 干净标签照片）：与干净照片做差，找新增印记，
         适合光照不均匀、印记较浅的情况；
    4. 把每个印记中心换算到标签毫米坐标，统计均值、方差、协方差、1σ 椭圆。

输出
    - 终端打印：命中数、均值（mm）、标准差/方差（mm²）、协方差、相关系数、
      径向 RMS、1σ 椭圆长短半轴与倾角、每个印记坐标；
    - 标注图：默认写 <image>_impact.jpg（标签坐标系俯视图）与
      <image>_impact_orig.jpg（原图视角），用 --output / --output-orig 指定；
    - --json 输出结构化结果，--csv 输出每个印记的坐标。

注意
    - 印记落在标签黑色格子上时无法与背景区分，统计不到；建议瞄准标签中心附近射击，
      或改用 --reference 模式：孔洞把黑色格打穿后，与干净照片的差值可以检出。
    - marker_size 是标签【黑色外框】的实测边长（A4 打印 12cm 标签 = 0.12）。
    - 尺度只依赖 marker_size；填错会整体缩放印记坐标。
"""

import argparse
import json
import math
import os

import cv2
import numpy as np


# --------------------------------------------------------------------------------------
# OpenCV ArUco 兼容层
# --------------------------------------------------------------------------------------
# 容器里是老版本 OpenCV（Dictionary_get / DetectorParameters_create / detectMarkers(...)），
# 新版本（>=4.7）改成了 getPredefinedDictionary / ArucoDetector。两边都兼容。

def make_dictionary(name):
    try:
        dict_id = getattr(cv2.aruco, name)
    except AttributeError as exc:
        raise SystemExit(f"未知的 ArUco 字典名: {name}") from exc

    # 优先老 API（OpenCV <= 4.6）
    if hasattr(cv2.aruco, "Dictionary_get"):
        return cv2.aruco.Dictionary_get(dict_id)
    return cv2.aruco.getPredefinedDictionary(dict_id)


def make_detector_parameters():
    # OpenCV 4.6 里 DetectorParameters() 构造出来的对象不完整（用它会段错误），
    # 必须优先 DetectorParameters_create()；4.7+ 才用 DetectorParameters()。
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


def detect_markers(gray, dictionary, parameters):
    if hasattr(cv2.aruco, "detectMarkers"):
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
        return corners, ids
    detector = cv2.aruco.ArucoDetector(dictionary, parameters)
    corners, ids, _ = detector.detectMarkers(gray)
    return corners, ids


def marker_image(dictionary, marker_id, side_pixels):
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_pixels)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_pixels)


# --------------------------------------------------------------------------------------
# 标签外框回退检测
# --------------------------------------------------------------------------------------
# 复写纸印记可能糊住 / 打穿标签的位编码格子，导致 cv2.aruco.detectMarkers 解不出 id。
# 标签最外圈黑边通常仍然完整，所以 ArUco 检测失败时用「找近似正方形 + 比对理想图案」
# 的方式回退，保证标定（单应矩阵）仍然可用。

_fallback_announced = False

def warp_quad(image, corners, side):
    dst = np.array(
        [[0, 0], [side - 1, 0], [side - 1, side - 1], [0, side - 1]], dtype=np.float32
    )
    src = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    homography = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(image, homography, (side, side), flags=cv2.INTER_LINEAR)


def _corner_orders(points):
    """给出 8 种「四角 -> 标签 TL/TR/BR/BL」的候选顺序（4 个旋转 x 2 个方向）。"""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    orders = [np.roll(pts, -k, axis=0) for k in range(4)]
    reversed_pts = pts[::-1]
    orders += [np.roll(reversed_pts, -k, axis=0) for k in range(4)]
    return orders


def _pattern_score(warped_gray, ideal_marker, cells=6):
    """把候选四角拉平后，与理想标签图案逐格比对，返回一致比例（0~1）。"""
    side = ideal_marker.shape[0]
    cell_px = side / cells
    matches = 0
    total = 0
    for row in range(cells):
        for col in range(cells):
            px = int((col + 0.5) * cell_px)
            py = int((row + 0.5) * cell_px)
            total += 1
            observed_black = warped_gray[py, px] < 128
            expected_black = ideal_marker[py, px] < 128
            if observed_black == expected_black:
                matches += 1
    return matches / total


def find_tag_quad_fallback(gray, dictionary, marker_id, min_side_px=48, max_aspect=1.45):
    """ArUco 解码失败时，按标签外框找四边形，并用理想图案判别 4 个角的方向。"""
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    dark = cv2.bitwise_not(binary)
    contours, _ = cv2.findContours(dark, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    image_area = float(gray.shape[0] * gray.shape[1])
    ideal = marker_image(dictionary, marker_id, 240)

    best = None
    for contour in contours:
        perimeter = cv2.arcLength(contour, True)
        if perimeter < 4 * min_side_px:
            continue
        approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
        if len(approx) != 4 or not cv2.isContourConvex(approx):
            continue
        area = cv2.contourArea(approx)
        if area < image_area * 0.0015 or area > image_area * 0.98:
            continue

        rect_w, rect_h = cv2.minAreaRect(approx)[1]
        if min(rect_w, rect_h) < min_side_px:
            continue
        if max(rect_w, rect_h) / max(min(rect_w, rect_h), 1.0) > max_aspect:
            continue

        for order in _corner_orders(approx.reshape(4, 2)):
            warped = warp_quad(gray, order, ideal.shape[0])
            score = _pattern_score(warped, ideal)
            if best is None or score > best[0]:
                best = (score, order.copy(), area)

    if best is None:
        return None
    score, corners, area = best
    return {"corners": corners, "score": float(score), "area": float(area)}


# --------------------------------------------------------------------------------------
# 图像工具
# --------------------------------------------------------------------------------------

# --------------------------------------------------------------------------------------
# 点迹模式（纸面坐标系）：照片/画面里没有 ArUco 标签图案，只有复写纸留下的深色点
# --------------------------------------------------------------------------------------
# 用 A4 纸（或任意已知尺寸的纸）的四个角建立物理坐标系：原点=纸面中心、x 右、y 上、单位 mm。
# 若标签是居中打印在 A4 上（tag_id0_12cm_A4.png 就是这样），纸面中心即标签中心。

def order_quad(points):
    """把任意顺序的 4 个角点整理成 [左上, 右上, 右下, 左下]（适合大致正放的纸面）。"""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    total = pts.sum(axis=1)
    diff = np.diff(pts, axis=1).ravel()
    tl = pts[np.argmin(total)]
    br = pts[np.argmax(total)]
    tr = pts[np.argmin(diff)]
    bl = pts[np.argmax(diff)]
    return np.array([tl, tr, br, bl], dtype=np.float32)


def find_paper_quad(image):
    """在原图里找纸面的四边形（亮色纸张、背景较暗时最稳）。找不到返回 None。"""
    gray = to_gray(image)
    blur = cv2.GaussianBlur(gray, (7, 7), 0)
    _, bright = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    contours, _ = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    image_area = float(gray.shape[0] * gray.shape[1])
    best, best_score = None, 0.0
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < image_area * 0.2 or area > image_area * 0.99:
            continue
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
        if len(approx) == 4:
            pts = approx.reshape(4, 2)
        else:
            pts = cv2.boxPoints(cv2.minAreaRect(contour))
        pts = order_quad(pts)
        edge1 = float(np.linalg.norm(pts[1] - pts[0]))
        edge2 = float(np.linalg.norm(pts[2] - pts[1]))
        if edge1 < 40 or edge2 < 40:
            continue
        aspect = max(edge1, edge2) / max(min(edge1, edge2), 1.0)
        if not (1.05 <= aspect <= 2.5):
            continue
        # 评分：面积越大越像纸面
        if area > best_score:
            best, best_score = pts, area
    return best


def resolve_paper_orientation(corners, args):
    """决定纸面映射到坐标系的宽/高（mm）。

    - auto（默认）：按四边形上边与左边长度判断照片里纸面是横放还是竖放，
      使输出俯视图的宽高比与照片一致，不会把画面拉成细长；
    - portrait / landscape：强制指定。
    """
    short_mm = min(args.paper_width_mm, args.paper_height_mm)
    long_mm = max(args.paper_width_mm, args.paper_height_mm)
    pts = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    edge_top = float(np.linalg.norm(pts[1] - pts[0]))
    edge_left = float(np.linalg.norm(pts[3] - pts[0]))
    mode = getattr(args, "paper_orientation", "auto")
    if mode == "portrait":
        return short_mm, long_mm
    if mode == "landscape":
        return long_mm, short_mm
    # auto：照片里纸面哪条边长，哪条边就是“宽”
    return (long_mm, short_mm) if edge_top >= edge_left else (short_mm, long_mm)


def paper_warp(image, corners, paper_w_mm, paper_h_mm, px_per_mm):
    px_per_mm = max(float(px_per_mm), 0.1)
    width = max(int(round(paper_w_mm * px_per_mm)), 32)
    height = max(int(round(paper_h_mm * px_per_mm)), 32)

    def mm_to_px(x_mm, y_mm):
        return ((x_mm / paper_w_mm + 0.5) * width, (0.5 - y_mm / paper_h_mm) * height)

    half_w, half_h = paper_w_mm / 2.0, paper_h_mm / 2.0
    dst = np.array(
        [
            mm_to_px(-half_w, +half_h),
            mm_to_px(+half_w, +half_h),
            mm_to_px(+half_w, -half_h),
            mm_to_px(-half_w, -half_h),
        ],
        dtype=np.float32,
    )
    src = np.asarray(corners, dtype=np.float32).reshape(4, 2)
    homography = cv2.getPerspectiveTransform(src, dst)
    canvas = cv2.warpPerspective(to_bgr(image), homography, (width, height))
    return canvas, homography, width, height


def parse_paper_corners(values):
    if values is None:
        return None
    if len(values) != 8:
        raise SystemExit("--paper-corners 需要 8 个数字：x1 y1 x2 y2 x3 y3 x4 y4（任意顺序）")
    return order_quad(np.array(values, dtype=np.float32))


def detect_paper_dots(canvas, reference_canvas, args, paper_w_mm, paper_h_mm, px_per_mm, width, height):
    """在纸面俯视图里找复写纸留下的深色点迹，返回 hits（x_mm/y_mm 相对纸面中心）。"""
    gray = cv2.GaussianBlur(to_gray(canvas), (3, 3), 0)
    if reference_canvas is not None:
        ref_gray = cv2.GaussianBlur(to_gray(reference_canvas), (3, 3), 0)
        candidate = (cv2.absdiff(gray, ref_gray) > args.diff_threshold).astype(np.uint8) * 255
    else:
        candidate = (gray < args.dark_threshold).astype(np.uint8) * 255
        candidate = cv2.morphologyEx(candidate, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    # 只在纸面内部找（去掉纸张边缘 3mm 左右）
    margin = max(float(getattr(args, "paper_margin_mm", 3.0)), 0.0)
    half_w, half_h = paper_w_mm / 2.0, paper_h_mm / 2.0
    x0 = int(round(((-half_w + margin) / paper_w_mm + 0.5) * width))
    x1 = int(round(((half_w - margin) / paper_w_mm + 0.5) * width))
    y0 = int(round((0.5 - (half_h - margin) / paper_h_mm) * height))
    y1 = int(round((0.5 + (half_h - margin) / paper_h_mm) * height))
    search = np.zeros_like(gray)
    search[y0:y1, x0:x1] = 255
    candidate = cv2.bitwise_and(candidate, search)

    min_area_px = args.min_area_mm2 * px_per_mm * px_per_mm
    max_area_px = args.max_area_mm2 * px_per_mm * px_per_mm
    min_side_px = args.min_diameter_mm * px_per_mm
    max_side_px = args.max_diameter_mm * px_per_mm

    contours, _ = cv2.findContours(candidate, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hits = []
    for contour in contours:
        area_px = cv2.contourArea(contour)
        if area_px < min_area_px or area_px > max_area_px:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        circularity = 4.0 * math.pi * area_px / (perimeter * perimeter)
        if circularity < args.min_circularity:
            continue
        bx, by, bw, bh = cv2.boundingRect(contour)
        if bw < min_side_px or bh < min_side_px or bw > max_side_px or bh > max_side_px:
            continue
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        if aspect > args.max_aspect:
            continue
        moments = cv2.moments(contour)
        if abs(moments["m00"]) < 1e-9:
            continue
        cx = moments["m10"] / moments["m00"]
        cy = moments["m01"] / moments["m00"]
        x_mm = (cx / width - 0.5) * paper_w_mm
        y_mm = (0.5 - cy / height) * paper_h_mm
        if abs(x_mm) > half_w - margin or abs(y_mm) > half_h - margin:
            continue
        hits.append(
            {
                "x_mm": float(x_mm),
                "y_mm": float(y_mm),
                "area_mm2": float(area_px / (px_per_mm * px_per_mm)),
                "circularity": float(circularity),
                "cx_px": float(cx),
                "cy_px": float(cy),
            }
        )
    hits.sort(key=lambda hit: (hit["x_mm"], hit["y_mm"]))
    return hits


def draw_paper(canvas, hits, stats, paper_w_mm, paper_h_mm, px_per_mm):
    """在纸面俯视图上画点迹、均值十字、1σ 椭圆。"""
    image = canvas.copy()
    width, height = image.shape[1], image.shape[0]
    half_w, half_h = paper_w_mm / 2.0, paper_h_mm / 2.0

    def to_px(x_mm, y_mm):
        return (
            int(round((x_mm / paper_w_mm + 0.5) * width)),
            int(round((0.5 - y_mm / paper_h_mm) * height)),
        )

    cv2.rectangle(image, (2, 2), (width - 3, height - 3), (120, 120, 255), 1)
    for index, hit in enumerate(hits):
        center = to_px(hit["x_mm"], hit["y_mm"])
        cv2.circle(image, center, 6, (0, 255, 0), 1)
        cv2.putText(
            image,
            str(index + 1),
            (center[0] + 8, center[1] - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )
    if hits:
        mean_px = to_px(stats["mean_mm"][0], stats["mean_mm"][1])
        cv2.drawMarker(image, mean_px, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
        ellipse = stats["ellipse"]
        axes = (
            max(1, int(round(ellipse["major_mm"] * px_per_mm))),
            max(1, int(round(ellipse["minor_mm"] * px_per_mm))),
        )
        cv2.ellipse(image, mean_px, axes, -ellipse["angle_deg"], 0, 360, (255, 200, 0), 1)
    lines = [
        f"N={stats['count']}",
        f"mean=({stats['mean_mm'][0]:+.1f},{stats['mean_mm'][1]:+.1f}) mm",
        f"std=({stats['std_mm'][0]:.1f},{stats['std_mm'][1]:.1f}) mm",
        f"paper {paper_w_mm:.0f}x{paper_h_mm:.0f} mm",
    ]
    for row, text in enumerate(lines):
        cv2.putText(
            image,
            text,
            (6, 18 + row * 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return image


def analyze_dots_only(image, args, reference=None, full_frame_fallback=False):
    """点迹模式：用纸面四边形建立物理坐标系，再检测复写纸点迹并统计。

    reference 为 (reference_image, reference_corner) 时走差分模式（需要干净照片）。
    full_frame_fallback=True 时（仅文件模式），找不到纸面四角且画面长宽比≈纸面比例，
    就把整幅画面当作整张纸处理（照片/截图里纸占满画面的情况）。
    实时模式保持 False：从相机画面里找纸面边，找不到就显示原画面，避免把整幅画面误当作纸。
    """
    working = maybe_undistort(image, args)
    corners = parse_paper_corners(args.paper_corners) if args.paper_corners else find_paper_quad(working)
    if corners is None and full_frame_fallback:
        # 整张纸正好占满画面（纸边不可见）时，直接把整幅画面当成一张纸；
        # 用长宽比判断，避免把随便一张照片强行当成纸。
        frame_h, frame_w = working.shape[:2]
        short_mm = min(float(args.paper_width_mm), float(args.paper_height_mm))
        long_mm = max(float(args.paper_width_mm), float(args.paper_height_mm))
        if frame_h > 0 and frame_w > 0:
            frame_ratio = min(frame_w, frame_h) / float(max(frame_w, frame_h))
            paper_ratio = short_mm / long_mm
            if abs(frame_ratio - paper_ratio) / paper_ratio <= 0.08:
                corners = np.array(
                    [
                        [0.0, 0.0],
                        [float(frame_w - 1), 0.0],
                        [float(frame_w - 1), float(frame_h - 1)],
                        [0.0, float(frame_h - 1)],
                    ],
                    dtype=np.float32,
                )
                print(
                    "  [整幅] 没有找到纸面四角，画面长宽比≈纸面比例，"
                    f"按整幅画面=一张 {int(short_mm)}x{int(long_mm)}mm 纸处理。"
                )
    if corners is None:
        raise RuntimeError(
            "点迹模式：没有找到纸面四边形。请把整张纸拍进画面（背景要有对比），"
            "或用 --paper-corners \"x1,y1,x2,y2,x3,y3,x4,y4\" 手动给出纸面四角。"
        )
    # 纸面横放还是竖放：按四边形上边/左边的长度自动判断，避免把画面强行拉成细长
    paper_w_mm, paper_h_mm = resolve_paper_orientation(corners, args)
    canvas, homography, width, height = paper_warp(
        working, corners, paper_w_mm, paper_h_mm, args.paper_px_per_mm
    )

    reference_canvas = None
    if reference is not None:
        reference_image, reference_corners = reference
        reference_canvas, _, _, _ = paper_warp(
            reference_image,
            reference_corners,
            paper_w_mm,
            paper_h_mm,
            args.paper_px_per_mm,
        )
    hits = detect_paper_dots(
        canvas,
        reference_canvas,
        args,
        paper_w_mm,
        paper_h_mm,
        args.paper_px_per_mm,
        width,
        height,
    )
    stats = compute_stats(hits)
    stats["mode"] = "dots"
    stats["frame"] = "paper"
    stats["paper_size_mm"] = [paper_w_mm, paper_h_mm]
    return {
        "canvas": canvas,
        "homography": homography,
        "width": width,
        "height": height,
        "paper_w_mm": paper_w_mm,
        "paper_h_mm": paper_h_mm,
        "hits": hits,
        "stats": stats,
        "original": working,
    }


def to_gray(image):
    if image.ndim == 2:
        return image
    return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def to_bgr(image):
    if image.ndim == 3:
        return image
    return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


def maybe_undistort(image, args):
    """按需要做去畸变（--camera-matrix 给了才做）。内参按图像分辨率等比缩放。"""
    if args.camera_matrix is None:
        return image
    camera_matrix = np.array(args.camera_matrix, dtype=np.float64).reshape(3, 3)
    sx = image.shape[1] / float(args.calibration_width)
    sy = image.shape[0] / float(args.calibration_height)
    camera_matrix[0, 0] *= sx
    camera_matrix[0, 2] *= sx
    camera_matrix[1, 1] *= sy
    camera_matrix[1, 2] *= sy
    distort = (
        np.array(args.distort_coeff, dtype=np.float64).reshape(-1)
        if args.distort_coeff
        else np.zeros(5)
    )
    return cv2.undistort(image, camera_matrix, distort)


def pick_target(corners, ids, target_id, image_center):
    """从检测结果里挑一个标签。target_id < 0 时选离图像中心最近的。"""
    if ids is None or len(ids) == 0:
        return None

    candidates = []
    for corner, tag_id in zip(corners, ids.flatten()):
        tag_id = int(tag_id)
        if target_id >= 0 and tag_id != target_id:
            continue
        center = corner.reshape(4, 2).mean(axis=0)
        distance = float(np.linalg.norm(center - np.asarray(image_center, dtype=np.float64)))
        candidates.append((distance, tag_id, corner))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    distance, tag_id, corner = candidates[0]
    return tag_id, corner


def canonicalize(image, corners, marker_m, extent, px_per_m):
    """把标签四角映射成标签坐标系俯视图（x 右、y 上、原点标签中心，单位米）。

    返回 (canvas_bgr, H, width_px)。H 把原图像素映射到 canvas 像素。
    """
    span_m = marker_m * extent
    width = max(int(round(span_m * px_per_m)), 64)
    half = span_m / 2.0
    marker_half = marker_m / 2.0

    def to_px(x_m, y_m):
        return ((x_m + half) / span_m * width, (half - y_m) / span_m * width)

    dst = np.array(
        [
            to_px(-marker_half, +marker_half),  # 左上
            to_px(+marker_half, +marker_half),  # 右上
            to_px(+marker_half, -marker_half),  # 右下
            to_px(-marker_half, -marker_half),  # 左下
        ],
        dtype=np.float32,
    )
    src = corners.reshape(4, 2).astype(np.float32)
    homography = cv2.getPerspectiveTransform(src, dst)
    canvas = cv2.warpPerspective(
        to_bgr(image),
        homography,
        (width, width),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
    )
    return canvas, homography, width


def build_ideal_black(dictionary, marker_id, marker_m, px_per_m, pattern_margin_px, width):
    """生成标签俯视图里「应该印刷成黑色」的掩膜。

    返回 (black_full, black_edges)：
      black_full  —— 整块印刷黑格（外扩 pattern_margin_px），默认模式用它排除印刷图案；
      black_edges —— 印刷图案的黑白边界带，参考模式用它压掉对齐误差噪声，
                     但保留黑格内部，使打穿黑格的孔洞仍能被差分出来。
    """
    marker_px = max(int(round(marker_m * px_per_m)), 12)
    # 直接用目标像素尺寸渲染标签，避免缩放插值带来的格子边界错位
    marker = marker_image(dictionary, marker_id, marker_px)

    black = np.zeros((width, width), dtype=np.uint8)
    x0 = (width - marker_px) // 2
    y0 = (width - marker_px) // 2
    black[y0 : y0 + marker_px, x0 : x0 + marker_px] = (marker < 128).astype(np.uint8) * 255

    margin = max(pattern_margin_px, 0)
    kernel = np.ones((2 * margin + 1, 2 * margin + 1), np.uint8)
    dilated = cv2.dilate(black, kernel)
    eroded = cv2.erode(black, kernel)
    edges = cv2.bitwise_and(dilated, cv2.bitwise_not(eroded))
    return dilated, edges


# --------------------------------------------------------------------------------------
# 印记检测
# --------------------------------------------------------------------------------------

def detect_impacts(canvas, reference_canvas, args, pattern_black_full, pattern_black_edges,
                   width, marker_m, extent):
    """在标签坐标系俯视图 canvas 里找复写纸印记。

    reference_canvas 不为 None 时使用参考模式（与干净标签照片做差）。
    返回 hits：dict 列表（x_mm / y_mm / area_mm2 / circularity / cx_px / cy_px），
    坐标原点为标签中心，x 右 y 上，单位 mm。
    """
    span_mm = marker_m * extent * 1000.0
    mm_per_px = span_mm / width
    px_per_mm = 1.0 / mm_per_px

    gray = cv2.GaussianBlur(to_gray(canvas), (3, 3), 0)

    marker_px = marker_m * 1000.0 * px_per_mm  # 标签在俯视图里的边长（像素）
    search_half = marker_px / 2.0 + max(args.search_margin_mm, 0.0) * px_per_mm
    center = width / 2.0
    x0 = max(0, int(math.floor(center - search_half)))
    x1 = min(width, int(math.ceil(center + search_half)))
    y0, y1 = x0, x1  # 正方形画布

    search_mask = np.zeros((width, width), dtype=np.uint8)
    search_mask[y0:y1, x0:x1] = 255

    if reference_canvas is not None:
        # 参考模式：黑白边界带容易因对齐误差产生假斑，压掉边界带但保留黑格内部，
        # 这样打穿黑格的孔洞（差分明显）仍能检出。
        reference_gray = cv2.GaussianBlur(to_gray(reference_canvas), (3, 3), 0)
        difference = cv2.absdiff(gray, reference_gray)
        candidate = (difference > args.diff_threshold).astype(np.uint8) * 255
        pattern_mask = pattern_black_edges
    else:
        candidate = (gray < args.dark_threshold).astype(np.uint8) * 255
        kernel = np.ones((3, 3), np.uint8)
        candidate = cv2.morphologyEx(candidate, cv2.MORPH_OPEN, kernel)
        pattern_mask = pattern_black_full

    candidate = cv2.bitwise_and(candidate, search_mask)
    candidate = cv2.bitwise_and(candidate, cv2.bitwise_not(pattern_mask))

    min_area_px = args.min_area_mm2 * px_per_mm * px_per_mm
    max_area_px = args.max_area_mm2 * px_per_mm * px_per_mm
    min_side_px = args.min_diameter_mm * px_per_mm
    max_side_px = args.max_diameter_mm * px_per_mm

    contours, _ = cv2.findContours(candidate, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hits = []
    for contour in contours:
        area_px = cv2.contourArea(contour)
        if area_px < min_area_px or area_px > max_area_px:
            continue

        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        circularity = 4.0 * math.pi * area_px / (perimeter * perimeter)

        bx, by, bw, bh = cv2.boundingRect(contour)
        if bw < min_side_px or bh < min_side_px:
            continue
        if bw > max_side_px or bh > max_side_px:
            continue
        aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
        if aspect > args.max_aspect:
            continue
        if circularity < args.min_circularity:
            continue
        # 贴着搜索区边缘的残缺斑块不算
        if bx <= x0 + 1 or by <= y0 + 1 or bx + bw >= x1 - 1 or by + bh >= y1 - 1:
            continue

        moments = cv2.moments(contour)
        if abs(moments["m00"]) < 1e-9:
            continue
        cx = moments["m10"] / moments["m00"]
        cy = moments["m01"] / moments["m00"]
        if not (x0 < cx < x1 and y0 < cy < y1):
            continue

        hits.append(
            {
                "x_mm": float((cx / width - 0.5) * span_mm),
                "y_mm": float((0.5 - cy / width) * span_mm),
                "area_mm2": float(area_px * mm_per_px * mm_per_px),
                "circularity": float(circularity),
                "cx_px": float(cx),
                "cy_px": float(cy),
            }
        )

    hits.sort(key=lambda hit: (hit["x_mm"], hit["y_mm"]))
    return hits


def compute_stats(hits):
    if not hits:
        return {
            "count": 0,
            "mean_mm": [0.0, 0.0],
            "std_mm": [0.0, 0.0],
            "var_mm2": [0.0, 0.0],
            "cov_mm2": [[0.0, 0.0], [0.0, 0.0]],
            "corr": 0.0,
            "rms_radius_mm": 0.0,
            "mean_radius_mm": 0.0,
            "ellipse": {"major_mm": 0.0, "minor_mm": 0.0, "angle_deg": 0.0},
        }

    xs = np.array([hit["x_mm"] for hit in hits], dtype=np.float64)
    ys = np.array([hit["y_mm"] for hit in hits], dtype=np.float64)
    count = len(xs)
    mean_x = float(xs.mean())
    mean_y = float(ys.mean())

    if count > 1:
        var_x = float(xs.var(ddof=1))
        var_y = float(ys.var(ddof=1))
        cov_xy = float(np.cov(xs, ys, ddof=1)[0, 1])
    else:
        var_x = var_y = cov_xy = 0.0

    std_x = math.sqrt(max(var_x, 0.0))
    std_y = math.sqrt(max(var_y, 0.0))
    corr = cov_xy / (std_x * std_y) if std_x > 1e-9 and std_y > 1e-9 else 0.0

    radii = np.hypot(xs, ys)

    # 1σ 椭圆：协方差矩阵特征分解
    covariance = np.array([[var_x, cov_xy], [cov_xy, var_y]], dtype=np.float64)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    eigenvalues = np.clip(eigenvalues, 0.0, None)
    order = np.argsort(eigenvalues)[::-1]
    eigenvalues = eigenvalues[order]
    eigenvectors = eigenvectors[:, order]
    major = float(math.sqrt(eigenvalues[0]))
    minor = float(math.sqrt(eigenvalues[1]))
    angle_deg = math.degrees(
        math.atan2(float(eigenvectors[1, 0]), float(eigenvectors[0, 0]))
    )

    return {
        "count": count,
        "mean_mm": [mean_x, mean_y],
        "std_mm": [std_x, std_y],
        "var_mm2": [var_x, var_y],
        "cov_mm2": [[var_x, cov_xy], [cov_xy, var_y]],
        "corr": corr,
        "rms_radius_mm": float(np.sqrt(np.mean(radii * radii))),
        "mean_radius_mm": float(np.mean(radii)),
        "ellipse": {"major_mm": major, "minor_mm": minor, "angle_deg": angle_deg},
    }


# --------------------------------------------------------------------------------------
# 绘图与输出
# --------------------------------------------------------------------------------------

def draw_canonical(canvas, hits, stats, marker_m, extent, width):
    image = canvas.copy()
    span_mm = marker_m * extent * 1000.0
    mm_per_px = span_mm / width

    def to_px(x_mm, y_mm):
        return (
            int(round((x_mm / span_mm + 0.5) * width)),
            int(round((0.5 - y_mm / span_mm) * width)),
        )

    marker_half_mm = marker_m * 1000.0 / 2.0
    cv2.rectangle(
        image,
        to_px(-marker_half_mm, +marker_half_mm),
        to_px(+marker_half_mm, -marker_half_mm),
        (80, 80, 255),
        1,
    )

    for index, hit in enumerate(hits):
        center = to_px(hit["x_mm"], hit["y_mm"])
        cv2.circle(image, center, 6, (0, 255, 0), 1)
        cv2.putText(
            image,
            str(index + 1),
            (center[0] + 8, center[1] - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )

    if hits:
        mean_px = to_px(stats["mean_mm"][0], stats["mean_mm"][1])
        cv2.drawMarker(image, mean_px, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)

        ellipse = stats["ellipse"]
        axes = (
            max(1, int(round(ellipse["major_mm"] / mm_per_px))),
            max(1, int(round(ellipse["minor_mm"] / mm_per_px))),
        )
        cv2.ellipse(
            image,
            mean_px,
            axes,
            -ellipse["angle_deg"],
            0,
            360,
            (255, 200, 0),
            1,
        )

    lines = [
        f"N={stats['count']}",
        f"mean=({stats['mean_mm'][0]:+.1f},{stats['mean_mm'][1]:+.1f}) mm",
        f"std=({stats['std_mm'][0]:.1f},{stats['std_mm'][1]:.1f}) mm",
    ]
    for row, text in enumerate(lines):
        cv2.putText(
            image,
            text,
            (6, 18 + row * 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return image


def draw_original(original, hits, homography):
    image = to_bgr(original).copy()
    if not hits:
        return image
    points = np.array([[[hit["cx_px"], hit["cy_px"]]] for hit in hits], dtype=np.float32)
    mapped = cv2.perspectiveTransform(points, np.linalg.inv(homography)).reshape(-1, 2)
    for index, point in enumerate(mapped):
        center = (int(round(point[0])), int(round(point[1])))
        cv2.circle(image, center, 8, (0, 255, 0), 2)
        cv2.putText(
            image,
            str(index + 1),
            (center[0] + 10, center[1] - 6),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )
    return image


def print_report(stats, hits, marker_size):
    count = stats["count"]
    frame_desc = (
        "纸面坐标系：x 右 / y 上 / 原点=纸面中心 / 单位 mm"
        if stats.get("mode") == "dots"
        else "标签坐标系：x 右 / y 上 / 原点=标签中心 / 单位 mm"
    )
    paper_desc = ""
    if stats.get("mode") == "dots" and stats.get("paper_size_mm"):
        paper_desc = f"纸面 {stats['paper_size_mm'][0]:.0f}x{stats['paper_size_mm'][1]:.0f} mm；"
    print()
    print("=" * 72)
    print(
        f"复写纸印记统计：命中 {count} 处（{paper_desc}"
        f"标签尺寸 {marker_size * 100:.1f} cm；{frame_desc}）"
    )
    print("-" * 72)
    if count == 0:
        print("没有检测到印记。请检查：")
        print("  - 标签是否被正确识别（画面里应能看到完整标签）")
        print("  - --marker-size 是否填对（黑边实测边长，米）")
        print("  - --dark-threshold 是否合适（印记比纸白暗；可先用参考图核对）")
        print("  - 印记是否落在标签黑色格上（会被印刷图案掩膜排除）")
        print("=" * 72)
        return

    mean_x, mean_y = stats["mean_mm"]
    std_x, std_y = stats["std_mm"]
    var_x, var_y = stats["var_mm2"]
    cov_xy = stats["cov_mm2"][0][1]
    ellipse = stats["ellipse"]
    print(f"均值        mu_x  = {mean_x:+8.2f} mm     mu_y  = {mean_y:+8.2f} mm")
    print(f"标准差      s_x   = {std_x:8.2f} mm     s_y   = {std_y:8.2f} mm")
    print(f"方差        var_x = {var_x:8.2f} mm^2   var_y = {var_y:8.2f} mm^2")
    print(f"协方差      cov_xy = {cov_xy:+8.2f} mm^2    相关系数 rho = {stats['corr']:+.3f}")
    print(f"径向 RMS    sqrt(mean(x^2+y^2)) = {stats['rms_radius_mm']:.2f} mm")
    print(f"平均半径    mean(r) = {stats['mean_radius_mm']:.2f} mm")
    print(
        f"1σ 椭圆     长半轴 {ellipse['major_mm']:.2f} mm / "
        f"短半轴 {ellipse['minor_mm']:.2f} mm / "
        f"倾角 {ellipse['angle_deg']:+.1f}°（相对标签 x 轴，逆时针为正）"
    )
    print("-" * 72)
    print("逐发印记（序号  x_mm  y_mm  area_mm2  circularity）：")
    for index, hit in enumerate(hits):
        print(
            f"  {index + 1:2d}  {hit['x_mm']:+9.2f}  {hit['y_mm']:+9.2f}  "
            f"{hit['area_mm2']:8.2f}  {hit['circularity']:6.3f}"
        )
    print("=" * 72)


# --------------------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------------------

def locate_tag(image, args, dictionary, parameters, tag_id_hint=-1):
    """在图像里定位目标标签。

    先走 ArUco 检测；解不出 id（印记糊住了编码格子）且给了确定的 tag id 时，
    回退到「标签外框 + 理想图案打分」。返回 (tag_id, corners, used_fallback)。
    """
    gray = to_gray(image)
    corners, ids = detect_markers(gray, dictionary, parameters)
    center = (image.shape[1] / 2.0, image.shape[0] / 2.0)
    target = pick_target(corners, ids, args.tag_id, center)
    if target is not None:
        tag_id, corner = target
        return tag_id, corner, False

    if not args.fallback:
        return None
    if tag_id_hint < 0:
        # 不知道 id 就没法比对图案，回退不了
        return None

    result = find_tag_quad_fallback(gray, dictionary, tag_id_hint)
    if result is None or result["score"] < args.fallback_min_score:
        return None
    global _fallback_announced
    if not _fallback_announced:
        _fallback_announced = True
        print(
            f"  [回退] ArUco 解码失败，按标签外框定位成功"
            f"（图案一致度 {result['score'] * 100:.0f}%）。"
        )
    return tag_id_hint, result["corners"], True


def load_reference(args, dictionary, parameters):
    """读取并预处理参考图（干净标签 / 干净纸面），返回 (reference_image, corner) 或 None。"""
    if not args.reference:
        return None
    reference = cv2.imread(args.reference, cv2.IMREAD_COLOR)
    if reference is None:
        raise SystemExit(f"无法读取参考图: {args.reference}")
    reference = maybe_undistort(reference, args)
    if args.dots_only:
        corner = find_paper_quad(reference)
        if corner is None:
            raise SystemExit(
                f"点迹模式：参考图里没有找到纸面四边形（需要整张纸可见、背景有对比）: {args.reference}"
            )
        return reference, corner
    located = locate_tag(reference, args, dictionary, parameters)
    if located is None:
        raise SystemExit(f"参考图里没有找到标签 id={args.tag_id}: {args.reference}")
    _, corner, _ = located
    return reference, corner


def analyze(image, args, dictionary, parameters, reference):
    """对一张 BGR/mono 图像做完整分析，返回 dict。"""
    working = maybe_undistort(image, args)
    located = locate_tag(working, args, dictionary, parameters, args.tag_id)
    if located is None:
        raise RuntimeError(
            f"画面里没有找到标签 id={args.tag_id if args.tag_id >= 0 else '任意'}"
            f"（字典 {args.dictionary}）。"
        )
    tag_id, corner, _ = located

    canvas, homography, width = canonicalize(
        working, corner, args.marker_size, args.extent, args.px_per_m
    )

    reference_canvas = None
    if reference is not None:
        reference_image, reference_corner = reference
        reference_canvas, _, _ = canonicalize(
            reference_image, reference_corner, args.marker_size, args.extent, args.px_per_m
        )

    ideal_black_full, ideal_black_edges = build_ideal_black(
        dictionary,
        tag_id,
        args.marker_size,
        args.px_per_m,
        args.pattern_margin_px,
        width,
    )
    hits = detect_impacts(
        canvas,
        reference_canvas,
        args,
        ideal_black_full,
        ideal_black_edges,
        width,
        args.marker_size,
        args.extent,
    )
    stats = compute_stats(hits)
    stats["tag_id"] = tag_id
    stats["marker_size_m"] = args.marker_size

    return {
        "canvas": canvas,
        "homography": homography,
        "width": width,
        "hits": hits,
        "stats": stats,
        "original": working,
    }


def write_outputs(result, args, stem):
    stats = result["stats"]
    hits = result["hits"]
    if stats.get("mode") == "dots":
        annotated = draw_paper(
            result["canvas"],
            hits,
            stats,
            result.get("paper_w_mm", args.paper_width_mm),
            result.get("paper_h_mm", args.paper_height_mm),
            args.paper_px_per_mm,
        )
    else:
        annotated = draw_canonical(
            result["canvas"], hits, stats, args.marker_size, args.extent, result["width"]
        )

    output_path = args.output or f"{stem}_impact.jpg"
    cv2.imwrite(output_path, annotated)
    print(f"标注图（标签俯视图）: {output_path}")

    if args.output_orig:
        output_orig_path = args.output_orig
    elif args.output:
        output_orig_path = os.path.splitext(args.output)[0] + "_orig.jpg"
    else:
        output_orig_path = f"{stem}_impact_orig.jpg"
    cv2.imwrite(output_orig_path, draw_original(result["original"], hits, result["homography"]))
    print(f"标注图（原图视角）  : {output_orig_path}")

    if args.json:
        with open(args.json, "w", encoding="utf-8") as file:
            json.dump({"hits": hits, **stats}, file, ensure_ascii=False, indent=2)
        print(f"JSON 结果           : {args.json}")

    if args.csv:
        with open(args.csv, "w", encoding="utf-8") as file:
            file.write("index,x_mm,y_mm,area_mm2,circularity\n")
            for index, hit in enumerate(hits):
                file.write(
                    f"{index + 1},{hit['x_mm']:.4f},{hit['y_mm']:.4f},"
                    f"{hit['area_mm2']:.4f},{hit['circularity']:.4f}\n"
                )
        print(f"每发坐标 CSV       : {args.csv}")


def run_file_mode(args, dictionary, parameters):
    image = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit(f"无法读取图片: {args.image}")
    reference = load_reference(args, dictionary, parameters)
    if args.dots_only:
        try:
            result = analyze_dots_only(image, args, reference, full_frame_fallback=True)
        except RuntimeError as exc:
            raise SystemExit(str(exc)) from exc
    else:
        try:
            result = analyze(image, args, dictionary, parameters, reference)
        except RuntimeError as exc:
            # 照片里没有 ArUco 标签时，自动尝试「纸面点迹」模式（文件模式支持整幅即整张纸）。
            try:
                result = analyze_dots_only(image, args, reference, full_frame_fallback=True)
                print("没有找到 ArUco 标签，已切换到「纸面点迹」模式（用纸面建立坐标系）。")
            except RuntimeError as dots_exc:
                raise SystemExit(str(exc) + "\n" + str(dots_exc)) from exc
    print_report(result["stats"], result["hits"], args.marker_size)
    write_outputs(result, args, os.path.splitext(args.image)[0])


def run_ros_mode(args, dictionary, parameters):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    reference = load_reference(args, dictionary, parameters)

    class TagImpactNode(Node):
        def __init__(self):
            super().__init__("tag_impact_stats")
            self.frame_count = 0
            self.received_count = 0
            self.last_compressed_time = 0.0
            self.last_no_tag_log = 0.0
            self.dots_mode_announced = False
            self.annotated_pub = self.create_publisher(Image, "/tag_impact/annotated", 1)
            self.compressed_pub = self.create_publisher(
                CompressedImage, args.compressed_topic, best_effort
            )
            self.stats_pub = self.create_publisher(String, "/tag_impact/stats", 1)
            self.subscription = self.create_subscription(
                Image, args.topic, self.on_image, best_effort
            )
            self.get_logger().info(
                f"tag_impact_stats: {args.topic} -> /tag_impact/{{annotated,annotated/compressed,"
                f"stats}}"
            )

        def publish_camera_preview(self, image, msg, text=""):
            """没有可用统计时，把原始相机画面降采样后发到压缩话题（保持正常比例），可选提示文字。"""
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_compressed_time < 1.0 / max(args.compressed_fps, 1.0):
                return
            self.last_compressed_time = now
            if text and now - self.last_no_tag_log >= 2.0:
                self.last_no_tag_log = now
                print(f"{text}：请把标签/纸面对准相机（点迹模式需整张纸入镜、背景有对比）")

            preview = to_bgr(image)
            # 降采样一半保持正常比例（720x540 -> 360x270），只用于“看相机对准了没有”
            if preview.shape[1] > 400:
                preview = cv2.resize(
                    preview,
                    (preview.shape[1] // 2, preview.shape[0] // 2),
                    interpolation=cv2.INTER_AREA,
                )
            if text:
                cv2.putText(
                    preview,
                    text,
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2,
                    cv2.LINE_AA,
                )
            ok, encoded = cv2.imencode(
                ".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality]
            )
            if not ok:
                return
            compressed = CompressedImage()
            compressed.header.stamp = msg.header.stamp
            compressed.header.frame_id = "camera"
            compressed.format = "jpeg"
            compressed.data = encoded.tobytes()
            self.compressed_pub.publish(compressed)

        def on_image(self, msg):
            if msg.height <= 0 or msg.width <= 0:
                return
            if msg.encoding in ("bgr8", "rgb8"):
                image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            elif msg.encoding in ("mono8", "8UC1"):
                image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            else:
                return

            self.received_count += 1
            if args.max_frames and self.received_count >= args.max_frames:
                self.get_logger().info("达到 --max-frames，退出。")
                rclpy.shutdown()
                return

            mode = "tag"
            if args.dots_only:
                # 强制点迹模式（画面里没有 ArUco 图案，只有复写纸点迹）
                try:
                    result = analyze_dots_only(image.copy(), args, reference)
                except RuntimeError:
                    # 点迹模式（tag-var-live / launch 自动统计）：找不到纸面时显示原相机画面，不识别标签。
                    self.publish_camera_preview(image, msg, "no paper found")
                    return
                mode = "dots"
            else:
                try:
                    result = analyze(image.copy(), args, dictionary, parameters, reference)
                except RuntimeError:
                    # 视野里没有 ArUco 标签：先尝试“纸面点迹”模式（复写纸点迹场景），
                    # 失败再给 Foxglove 送一帧“相机画面 + 提示”。
                    try:
                        result = analyze_dots_only(image.copy(), args, reference)
                        mode = "dots"
                        if not self.dots_mode_announced:
                            self.dots_mode_announced = True
                            print("没有检测到 ArUco 标签，已切换到「纸面点迹」模式（用纸面四角建立坐标系）")
                    except RuntimeError:
                        self.publish_camera_preview(image, msg, "no tag / paper found")
                        return

            self.frame_count += 1
            stats = result["stats"]
            if args.once:
                # 一次性模式：打印完整报告（均值/方差/协方差/椭圆/逐发坐标）并保存标注图，然后退出。
                print_report(stats, result["hits"], args.marker_size)
                stem = os.path.splitext(args.image)[0] if args.image else "tag_impact_live"
                write_outputs(result, args, stem)
                self.get_logger().info("单帧结果已输出（--once），退出。")
                rclpy.shutdown()
                return

            if stats["count"] == 0:
                # 没有检测到点迹：保持输出原相机画面（方便对准/补拍），不发纸面俯视图。
                self.stats_pub.publish(String(data=json.dumps(stats, ensure_ascii=False)))
                self.publish_camera_preview(image, msg, "no dots detected")
                return
            if mode == "dots":
                annotated = draw_paper(
                    result["canvas"],
                    result["hits"],
                    stats,
                    result.get("paper_w_mm", args.paper_width_mm),
                    result.get("paper_h_mm", args.paper_height_mm),
                    args.paper_px_per_mm,
                )
            else:
                annotated = draw_canonical(
                    result["canvas"],
                    result["hits"],
                    stats,
                    args.marker_size,
                    args.extent,
                    result["width"],
                )

            frame_id = "paper" if mode == "dots" else "tag"
            out = Image()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = frame_id
            out.height = annotated.shape[0]
            out.width = annotated.shape[1]
            out.encoding = "bgr8"
            out.is_bigendian = 0
            out.step = annotated.shape[1] * 3
            out.data = annotated.tobytes()
            self.annotated_pub.publish(out)

            # 另发一路 JPEG 压缩图给 Foxglove 的 Image 面板（原始图像走 websocket 太占带宽）
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_compressed_time >= 1.0 / max(args.compressed_fps, 1.0):
                self.last_compressed_time = now
                ok, encoded = cv2.imencode(
                    ".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, args.jpeg_quality]
                )
                if ok:
                    compressed = CompressedImage()
                    compressed.header.stamp = msg.header.stamp
                    compressed.header.frame_id = frame_id
                    compressed.format = "jpeg"
                    compressed.data = encoded.tobytes()
                    self.compressed_pub.publish(compressed)

            self.stats_pub.publish(String(data=json.dumps(stats, ensure_ascii=False)))

            if self.frame_count % max(args.print_every, 1) == 0:
                ellipse = stats["ellipse"]
                mode_tag = "[纸面点迹] " if mode == "dots" else ""
                print(
                    f"{mode_tag}hits={stats['count']} "
                    f"mean=({stats['mean_mm'][0]:+.1f},{stats['mean_mm'][1]:+.1f})mm "
                    f"std=({stats['std_mm'][0]:.1f},{stats['std_mm'][1]:.1f})mm "
                    f"var=({stats['var_mm2'][0]:.0f},{stats['var_mm2'][1]:.0f})mm^2 "
                    f"ellipse=({ellipse['major_mm']:.1f},{ellipse['minor_mm']:.1f})mm@"
                    f"{ellipse['angle_deg']:+.0f}deg"
                )


    rclpy.init()
    node = TagImpactNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C（SIGINT）或 timeout/launch 停止（SIGTERM→ExternalShutdownException）都安静退出
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="复写纸印记（视觉标签弹着点）均值/方差统计",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "image_file",
        nargs="?",
        help="照片路径（文件模式，等价于 --image；推荐写法：tag-var 照片.jpg，或直接 --image 照片.jpg）",
    )
    parser.add_argument("--image", dest="image", help="标签照片路径（文件模式，等价于位置参数）")
    parser.add_argument("--topic", help="相机图像话题（ROS 实时模式，如 /camera/image_raw）")
    parser.add_argument("--reference", help="干净标签照片（参考模式：与它做差找印记）")
    parser.add_argument(
        "--marker-size",
        type=float,
        default=0.12,
        help="标签黑边实测边长（米），A4 打印 12cm 标签 = 0.12",
    )
    parser.add_argument("--dictionary", default="DICT_4X4_50", help="ArUco 字典名")
    parser.add_argument(
        "--tag-id", type=int, default=0, help="要分析的标签 id，-1 = 最近的标签"
    )
    parser.add_argument(
        "--extent",
        type=float,
        default=2.5,
        help="标签俯视图范围 = marker_size * extent（2.5 → 12cm 标签覆盖 30cm×30cm）",
    )
    parser.add_argument(
        "--px-per-m", type=float, default=2000.0, help="标签俯视图分辨率（像素/米）"
    )
    parser.add_argument(
        "--search-margin-mm",
        type=float,
        default=30.0,
        help="在标签四边外扩多少毫米内找印记",
    )
    parser.add_argument(
        "--dark-threshold",
        type=int,
        default=100,
        help="亮度阈值：低于该值的像素视为暗（印记/印刷黑格）",
    )
    parser.add_argument(
        "--diff-threshold", type=int, default=45, help="参考模式的帧差阈值（0-255）"
    )
    parser.add_argument("--min-area-mm2", type=float, default=4.0, help="印记最小面积（mm²）")
    parser.add_argument("--max-area-mm2", type=float, default=400.0, help="印记最大面积（mm²）")
    parser.add_argument(
        "--min-diameter-mm", type=float, default=1.5, help="印记外接框最小边长（mm）"
    )
    parser.add_argument(
        "--max-diameter-mm", type=float, default=25.0, help="印记外接框最大边长（mm）"
    )
    parser.add_argument(
        "--min-circularity", type=float, default=0.35, help="印记最小圆度（4πA/P²，0~1）"
    )
    parser.add_argument("--max-aspect", type=float, default=3.0, help="印记外接框最大长宽比")
    parser.add_argument(
        "--pattern-margin-px", type=int, default=2, help="印刷黑格掩膜外扩像素数"
    )
    parser.add_argument(
        "--no-fallback",
        dest="fallback",
        action="store_false",
        help="关闭「标签外框回退定位」（ArUco 解码失败时不再尝试按外框找标签）",
    )
    parser.add_argument(
        "--dots-only",
        action="store_true",
        help="点迹模式：画面里没有 ArUco 图案、只有复写纸点迹；用纸面四角建立坐标系",
    )
    parser.add_argument(
        "--paper-width-mm", type=float, default=210.0,
        help="点迹模式的纸面宽度（mm），A4 纵向 = 210",
    )
    parser.add_argument(
        "--paper-height-mm", type=float, default=297.0,
        help="点迹模式的纸面高度（mm），A4 纵向 = 297（横放时改成 297/210）",
    )
    parser.add_argument(
        "--paper-px-per-mm", type=float, default=4.0,
        help="点迹模式俯视图分辨率（像素/mm）",
    )
    parser.add_argument(
        "--paper-margin-mm", type=float, default=3.0,
        help="点迹模式统计时忽略纸面边缘多少毫米",
    )
    parser.add_argument(
        "--paper-corners", type=float, nargs=8,
        help="手动指定纸面四角（8 个数字：x1 y1 x2 y2 x3 y3 x4 y4，任意顺序）",
    )
    parser.add_argument(
        "--paper-orientation", choices=["auto", "portrait", "landscape"], default="auto",
        help="点迹模式纸面方向：auto=按照片自动判断（默认，避免画面被拉细长）；portrait/landscape=强制",
    )
    parser.add_argument(
        "--fallback-min-score",
        type=float,
        default=0.6,
        help="外框回退定位时，候选四角与理想图案的最低一致度（0~1）",
    )
    parser.add_argument(
        "--camera-matrix",
        type=float,
        nargs=9,
        help="相机内参 9 元素（可选；给了就先做去畸变再统计）",
    )
    parser.add_argument(
        "--distort-coeff", type=float, nargs="+", help="畸变系数（可选，通常 5 个）"
    )
    parser.add_argument(
        "--calibration-width",
        type=int,
        default=1440,
        help="内参对应的标定宽度（按当前图像宽高等比缩放内参）",
    )
    parser.add_argument(
        "--calibration-height", type=int, default=1080, help="内参对应的标定高度"
    )
    parser.add_argument("--output", help="标签俯视图标注图输出路径")
    parser.add_argument("--output-orig", help="原图视角标注图输出路径")
    parser.add_argument("--json", help="JSON 结果输出路径")
    parser.add_argument("--csv", help="每发坐标 CSV 输出路径")
    parser.add_argument(
        "--once",
        action="store_true",
        help="ROS 模式下取到第一帧带标签的画面后打印完整报告并退出"
        "（配合 --output/--json/--csv 保存标注图与数据）",
    )
    parser.add_argument(
        "--compressed-topic",
        default="/tag_impact/annotated/compressed",
        help="ROS 模式下压缩标注图（JPEG）话题，给 Foxglove 看",
    )
    parser.add_argument(
        "--compressed-fps", type=float, default=10.0, help="压缩标注图发送帧率"
    )
    parser.add_argument("--jpeg-quality", type=int, default=75, help="压缩标注图 JPEG 质量")
    parser.add_argument(
        "--print-every", type=int, default=30, help="ROS 模式下每 N 帧打印一次统计"
    )
    parser.add_argument(
        "--max-frames", type=int, default=0, help="ROS 模式下处理多少帧后退出（0 = 不退出）"
    )
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()

    # 位置参数优先：tag-var 照片.jpg 与 tag-var --image 照片.jpg 等价
    if args.image is None and args.image_file:
        args.image = args.image_file
    if args.image_file and args.image_file != args.image:
        parser.error("位置参数照片与 --image 不能同时给（二者等价）")
    if not args.image and not args.topic:
        parser.error("需要照片路径（文件模式）或 --topic（ROS 实时模式）之一")

    dictionary = make_dictionary(args.dictionary)
    parameters = make_detector_parameters()

    if args.image:
        run_file_mode(args, dictionary, parameters)
    else:
        run_ros_mode(args, dictionary, parameters)


if __name__ == "__main__":
    main()
