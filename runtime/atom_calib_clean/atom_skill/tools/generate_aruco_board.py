"""Generate a printable 1:1 scale 2x2 ArUco calibration board (default 90x90 mm).

Outputs:
  1. An A4 300-DPI sheet containing TWO identical 90x90 mm 2x2 ArUco boards
     (DICT_4X4_50, IDs 0,1,2,3; 40 mm markers, 10 mm separation), 15 mm quiet
     zones, dashed cut lines, coordinate axes indicators (+X right, +Y up),
     and a 100 mm physical scale verification bar.
  2. Optionally a tight single-board image for simulation / testing.

Usage:
  python -m atom_skill.tools.generate_aruco_board
  python -m atom_skill.tools.generate_aruco_board --marker-mm 40 --sep-mm 10 --out assets/aruco_board_2x2_90mm_A4.png
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
from typing import Sequence, Tuple

import cv2
import numpy as np


def _get_aruco_dict(dict_name: str):
    if not hasattr(cv2, "aruco"):
        raise RuntimeError("OpenCV aruco module is required (install opencv-contrib-python[-headless]).")
    dict_id = getattr(cv2.aruco, dict_name, None)
    if dict_id is None:
        raise ValueError(f"Unknown ArUco dictionary: {dict_name}")
    if hasattr(cv2.aruco, "getPredefinedDictionary"):
        return cv2.aruco.getPredefinedDictionary(dict_id)
    return cv2.aruco.Dictionary_get(dict_id)


def _draw_marker(aruco_dict, marker_id: int, side_px: int) -> np.ndarray:
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, int(marker_id), int(side_px))
    out = np.zeros((int(side_px), int(side_px)), dtype=np.uint8)
    cv2.aruco.drawMarker(aruco_dict, int(marker_id), int(side_px), out, 1)
    return out


def render_board_card(
    *,
    dict_name: str = "DICT_4X4_50",
    marker_ids: Sequence[int] = (0, 1, 2, 3),
    marker_mm: float = 40.0,
    sep_mm: float = 10.0,
    quiet_mm: float = 12.0,
    dpi: int = 300,
    draw_annotations: bool = True,
) -> Tuple[np.ndarray, float]:
    """Render a single 2x2 ArUco board card image at exact `dpi`.

    Layout (looking at the printed card):
      ID[0] (top-left)     ID[1] (top-right)
      ID[2] (bottom-left)  ID[3] (bottom-right)
    Board coordinate frame:
      Origin at the exact geometric center of the 2x2 outer square;
      +X points right, +Y points up, +Z points out of the paper toward the camera.

    Returns:
      (card_bgr, px_per_mm)
    """
    if len(marker_ids) != 4:
        raise ValueError("2x2 ArUco board requires exactly 4 marker IDs.")
    px_per_mm = dpi / 25.4
    board_mm = 2.0 * marker_mm + sep_mm
    card_mm = board_mm + 2.0 * quiet_mm

    card_px = int(round(card_mm * px_per_mm))
    marker_px = int(round(marker_mm * px_per_mm))
    sep_px = int(round(sep_mm * px_per_mm))
    quiet_px = int(round((card_px - (2 * marker_px + sep_px)) / 2.0))

    canvas = np.full((card_px, card_px, 3), 255, dtype=np.uint8)
    aruco_dict = _get_aruco_dict(dict_name)

    positions = [
        (quiet_px, quiet_px),                                     # ID[0]: top-left
        (quiet_px + marker_px + sep_px, quiet_px),                # ID[1]: top-right
        (quiet_px, quiet_px + marker_px + sep_px),                # ID[2]: bottom-left
        (quiet_px + marker_px + sep_px, quiet_px + marker_px + sep_px),  # ID[3]: bottom-right
    ]
    for mid, (x0, y0) in zip(marker_ids, positions):
        m_img = _draw_marker(aruco_dict, mid, marker_px)
        canvas[y0 : y0 + marker_px, x0 : x0 + marker_px] = cv2.cvtColor(m_img, cv2.COLOR_GRAY2BGR)

    if draw_annotations:
        # Subtle dashed cut border on outer edge of quiet zone
        step = max(8, int(round(3.0 * px_per_mm)))
        color_cut = (170, 170, 170)
        for p in range(0, card_px, step * 2):
            p2 = min(card_px - 1, p + step)
            cv2.line(canvas, (p, 1), (p2, 1), color_cut, 2)
            cv2.line(canvas, (p, card_px - 2), (p2, card_px - 2), color_cut, 2)
            cv2.line(canvas, (1, p), (1, p2), color_cut, 2)
            cv2.line(canvas, (card_px - 2, p), (card_px - 2, p2), color_cut, 2)

        # Tiny crosshair at exact board center (inside the white cross gap)
        cx = quiet_px + marker_px + sep_px // 2
        cy = quiet_px + marker_px + sep_px // 2
        arm = max(6, int(round(1.8 * px_per_mm)))
        cv2.line(canvas, (cx - arm, cy), (cx + arm, cy), (180, 180, 180), 2)
        cv2.line(canvas, (cx, cy - arm), (cx, cy + arm), (180, 180, 180), 2)

        # Compact label along bottom quiet margin (well clear of marker black borders)
        label = (
            f"ATOM-W 2x2 {dict_name} IDs={list(marker_ids)} "
            f"marker={marker_mm:.1f}mm gap={sep_mm:.1f}mm span={board_mm:.1f}mm"
        )
        font_scale = max(0.35, 0.045 * px_per_mm)
        cv2.putText(
            canvas,
            label,
            (quiet_px, card_px - max(8, int(round(2.5 * px_per_mm)))),
            cv2.FONT_HERSHEY_SIMPLEX,
            font_scale,
            (90, 90, 90),
            max(1, int(round(0.15 * px_per_mm))),
            cv2.LINE_AA,
        )

    return canvas, px_per_mm


def render_a4_sheet(
    *,
    dict_name: str = "DICT_4X4_50",
    marker_ids: Sequence[int] = (0, 1, 2, 3),
    marker_mm: float = 40.0,
    sep_mm: float = 10.0,
    quiet_mm: float = 12.0,
    dpi: int = 300,
) -> np.ndarray:
    """Render an A4 (210x297 mm) 1:1 printable sheet with 2 identical boards + 100 mm ruler."""
    px_per_mm = dpi / 25.4
    w_px = int(round(210.0 * px_per_mm))
    h_px = int(round(297.0 * px_per_mm))
    sheet = np.full((h_px, w_px, 3), 255, dtype=np.uint8)

    board_mm = 2.0 * marker_mm + sep_mm
    card, _ = render_board_card(
        dict_name=dict_name,
        marker_ids=marker_ids,
        marker_mm=marker_mm,
        sep_mm=sep_mm,
        quiet_mm=quiet_mm,
        dpi=dpi,
        draw_annotations=True,
    )
    ch, cw = card.shape[:2]

    # Header instructions
    margin_x = int(round(18.0 * px_per_mm))
    y_hdr = int(round(16.0 * px_per_mm))
    cv2.putText(
        sheet,
        "Dobot Atom-W Eye-to-Hand Calibration Board (Route A2 / A1)",
        (margin_x, y_hdr),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.15,
        (20, 20, 20),
        3,
        cv2.LINE_AA,
    )
    cv2.putText(
        sheet,
        f"PRINT AT 100% ACTUAL SIZE (NO SCALE / NO FIT-TO-PAGE) | DPI={dpi} | "
        f"Outer span={board_mm:.1f}mm, Marker={marker_mm:.1f}mm, Gap={sep_mm:.1f}mm",
        (margin_x, y_hdr + int(round(8.0 * px_per_mm))),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (60, 60, 60),
        2,
        cv2.LINE_AA,
    )

    # Place two cards vertically centered (top = primary, bottom = spare / other hand)
    x_card = (w_px - cw) // 2
    y_card1 = int(round(32.0 * px_per_mm))
    y_card2 = y_card1 + ch + int(round(12.0 * px_per_mm))
    sheet[y_card1 : y_card1 + ch, x_card : x_card + cw] = card
    if y_card2 + ch < h_px - int(round(32.0 * px_per_mm)):
        sheet[y_card2 : y_card2 + ch, x_card : x_card + cw] = card
        y_ruler = y_card2 + ch + int(round(12.0 * px_per_mm))
    else:
        y_ruler = y_card1 + ch + int(round(18.0 * px_per_mm))

    # 100 mm physical verification ruler bar
    ruler_len_px = int(round(100.0 * px_per_mm))
    rx0 = (w_px - ruler_len_px) // 2
    rx1 = rx0 + ruler_len_px
    cv2.line(sheet, (rx0, y_ruler), (rx1, y_ruler), (0, 0, 0), 4)
    for mm_tick in range(0, 101, 10):
        tx = rx0 + int(round(mm_tick * px_per_mm))
        tick_h = int(round((5.0 if mm_tick % 50 == 0 else 2.8) * px_per_mm))
        cv2.line(sheet, (tx, y_ruler - tick_h), (tx, y_ruler + tick_h), (0, 0, 0), 3)
        if mm_tick in (0, 50, 100):
            cv2.putText(
                sheet,
                f"{mm_tick} mm",
                (tx - int(round(6.0 * px_per_mm)), y_ruler + tick_h + int(round(5.5 * px_per_mm))),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 0, 0),
                2,
                cv2.LINE_AA,
            )
    cv2.putText(
        sheet,
        "Verify with ruler/caliper: 0-100 mm bar MUST equal 100.0 mm. Mount flat on rigid board!",
        (margin_x, min(h_px - int(round(6.0 * px_per_mm)), y_ruler + int(round(16.0 * px_per_mm)))),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (40, 40, 40),
        2,
        cv2.LINE_AA,
    )
    return sheet


def _save_png_with_dpi(path: Path, bgr: np.ndarray, dpi: int) -> None:
    """Save PNG and inject exact pHYs DPI metadata so Windows/macOS/Linux print 1:1."""
    import struct
    import zlib

    ok, buf = cv2.imencode(".png", bgr)
    if not ok:
        raise RuntimeError(f"Failed to encode PNG for {path}")
    raw = buf.tobytes()
    # Build PNG pHYs chunk: pixels per meter (unit=1)
    ppm = int(round(dpi / 0.0254))
    chunk_data = struct.pack(">IIB", ppm, ppm, 1)
    chunk_type = b"pHYs"
    crc = zlib.crc32(chunk_type + chunk_data) & 0xFFFFFFFF
    phys_chunk = struct.pack(">I", len(chunk_data)) + chunk_type + chunk_data + struct.pack(">I", crc)

    # Insert immediately after IHDR chunk (signature 8 bytes + IHDR len 4 + 'IHDR' 4 + 13 + crc 4 = 33 bytes)
    out = raw[:33] + phys_chunk + raw[33:]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(out)


def _pdf_escape(text: str) -> str:
    return text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


def write_vector_a4_pdf(
    out_path: Path,
    *,
    dict_name: str = "DICT_4X4_50",
    marker_ids: Sequence[int] = (0, 1, 2, 3),
    marker_mm: float = 40.0,
    sep_mm: float = 10.0,
    quiet_mm: float = 12.0,
) -> Path:
    """Write a pure-vector A4 (210x297 mm) PDF with exact millimeter geometry.

    Every ArUco cell, cut border, and X/Y calibration ruler is emitted in exact
    PostScript points (1 mm = 72 / 25.4 pt) with zero raster scaling ambiguity.
    """
    if len(marker_ids) not in (1, 4):
        raise ValueError("Pass exactly 1 marker ID (single marker) or 4 marker IDs (2x2 board).")

    pt = 72.0 / 25.4
    page_w_mm, page_h_mm = 210.0, 297.0
    is_single = len(marker_ids) == 1
    board_mm = marker_mm if is_single else 2.0 * marker_mm + sep_mm
    if board_mm + 2.0 * quiet_mm > 190.0:
        raise ValueError("Board size exceeds A4 printable width.")
    kind_cn = "Single ArUco" if is_single else "2x2 ArUco"

    # Exact placement on A4 (PDF origin is bottom-left)
    bx0 = 0.5 * (page_w_mm - board_mm)  # 60.0 mm for 90 mm board
    by0 = 135.0                          # bottom edge of 90 mm board -> y in [135, 225] mm

    # Inspect exact grid dimension of the chosen ArUco dictionary (e.g. 4x4 -> 6x6 with 1-cell border)
    aruco_dict = _get_aruco_dict(dict_name)
    grid_n = int(aruco_dict.markerSize) + 2  # 6 for DICT_4X4_*

    cmds: list[str] = []

    def rect_fill(x_mm: float, y_mm: float, w_mm: float, h_mm: float, gray: float) -> None:
        cmds.append(f"{gray:.3f} g {x_mm*pt:.4f} {y_mm*pt:.4f} {w_mm*pt:.4f} {h_mm*pt:.4f} re f")

    def line(x1: float, y1: float, x2: float, y2: float, lw_mm: float = 0.35, gray: float = 0.0, dash: str = "") -> None:
        cmds.append(f"q {gray:.3f} G {lw_mm*pt:.4f} w {dash} {x1*pt:.4f} {y1*pt:.4f} m {x2*pt:.4f} {y2*pt:.4f} l S Q")

    def text(x_mm: float, y_mm: float, s: str, size_pt: float = 10.0, bold: bool = False, gray: float = 0.0) -> None:
        font = "/F2" if bold else "/F1"
        cmds.append(f"BT {gray:.3f} g {font} {size_pt:.2f} Tf {x_mm*pt:.4f} {y_mm*pt:.4f} Td ({_pdf_escape(s)}) Tj ET")

    # Header instructions
    id_text = f"ID={marker_ids[0]}" if is_single else f"IDs={list(marker_ids)} (TL, TR, BL, BR)"
    text(18.0, 276.0, f"Dobot Atom-W {kind_cn} Calibration Board ({board_mm:.1f} x {board_mm:.1f} mm)", 15.0, bold=True, gray=0.05)
    text(18.0, 267.5, "PRINT SETTING: 100% / ACTUAL SIZE  (DISABLE Fit-to-Page / Shrink-to-Margins)  |  Paper: A4 (210 x 297 mm)", 9.5, bold=True, gray=0.15)
    text(18.0, 260.5, f"Spec: {dict_name}  {id_text}  |  Marker={marker_mm:.1f} mm" + ("" if is_single else f"  |  Gap={sep_mm:.1f} mm") + f"  |  Outer Span={board_mm:.1f} mm", 9.0, gray=0.25)

    # Dashed cut box around quiet zone
    qx0, qy0 = bx0 - quiet_mm, by0 - quiet_mm
    qw = board_mm + 2.0 * quiet_mm
    cmds.append(f"q 0.55 G {0.30*pt:.4f} w [6 4] 0 d {qx0*pt:.4f} {qy0*pt:.4f} {qw*pt:.4f} {qw*pt:.4f} re S Q")

    # Draw the 4 ArUco markers as exact vector cells:
    # Solid black marker_mm x marker_mm outer square + exact white interior cells (zero border seam!)
    marker_origins = (
        [(bx0, by0)]
        if is_single
        else [
            (bx0, by0 + marker_mm + sep_mm),                       # ID[0]: top-left
            (bx0 + marker_mm + sep_mm, by0 + marker_mm + sep_mm),  # ID[1]: top-right
            (bx0, by0),                                             # ID[2]: bottom-left
            (bx0 + marker_mm + sep_mm, by0),                       # ID[3]: bottom-right
        ]
    )
    cell_mm = marker_mm / float(grid_n)
    for mid, (mx0, my0) in zip(marker_ids, marker_origins):
        grid_img = _draw_marker(aruco_dict, mid, grid_n)
        # Solid black outer square guarantees razor-sharp exact marker_mm x marker_mm perimeter
        rect_fill(mx0, my0, marker_mm, marker_mm, 0.0)
        for row in range(grid_n):
            for col in range(grid_n):
                if int(grid_img[row, col]) > 127:
                    # row 0 is top of marker -> PDF y = my0 + (grid_n - 1 - row) * cell_mm
                    cx = mx0 + col * cell_mm
                    cy = my0 + (grid_n - 1 - row) * cell_mm
                    rect_fill(cx, cy, cell_mm, cell_mm, 1.0)

    # Tiny center crosshair (inside white cross gap for 2x2; just outside bottom-right corner for single)
    cx_b = bx0 + 0.5 * board_mm
    cy_b = by0 + 0.5 * board_mm
    if is_single:
        cx_b, cy_b = bx0 + board_mm + 2.5, by0 - 2.5
    line(cx_b - 2.0, cy_b, cx_b + 2.0, cy_b, lw_mm=0.20, gray=0.65)
    line(cx_b, cy_b - 2.0, cx_b, cy_b + 2.0, lw_mm=0.20, gray=0.65)

    # Compact spec label inside bottom quiet zone (comfortably inside dashed cut box)
    text(
        bx0 - 5.0,
        qy0 + 3.5,
        f"ATOM-W {kind_cn} {dict_name} {id_text}  marker={marker_mm:.1f}mm  span={board_mm:.1f}mm",
        6.5,
        gray=0.35,
    )

    # 100.0 mm horizontal verification ruler (X scale check)
    rx0, ry = 55.0, 96.0
    line(rx0, ry, rx0 + 100.0, ry, lw_mm=0.45, gray=0.0)
    for mm in range(0, 101, 10):
        th = 4.5 if mm % 50 == 0 else 2.5
        line(rx0 + mm, ry - th, rx0 + mm, ry + th, lw_mm=0.35, gray=0.0)
        if mm in (0, 50, 100):
            text(rx0 + mm - (3.0 if mm == 0 else 5.5), ry - 9.5, f"{mm} mm", 8.5, bold=True, gray=0.0)
    text(55.0, ry + 7.0, "X-Axis Scale Verification Bar: 0 to 100 mm MUST measure 100.0 mm", 8.5, gray=0.2)

    # 50.0 mm vertical verification ruler on the right (Y scale check)
    vx, vy0 = 180.0, 155.0
    line(vx, vy0, vx, vy0 + 50.0, lw_mm=0.45, gray=0.0)
    for mm in range(0, 51, 10):
        tw = 4.0 if mm % 50 == 0 else 2.2
        line(vx - tw, vy0 + mm, vx + tw, vy0 + mm, lw_mm=0.35, gray=0.0)
    text(vx - 5.0, vy0 - 6.0, "0 mm", 8.0, bold=True)
    text(vx - 6.5, vy0 + 53.0, "50 mm", 8.0, bold=True)
    text(vx - 8.0, vy0 + 58.0, "Y-Scale", 8.0, gray=0.25)

    # Footer practical reminders
    text(18.0, 68.0, "Post-Print Checklist (Route A2):", 10.0, bold=True, gray=0.1)
    text(18.0, 61.0, f"1. Measure the 100.0 mm X bar, 50.0 mm Y bar, and the {board_mm:.1f} mm outer black span of the {kind_cn} board.", 9.0, gray=0.2)
    text(18.0, 54.5, "2. If your printer scaled slightly (e.g. 99%), pass --marker-mm and --sep-mm measured by caliper to solve-handeye.", 9.0, gray=0.2)
    text(18.0, 48.0, "3. Cut along the dashed border (keep the white quiet margin!) and glue flat onto rigid cardboard / acrylic.", 9.0, gray=0.2)
    text(18.0, 41.5, "4. Tape rigidly to the back of the hand / wrist so it cannot flex or shift relative to wrist_yaw_Link.", 9.0, gray=0.2)

    stream_bytes = ("\n".join(cmds) + "\n").encode("latin-1")

    # Assemble minimal standards-compliant PDF 1.4
    objs: list[bytes] = [
        b"1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n",
        b"2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n",
        (
            f"3 0 obj\n<< /Type /Page /Parent 2 0 R "
            f"/MediaBox [0 0 {page_w_mm*pt:.4f} {page_h_mm*pt:.4f}] "
            f"/Resources << /Font << /F1 4 0 R /F2 5 0 R >> >> "
            f"/Contents 6 0 R >>\nendobj\n"
        ).encode("latin-1"),
        b"4 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>\nendobj\n",
        b"5 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold >>\nendobj\n",
        (
            f"6 0 obj\n<< /Length {len(stream_bytes)} >>\nstream\n".encode("latin-1")
            + stream_bytes
            + b"endstream\nendobj\n"
        ),
    ]

    buf = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
    offsets = [0]
    for obj in objs:
        offsets.append(len(buf))
        buf.extend(obj)
    xref_pos = len(buf)
    buf.extend(f"xref\n0 {len(objs) + 1}\n".encode("latin-1"))
    buf.extend(b"0000000000 65535 f \n")
    for off in offsets[1:]:
        buf.extend(f"{off:010d} 00000 n \n".encode("latin-1"))
    buf.extend(
        f"trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF\n".encode("latin-1")
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(bytes(buf))
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate 1:1 printable 2x2 ArUco calibration board (exact-mm vector PDF + optional PNG).")
    parser.add_argument("--dict", dest="dict_name", default="DICT_4X4_50", help="OpenCV ArUco dictionary name")
    parser.add_argument("--ids", type=int, nargs="+", default=[0, 1, 2, 3], help="1 ID (single marker) or 4 IDs (TL TR BL BR)")
    parser.add_argument("--marker-mm", type=float, default=40.0, help="Single marker side length in mm")
    parser.add_argument("--sep-mm", type=float, default=10.0, help="Gap between adjacent markers in mm")
    parser.add_argument("--quiet-mm", type=float, default=12.0, help="White quiet border width in mm")
    parser.add_argument("--dpi", type=int, default=300, help="PNG raster resolution in DPI (if --out ends with .png)")
    parser.add_argument(
        "--out",
        default="assets/aruco_board_2x2_90mm_A4.pdf",
        help="Output path (.pdf for exact-mm vector A4 PDF, or .png)",
    )
    args = parser.parse_args()

    out_path = Path(args.out)
    span = 2.0 * args.marker_mm + args.sep_mm if len(args.ids) == 4 else args.marker_mm
    kind = "single" if len(args.ids) == 1 else "2x2"
    if out_path.suffix.lower() == ".pdf":
        write_vector_a4_pdf(
            out_path,
            dict_name=args.dict_name,
            marker_ids=args.ids,
            marker_mm=args.marker_mm,
            sep_mm=args.sep_mm,
            quiet_mm=args.quiet_mm,
        )
        print(
            f"Saved 1:1 exact-mm VECTOR A4 PDF: {out_path.resolve()}\n"
            f"  Layout : {kind} {args.dict_name} IDs={args.ids}, marker={args.marker_mm:.1f}mm, "
            f"gap={args.sep_mm:.1f}mm, outer_span={span:.1f}mm, A4=210.0x297.0mm\n"
            f"  Size   : {os.path.getsize(out_path)/1024:.1f} KB"
        )
    else:
        if len(args.ids) != 4:
            raise SystemExit("PNG output only supports the 2x2 board (4 IDs); use .pdf for a single marker.")
        sheet = render_a4_sheet(
            dict_name=args.dict_name,
            marker_ids=args.ids,
            marker_mm=args.marker_mm,
            sep_mm=args.sep_mm,
            quiet_mm=args.quiet_mm,
            dpi=args.dpi,
        )
        _save_png_with_dpi(out_path, sheet, args.dpi)
        print(
            f"Saved 1:1 printable A4 PNG: {out_path.resolve()}\n"
            f"  Layout : 2x2 {args.dict_name} IDs={args.ids}, marker={args.marker_mm:.1f}mm, "
            f"gap={args.sep_mm:.1f}mm, outer_span={span:.1f}mm, DPI={args.dpi}\n"
            f"  Size   : {sheet.shape[1]}x{sheet.shape[0]} px ({os.path.getsize(out_path)/1024:.1f} KB)"
        )


if __name__ == "__main__":
    main()
