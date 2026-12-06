"""
Self-Contained Single-Sheet ISO A1 Master Assembly Blueprint & AutoCAD 2027-Safe
1:1 mm DXF Generator for the Topcon AIT-350W Adjustable Instrument Table.

No external local module imports required. Consolidates all verified geometry,
16-item BOM (51.30 kg), orthographic assembly, 30-deg exploded isometric view,
Section A-A column internal drive, mechanical sections, electrical/PE schematic,
assembly sequence, and ISO A1 Title Block onto ONE sheet.

Outputs:
  - AIT-350W_Master_Assembly_OneSheet.pdf (True Vector ISO A1 841 x 594 mm)
  - AIT-350W_Master_Assembly_OneSheet.png (200 DPI)
  - cad/AIT-350W_Master_Assembly_OneSheet.dxf (Pure native R2010 primitives, AutoCAD-safe)
"""

from __future__ import annotations
import os
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional, Sequence
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Circle, FancyArrowPatch

import ezdxf
from ezdxf import units
from ezdxf.enums import TextEntityAlignment

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAD_DIR = os.path.join(BASE_DIR, "cad")

# ===========================================================================
# 1. VERIFIED SINGLE-SOURCE GEOMETRY & MASTER BOM
# ===========================================================================
GLOBAL_SPECS = {
    "width_mm": 1499.0,             # 59.0 in [OFFICIAL]
    "depth_mm": 686.0,              # 27.0 in [OFFICIAL]
    "height_min_mm": 584.0,         # 23.0 in [OFFICIAL]
    "height_max_mm": 1244.0,        # 584 + 660 (manual lists 49.0 in / 1245 mm) [OFFICIAL]
    "height_nom_mm": 737.0,         # 29.0 in [OFFICIAL]
    "stroke_mm": 660.0,             # 26.0 in [OFFICIAL]
    "load_capacity_kg": 136.0,      # 300 lbs [OFFICIAL]
    "net_weight_kg": 51.30,         # 113 lbs [OFFICIAL]
}

STACK_UP = {
    "glide_pad_h": 18.0,
    "foot_seat_h": 32.0,
    "foot_boss_h": 46.0,
    "column_l_min": 486.0,
    "column_stroke": 660.0,
    "bracket_stack_h": 16.0,
    "tabletop_t": 32.0,
}

Z_COL_BOT = STACK_UP["glide_pad_h"] + STACK_UP["foot_seat_h"]            # 50.0
Z_TOP_SURF_MIN = (
    STACK_UP["glide_pad_h"]
    + STACK_UP["foot_seat_h"]
    + STACK_UP["column_l_min"]
    + STACK_UP["bracket_stack_h"]
    + STACK_UP["tabletop_t"]
)                                                                        # 584.0
Z_TOP_SURF_NOM = GLOBAL_SPECS["height_nom_mm"]                           # 737.0
Z_TOP_SURF_MAX = Z_TOP_SURF_MIN + STACK_UP["column_stroke"]              # 1244.0
assert abs(Z_TOP_SURF_MIN - 584.0) < 1e-6

COL_X = 570.0
COL_Y = 40.0
COL_SPAN = 2.0 * COL_X               # 1140.0
CLEAR_WHEELCHAIR_W = COL_SPAN - 70.0 # 1070.0


class TabletopSpec:
    W = 1499.0
    D = 686.0
    HALF_W = W / 2.0                # 749.5
    Y_FRONT_APEX = -343.0
    Y_REAR_APEX = 243.0
    T = 32.0
    R_FRONT = 2800.0
    Y_CF = R_FRONT + Y_FRONT_APEX   # 2457.0
    R_CORNER = 120.0
    CX = HALF_W - R_CORNER          # 629.5
    CF_Y = Y_CF - math.sqrt((R_FRONT - R_CORNER) ** 2 - CX ** 2)
    ANG_F = math.atan2(CX, Y_CF - CF_Y)
    TF_X = R_FRONT * math.sin(ANG_F)
    TF_Y = Y_CF - R_FRONT * math.cos(ANG_F)

    CR_Y = 343.0 - R_CORNER         # 223.0
    _dy = Y_REAR_APEX - CR_Y        # 20.0
    R_REAR = (CX ** 2 + _dy ** 2 - R_CORNER ** 2) / (2.0 * (R_CORNER - _dy))
    Y_CR = Y_REAR_APEX + R_REAR
    ANG_R = math.atan2(CX, Y_CR - CR_Y)
    TR_X = R_REAR * math.sin(ANG_R)
    TR_Y = Y_CR - R_REAR * math.cos(ANG_R)

    M8_INSERT_Y = (-170.0, 250.0)
    HANDSET_MOUNT_X = (-62.0, 62.0)
    HANDSET_MOUNT_Y = -320.0
    CBOX_MOUNT_X = (-118.0, 118.0)
    CBOX_MOUNT_Y = (-128.0, -37.0)
    PSTRIP_MOUNT_X = (-145.0, 145.0)
    PSTRIP_MOUNT_Y = 166.0

    @classmethod
    def contour_points(cls, n_arc: int = 120, n_corner: int = 36) -> List[Tuple[float, float]]:
        pts: List[Tuple[float, float]] = []
        for i in range(n_arc + 1):
            a = -cls.ANG_F + 2.0 * cls.ANG_F * i / n_arc
            pts.append((cls.R_FRONT * math.sin(a), cls.Y_CF - cls.R_FRONT * math.cos(a)))
        a_start = math.atan2(cls.TF_Y - cls.CF_Y, cls.TF_X - cls.CX)
        for i in range(1, n_corner + 1):
            a = a_start + (0.0 - a_start) * i / n_corner
            pts.append((cls.CX + cls.R_CORNER * math.cos(a), cls.CF_Y + cls.R_CORNER * math.sin(a)))
        pts.append((cls.HALF_W, cls.CR_Y))
        a_end = math.atan2(cls.TR_Y - cls.CR_Y, cls.TR_X - cls.CX)
        for i in range(1, n_corner + 1):
            a = a_end * i / n_corner
            pts.append((cls.CX + cls.R_CORNER * math.cos(a), cls.CR_Y + cls.R_CORNER * math.sin(a)))
        for i in range(1, n_arc + 1):
            a = cls.ANG_R - 2.0 * cls.ANG_R * i / n_arc
            pts.append((cls.R_REAR * math.sin(a), cls.Y_CR - cls.R_REAR * math.cos(a)))
        a_start = math.atan2(cls.TR_Y - cls.CR_Y, -cls.TR_X + cls.CX)
        for i in range(1, n_corner + 1):
            a = a_start + (math.pi - a_start) * i / n_corner
            pts.append((-cls.CX + cls.R_CORNER * math.cos(a), cls.CR_Y + cls.R_CORNER * math.sin(a)))
        pts.append((-cls.HALF_W, cls.CF_Y))
        a_end_neg = math.atan2(cls.TF_Y - cls.CF_Y, -cls.TF_X + cls.CX)
        for i in range(1, n_corner + 1):
            a = -math.pi + (a_end_neg + math.pi) * i / n_corner
            pts.append((-cls.CX + cls.R_CORNER * math.cos(a), cls.CF_Y + cls.R_CORNER * math.sin(a)))
        return pts


class BeamSpec:
    L_CLEAR = 1020.0


class FootSpec:
    Y_MIN = -310.0
    Y_MAX = 330.0
    W_CENTER = 92.0
    TIP_R = 33.0
    H_BOSS = 46.0
    H_TIP = 22.0
    GLIDE_Y = (-275.0, 295.0)


@dataclass(frozen=True)
class BOMItem:
    item: int
    name: str
    qty: int
    material: str
    key_dims: str
    total_mass_kg: float


BOM_ITEMS: List[BOMItem] = [
    BOMItem(1, "Curved 3-Instrument Tabletop", 1, "Laminated Birch/MDF Core", "1499 x 686 x 32 mm, R2800/R1911.4/R120", 16.40),
    BOMItem(2, "Table Plate Mounting Bracket (L/R)", 2, "S235JR Steel, Black Powder", "500 x 160 x 40 mm, t=4.0+12 pad", 4.20),
    BOMItem(3, "Longitudinal Stiffener & Cable Beam", 1, "S235JR Steel U-Channel", "1140 x 120 x 42 mm, t=2.5 mm", 4.50),
    BOMItem(4, "Protective PVC Edge Bumper Trim", 1, "Medical Soft PVC (Grey)", "32 x 6 mm Profile, L~3980 mm", 0.45),
    BOMItem(5, "3-Stage Motorized Lifting Column", 2, "Al 6063-T6 + Steel Spindle", "90x70, L=486..1146 mm (S=660 mm)", 18.40),
    BOMItem(6, "Tapered Cast Foot Base (L/R)", 2, "Die-Cast Al ADC12, Dark Grey", "640 x 92->66 x 46->22 mm", 4.40),
    BOMItem(7, "Adjustable Leveling Glide Pad", 4, "Steel M10x25 + Rubber Pad", "Dia 56 x 18 mm (Opt. Dia 60 Caster)", 0.40),
    BOMItem(8, "Electronic Control Box (Anti-Collision)", 1, "UL94 V-0 ABS + SMPS PCB", "260 x 115 x 48 mm (120/230 VAC)", 1.10),
    BOMItem(9, "Digital Memory Handset (4-Pos)", 1, "Black ABS + LED Display", "155 x 46 x 22 mm (Up/Dn/S/1-4)", 0.25),
    BOMItem(10, "Integrated Medical Power Strip", 1, "Al/ABS 4-6 Outlets + 15A", "320 x 62 x 38 mm, 3.0m Cord", 0.65),
    BOMItem(11, "Cable Routing P-Clamps", 6, "Nylon 66 UV-Stabilized", "Dia 12 mm Saddle Clamp", 0.05),
    BOMItem(12, "PE Protective Grounding Harness", 1, "16 AWG Cu + M5 Ring Lugs", "Green/Yellow Dual-Bracket Loop", 0.10),
    BOMItem(13, "M8x20 SHCS + M8 Lock Washer", 8, "Grade 8.8 Zinc Steel", "ISO 4762 M8x20 + DIN 127B", 0.15),
    BOMItem(14, "M6x20 SHCS (Bracket-to-Column)", 8, "Grade 8.8 Zinc Steel", "ISO 4762 M6x20 (Hex 5 mm)", 0.06),
    BOMItem(15, "M6x40 SHCS (Foot-to-Column)", 8, "Grade 8.8 Zinc Steel", "ISO 4762 M6x40 (Hex 5 mm)", 0.10),
    BOMItem(16, "Secondary Fastener & Screw Kit", 1, "Grade 8.8 / Zinc Wood Screws", "8x M8x16, 8x M4x16, 2x M5x10", 0.09),
]
assert abs(sum(b.total_mass_kg for b in BOM_ITEMS) - 51.30) < 1e-6


def foot_contour_points() -> List[Tuple[float, float]]:
    r_tip = FootSpec.TIP_R
    yf_c = FootSpec.Y_MIN + r_tip
    yr_c = FootSpec.Y_MAX - r_tip
    hb = FootSpec.W_CENTER / 2.0
    yb0, yb1 = COL_Y - 55.0, COL_Y + 55.0
    pts = []
    for a in np.linspace(-math.pi, 0.0, 21):
        pts.append((r_tip * math.cos(a), yf_c + r_tip * math.sin(a)))
    pts.append((hb, yb0))
    pts.append((hb, yb1))
    for a in np.linspace(0.0, math.pi, 21):
        pts.append((r_tip * math.cos(a), yr_c + r_tip * math.sin(a)))
    pts.append((-hb, yb1))
    pts.append((-hb, yb0))
    return pts


def foot_side_profile() -> List[Tuple[float, float]]:
    y0, y1 = FootSpec.Y_MIN, FootSpec.Y_MAX
    hb, ht = FootSpec.H_BOSS, FootSpec.H_TIP
    return [
        (y0, 0.0), (y1, 0.0),
        (y1, ht * 0.65), (y1 - 12.0, ht),
        (COL_Y + 60.0, hb), (COL_Y - 60.0, hb),
        (y0 + 12.0, ht), (y0, ht * 0.65),
    ]


# ===========================================================================
# 2. CAD GRAPHICS PRIMITIVES & ISO A1 FRAME
# ===========================================================================
C_PAPER = "#FFFFFF"
C_BORDER = "#0F172A"
C_OUTLINE = "#111827"
C_THIN = "#374151"
C_HIDDEN = "#4B5563"
C_CENTER = "#DC2626"
C_PHANTOM = "#64748B"
C_DIM = "#1D4ED8"
C_CALLOUT = "#B91C1C"
C_BALLOON_BG = "#FEF2F2"
C_ADA_FILL = "#DCFCE7"
C_ADA_EDGE = "#15803D"

LS_HIDDEN = (0, (4.0, 2.5))
LS_CENTER = (0, (7.0, 2.0, 1.5, 2.0))
LS_PHANTOM = (0, (7.0, 1.8, 1.5, 1.8, 1.5, 1.8))

A1_W = 841.0
A1_H = 594.0
A1_MARGIN = 15.0


class ViewPort:
    def __init__(self, ax, ox: float, oy: float, scale: float):
        self.ax, self.ox, self.oy, self.scale = ax, ox, oy, scale

    def pt(self, x: float, y: float) -> Tuple[float, float]:
        return self.ox + x * self.scale, self.oy + y * self.scale

    def pts(self, arr: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
        return [(self.ox + x * self.scale, self.oy + y * self.scale) for x, y in arr]

    def line(self, x1, y1, x2, y2, color=C_OUTLINE, lw=1.2, ls="-", zorder=5):
        p1, p2 = self.pt(x1, y1), self.pt(x2, y2)
        self.ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=color, lw=lw, ls=ls, zorder=zorder, solid_capstyle="round")

    def centerline(self, x1, y1, x2, y2, lw=0.6, zorder=4):
        self.line(x1, y1, x2, y2, color=C_CENTER, lw=lw, ls=LS_CENTER, zorder=zorder)

    def poly(self, arr, closed=True, facecolor="none", edgecolor=C_OUTLINE, lw=1.2, ls="-", alpha=1.0, hatch=None, zorder=5):
        patch = Polygon(self.pts(arr), closed=closed, facecolor=facecolor, edgecolor=edgecolor,
                        lw=lw, ls=ls, alpha=alpha, hatch=hatch, zorder=zorder)
        self.ax.add_patch(patch)
        return patch

    def rect(self, x0, y0, w, h, facecolor="none", edgecolor=C_OUTLINE, lw=1.2, ls="-", alpha=1.0, hatch=None, zorder=5):
        sx, sy = self.pt(x0, y0)
        patch = Rectangle((sx, sy), w * self.scale, h * self.scale, facecolor=facecolor,
                          edgecolor=edgecolor, lw=lw, ls=ls, alpha=alpha, hatch=hatch, zorder=zorder)
        self.ax.add_patch(patch)
        return patch

    def circle(self, cx, cy, r, facecolor="none", edgecolor=C_OUTLINE, lw=1.0, ls="-", zorder=6):
        sx, sy = self.pt(cx, cy)
        patch = Circle((sx, sy), r * self.scale, facecolor=facecolor, edgecolor=edgecolor, lw=lw, ls=ls, zorder=zorder)
        self.ax.add_patch(patch)
        return patch

    def _arrow(self, sx1, sy1, sx2, sy2, color=C_DIM, lw=0.7, double=True, zorder=15):
        arr = FancyArrowPatch((sx1, sy1), (sx2, sy2), arrowstyle="<|-|>" if double else "-|>",
                              mutation_scale=8.0, color=color, lw=lw, shrinkA=0.0, shrinkB=0.0, zorder=zorder)
        self.ax.add_patch(arr)

    def dim_h(self, x1, x2, y_ref1, sheet_offset, text=None, y_ref2=None, fontsize=7.0):
        if y_ref2 is None:
            y_ref2 = y_ref1
        sx1, sy1 = self.pt(x1, y_ref1)
        sx2, sy2 = self.pt(x2, y_ref2)
        y_dim = max(sy1, sy2) + sheet_offset if sheet_offset >= 0 else min(sy1, sy2) + sheet_offset
        sgn = 1.0 if sheet_offset >= 0 else -1.0
        self.ax.plot([sx1, sx1], [sy1 + 1.4 * sgn, y_dim + 2.2 * sgn], color=C_DIM, lw=0.55, zorder=14)
        self.ax.plot([sx2, sx2], [sy2 + 1.4 * sgn, y_dim + 2.2 * sgn], color=C_DIM, lw=0.55, zorder=14)
        self._arrow(sx1, y_dim, sx2, y_dim, color=C_DIM, lw=0.7, double=True, zorder=15)
        lbl = text if text is not None else f"{abs(x2 - x1):.0f}"
        self.ax.text(0.5 * (sx1 + sx2), y_dim, lbl, ha="center", va="center", fontsize=fontsize,
                     color=C_DIM, fontweight="bold", zorder=16,
                     bbox=dict(boxstyle="square,pad=0.15", facecolor=C_PAPER, edgecolor="none"))

    def dim_v(self, y1, y2, x_ref1, sheet_offset, text=None, x_ref2=None, fontsize=7.0):
        if x_ref2 is None:
            x_ref2 = x_ref1
        sx1, sy1 = self.pt(x_ref1, y1)
        sx2, sy2 = self.pt(x_ref2, y2)
        x_dim = max(sx1, sx2) + sheet_offset if sheet_offset >= 0 else min(sx1, sx2) + sheet_offset
        sgn = 1.0 if sheet_offset >= 0 else -1.0
        self.ax.plot([sx1 + 1.4 * sgn, x_dim + 2.2 * sgn], [sy1, sy1], color=C_DIM, lw=0.55, zorder=14)
        self.ax.plot([sx2 + 1.4 * sgn, x_dim + 2.2 * sgn], [sy2, sy2], color=C_DIM, lw=0.55, zorder=14)
        self._arrow(x_dim, sy1, x_dim, sy2, color=C_DIM, lw=0.7, double=True, zorder=15)
        lbl = text if text is not None else f"{abs(y2 - y1):.0f}"
        self.ax.text(x_dim, 0.5 * (sy1 + sy2), lbl, ha="center", va="center", fontsize=fontsize, rotation=90,
                     color=C_DIM, fontweight="bold", zorder=16,
                     bbox=dict(boxstyle="square,pad=0.15", facecolor=C_PAPER, edgecolor="none"))

    def leader(self, x_tgt, y_tgt, sx_lbl, sy_lbl, text, ha="left", color=C_DIM, fontsize=6.0):
        tx, ty = self.pt(x_tgt, y_tgt)
        shelf = 6.0 if ha == "left" else -6.0
        self._arrow(sx_lbl, sy_lbl, tx, ty, color=color, lw=0.65, double=False, zorder=16)
        self.ax.plot([sx_lbl, sx_lbl + shelf], [sy_lbl, sy_lbl], color=color, lw=0.65, zorder=16)
        tx_off = 1.4 if ha == "left" else -1.4
        self.ax.text(sx_lbl + shelf + tx_off, sy_lbl, text, ha=ha, va="center",
                     fontsize=fontsize, color=color, fontweight="bold", zorder=17,
                     bbox=dict(boxstyle="square,pad=0.14", facecolor=C_PAPER, edgecolor="none"))

    def balloon(self, x_tgt, y_tgt, sx_lbl, sy_lbl, item_no: int, radius: float = 4.0):
        tx, ty = self.pt(x_tgt, y_tgt)
        self.ax.add_patch(Circle((tx, ty), 0.9, facecolor=C_CALLOUT, edgecolor=C_CALLOUT, zorder=18))
        self.ax.plot([tx, sx_lbl], [ty, sy_lbl], color=C_CALLOUT, lw=0.75, zorder=17)
        self.ax.add_patch(Circle((sx_lbl, sy_lbl), radius, facecolor=C_BALLOON_BG, edgecolor=C_CALLOUT, lw=1.05, zorder=18))
        self.ax.text(sx_lbl, sy_lbl - 0.1, str(item_no), ha="center", va="center",
                     fontsize=6.8, fontweight="bold", color=C_CALLOUT, zorder=19)

    def view_title(self, sx: float, sy: float, text: str, scale_lbl: str = ""):
        full = f"{text} ({scale_lbl})" if scale_lbl else text
        self.ax.text(sx, sy, full, ha="center", va="center", fontsize=8.2,
                     fontweight="bold", color=C_OUTLINE, zorder=16,
                     bbox=dict(boxstyle="square,pad=0.22", facecolor="#F1F5F9", edgecolor="#CBD5E1", lw=0.7))


def sheet_balloon(ax, tx: float, ty: float, lx: float, ly: float, item_no: int, radius: float = 3.8):
    ax.add_patch(Circle((tx, ty), 0.85, facecolor=C_CALLOUT, edgecolor=C_CALLOUT, zorder=18))
    ax.plot([tx, lx], [ty, ly], color=C_CALLOUT, lw=0.7, zorder=17)
    ax.add_patch(Circle((lx, ly), radius, facecolor=C_BALLOON_BG, edgecolor=C_CALLOUT, lw=1.0, zorder=18))
    ax.text(lx, ly - 0.1, str(item_no), ha="center", va="center",
            fontsize=6.6, fontweight="bold", color=C_CALLOUT, zorder=19)


def draw_table(ax, x0, y_top, col_widths, row_h, headers, rows, col_aligns=None, fontsize=5.6, title_bar=None):
    total_w = sum(col_widths)
    cur_y = y_top
    if title_bar:
        ax.add_patch(Rectangle((x0, cur_y - row_h - 1.5), total_w, row_h + 1.5, facecolor="#0F172A", ec=C_BORDER, lw=0.9, zorder=15))
        ax.text(x0 + total_w / 2.0, cur_y - (row_h + 1.5) / 2.0, title_bar, ha="center", va="center",
                fontsize=fontsize + 1.0, fontweight="bold", color="#FFFFFF", zorder=16)
        cur_y -= (row_h + 1.5)

    ax.add_patch(Rectangle((x0, cur_y - row_h), total_w, row_h, facecolor="#1E293B", ec=C_BORDER, lw=0.8, zorder=15))
    cx = x0
    for w, h_txt in zip(col_widths, headers):
        ax.text(cx + w / 2.0, cur_y - row_h / 2.0, h_txt, ha="center", va="center",
                fontsize=fontsize, fontweight="bold", color="#FFFFFF", zorder=16)
        cx += w
        if cx < x0 + total_w - 0.1:
            ax.plot([cx, cx], [cur_y, cur_y - row_h], color="#64748B", lw=0.55, zorder=16)
    cur_y -= row_h

    if col_aligns is None:
        col_aligns = ["center"] * len(col_widths)
    for r_idx, row in enumerate(rows):
        bg = "#FFFFFF" if r_idx % 2 == 0 else "#F8FAFC"
        ax.add_patch(Rectangle((x0, cur_y - row_h), total_w, row_h, facecolor=bg, ec="#94A3B8", lw=0.5, zorder=15))
        cx = x0
        for w, val, al in zip(col_widths, row, col_aligns):
            tx, ha = (cx + 1.6, "left") if al == "left" else ((cx + w - 1.6, "right") if al == "right" else (cx + w / 2.0, "center"))
            ax.text(tx, cur_y - row_h / 2.0, val, ha=ha, va="center", fontsize=fontsize, color=C_OUTLINE, zorder=16)
            cx += w
            if cx < x0 + total_w - 0.1:
                ax.plot([cx, cx], [cur_y, cur_y - row_h], color="#CBD5E1", lw=0.45, zorder=16)
        cur_y -= row_h

    ax.add_patch(Rectangle((x0, cur_y), total_w, y_top - cur_y, fill=False, ec=C_BORDER, lw=1.0, zorder=17))
    return cur_y


def draw_third_angle_symbol(ax, cx: float, cy: float, size: float = 3.2):
    r1, r2 = size * 0.48, size * 0.92
    ax.add_patch(Circle((cx - size * 1.4, cy), r1, fill=False, ec=C_OUTLINE, lw=0.8))
    ax.add_patch(Circle((cx - size * 1.4, cy), r2, fill=False, ec=C_OUTLINE, lw=0.8))
    x0, x1 = cx - size * 0.1, cx + size * 1.6
    ax.add_patch(Polygon([(x0, cy - r1), (x1, cy - r2), (x1, cy + r2), (x0, cy + r1)],
                         closed=True, fill=False, ec=C_OUTLINE, lw=0.8))
    ax.plot([cx - size * 2.6, cx + size * 1.9], [cy, cy], color=C_CENTER, lw=0.5, ls=LS_CENTER)
    ax.plot([cx - size * 1.4, cx - size * 1.4], [cy - r2 * 1.3, cy + r2 * 1.3], color=C_CENTER, lw=0.5, ls=LS_CENTER)


# ===========================================================================
# 3. 3D ISOMETRIC ENGINE
# ===========================================================================
COS30 = math.cos(math.radians(30.0))
SIN30 = math.sin(math.radians(30.0))


def iso_project(x: float, y: float, z: float, ox: float, oy: float, scale: float) -> Tuple[float, float]:
    return ox + (x - y) * COS30 * scale, oy + ((x + y) * SIN30 + z) * scale


def _iso_depth(pts3d: Sequence[Tuple[float, float, float]]) -> float:
    return sum(x + y - z for x, y, z in pts3d) / max(1, len(pts3d))


def make_prism_faces(poly2d, z0, z1, c_top, c_front, c_side, ec=C_OUTLINE, lw=0.8):
    faces = []
    n = len(poly2d)
    bot_pts = [(x, y, z0) for x, y in poly2d]
    faces.append((_iso_depth(bot_pts) + 20.0, bot_pts, c_side, ec, lw * 0.7))
    for i in range(n):
        x1, y1 = poly2d[i]
        x2, y2 = poly2d[(i + 1) % n]
        dx, dy = x2 - x1, y2 - y1
        nx, ny = dy, -dx
        wall = [(x1, y1, z0), (x2, y2, z0), (x2, y2, z1), (x1, y1, z1)]
        shade = c_front if ny < -abs(nx) * 0.3 else c_side
        draw_edge = ec if (abs(dx) + abs(dy) > 30.0) else "none"
        faces.append((_iso_depth(wall), wall, shade, draw_edge, lw * 0.65))
    top_pts = [(x, y, z1) for x, y in poly2d]
    faces.append((_iso_depth(top_pts) - 5.0, top_pts, c_top, ec, lw))
    return faces


def make_box_faces(cx, cy, z0, wx, wy, hz, c_top, c_front, c_side, ec=C_OUTLINE, lw=0.85):
    hx, hy = wx / 2.0, wy / 2.0
    poly = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    return make_prism_faces(poly, z0, z0 + hz, c_top, c_front, c_side, ec=ec, lw=lw)


def make_cyl_faces(cx, cy, z0, r, hz, c_top, c_side, ec=C_OUTLINE, lw=0.65, n_seg=20):
    poly = [(cx + r * math.cos(2 * math.pi * i / n_seg), cy + r * math.sin(2 * math.pi * i / n_seg)) for i in range(n_seg)]
    faces = [(_iso_depth([(x, y, z0 + hz) for x, y in poly]) - 2.0, [(x, y, z0 + hz) for x, y in poly], c_top, ec, lw)]
    for i in range(n_seg):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n_seg]
        mid_a = 2 * math.pi * (i + 0.5) / n_seg
        if -math.cos(mid_a) - math.sin(mid_a) >= -0.25:
            wall = [(x1, y1, z0), (x2, y2, z0), (x2, y2, z0 + hz), (x1, y1, z0 + hz)]
            faces.append((_iso_depth(wall), wall, c_side, "none", 0.0))
    return faces


def render_iso_faces(ax, faces, ox: float, oy: float, scale: float, zorder_base: int = 6):
    for idx, (_, pts3d, fc, ec, lw) in enumerate(sorted(faces, key=lambda f: f[0], reverse=True)):
        pts2d = [iso_project(x, y, z, ox, oy, scale) for x, y, z in pts3d]
        ax.add_patch(Polygon(pts2d, closed=True, facecolor=fc, edgecolor=ec, lw=lw,
                             joinstyle="round", zorder=zorder_base + idx * 0.001))


# ===========================================================================
# 4. ISO A1 MASTER SHEET BUILDER
# ===========================================================================
def create_a1_sheet():
    fig = plt.figure(figsize=(A1_W / 25.4, A1_H / 25.4), dpi=200, facecolor=C_PAPER)
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor=C_PAPER)
    ax.set_xlim(0.0, A1_W)
    ax.set_ylim(0.0, A1_H)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")
    return fig, ax


def draw_iso_a1_frame(ax):
    ax.add_patch(Rectangle((0, 0), A1_W, A1_H, fill=False, ec="#CBD5E1", lw=0.6))
    x0, y0, x1, y1 = A1_MARGIN, A1_MARGIN, A1_W - A1_MARGIN, A1_H - A1_MARGIN
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=C_BORDER, lw=2.0))
    zx0, zy0, zx1, zy1 = 7.0, 7.0, A1_W - 7.0, A1_H - 7.0
    ax.add_patch(Rectangle((zx0, zy0), zx1 - zx0, zy1 - zy0, fill=False, ec=C_THIN, lw=0.6))

    for i in range(1, 12):
        xx = x0 + (x1 - x0) * i / 12.0
        ax.plot([xx, xx], [zy0, y0], color=C_THIN, lw=0.5)
        ax.plot([xx, xx], [y1, zy1], color=C_THIN, lw=0.5)
    for i in range(12):
        xm = x0 + (x1 - x0) * (i + 0.5) / 12.0
        ax.text(xm, 11.0, str(i + 1), ha="center", va="center", fontsize=8.0, color=C_THIN, fontweight="bold")
        ax.text(xm, A1_H - 11.0, str(i + 1), ha="center", va="center", fontsize=8.0, color=C_THIN, fontweight="bold")

    rows = ["H", "G", "F", "E", "D", "C", "B", "A"]
    for j in range(1, 8):
        yy = y0 + (y1 - y0) * j / 8.0
        ax.plot([zx0, x0], [yy, yy], color=C_THIN, lw=0.5)
        ax.plot([x1, zx1], [yy, yy], color=C_THIN, lw=0.5)
    for j, lbl in enumerate(rows):
        ym = y0 + (y1 - y0) * (j + 0.5) / 8.0
        ax.text(11.0, ym, lbl, ha="center", va="center", fontsize=8.0, color=C_THIN, fontweight="bold")
        ax.text(A1_W - 11.0, ym, lbl, ha="center", va="center", fontsize=8.0, color=C_THIN, fontweight="bold")

    mx, my = A1_W / 2.0, A1_H / 2.0
    ax.plot([mx, mx], [y0, y0 + 6], color=C_BORDER, lw=1.2)
    ax.plot([mx, mx], [y1 - 6, y1], color=C_BORDER, lw=1.2)
    ax.plot([x0, x0 + 6], [my, my], color=C_BORDER, lw=1.2)
    ax.plot([x1 - 6, x1], [my, my], color=C_BORDER, lw=1.2)

    tx0, ty0, tw, th = 636.0, 15.0, 190.0, 60.0
    tx1 = tx0 + tw
    ax.add_patch(Rectangle((tx0, ty0), tw, th, facecolor="#F8FAFC", ec=C_BORDER, lw=1.6, zorder=20))
    for yy in [ty0 + 12.0, ty0 + 24.0, ty0 + 38.0]:
        ax.plot([tx0, tx1], [yy, yy], color=C_BORDER, lw=0.85, zorder=21)
    ax.plot([tx0 + 70.0, tx0 + 70.0], [ty0, ty0 + 38.0], color=C_BORDER, lw=0.85, zorder=21)
    ax.plot([tx0 + 130.0, tx0 + 130.0], [ty0, ty0 + 38.0], color=C_BORDER, lw=0.85, zorder=21)
    ax.plot([tx0 + 160.0, tx0 + 160.0], [ty0, ty0 + 24.0], color=C_BORDER, lw=0.85, zorder=21)

    ax.text(tx0 + 4.0, ty0 + 53.0, "TOPCON AIT-350W ADJUSTABLE INSTRUMENT TABLE",
            ha="left", va="center", fontsize=9.2, fontweight="bold", color=C_DIM, zorder=22)
    ax.text(tx0 + 4.0, ty0 + 44.0, "MASTER ASSEMBLY & 3D ASSEMBLED VIEW (ONE-SHEET)",
            ha="left", va="center", fontsize=7.8, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 3.0, ty0 + 34.5, "DRAWING NO.", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 35.0, ty0 + 28.5, "AIT350W-MA-00", ha="center", va="center", fontsize=9.0, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 73.0, ty0 + 34.5, "PROJECTION / UNITS", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    draw_third_angle_symbol(ax, tx0 + 91.0, ty0 + 28.5, size=3.2)
    ax.text(tx0 + 114.0, ty0 + 28.5, "MM", ha="center", va="center", fontsize=8.5, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 133.0, ty0 + 34.5, "GEN. TOLERANCE", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 160.0, ty0 + 28.5, "ISO 2768-mK", ha="center", va="center", fontsize=8.2, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 3.0, ty0 + 20.5, "DIMENSION PROVENANCE", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 3.0, ty0 + 15.2, "* = Official Topcon Manual/Spec | Unmarked = Engineered",
            ha="left", va="center", fontsize=5.6, color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 73.0, ty0 + 20.5, "PRIMARY SCALE", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 100.0, ty0 + 15.2, "1:8 / VARIOUS", ha="center", va="center", fontsize=8.0, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 133.0, ty0 + 20.5, "REV", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 145.0, ty0 + 15.2, "REV B", ha="center", va="center", fontsize=8.0, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 163.0, ty0 + 20.5, "SHEET", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 175.0, ty0 + 15.2, "1 / 1", ha="center", va="center", fontsize=8.6, fontweight="bold", color=C_DIM, zorder=22)

    ax.text(tx0 + 3.0, ty0 + 8.5, "SYSTEM / DESIGN", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 3.0, ty0 + 3.4, "Nova CAD Engine (Ophthalmic Wheelchair-ADA)", ha="left", va="center", fontsize=6.0, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 73.0, ty0 + 8.5, "COMPLIANCE", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 100.0, ty0 + 3.4, "UL/IEC 60950-1 | IPX0", ha="center", va="center", fontsize=6.8, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 133.0, ty0 + 8.5, "FORMAT", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 145.0, ty0 + 3.4, "ISO A1", ha="center", va="center", fontsize=7.6, fontweight="bold", color=C_OUTLINE, zorder=22)

    ax.text(tx0 + 163.0, ty0 + 8.5, "WEIGHT", ha="left", va="center", fontsize=5.8, color=C_THIN, zorder=22)
    ax.text(tx0 + 175.0, ty0 + 3.4, "51.3 kg*", ha="center", va="center", fontsize=7.6, fontweight="bold", color=C_OUTLINE, zorder=22)


def build_master_one_sheet():
    fig, ax = create_a1_sheet()
    draw_iso_a1_frame(ax)

    for x1, y1, x2, y2 in [
        (244.0, 294.0, 244.0, 574.0),
        (19.0, 294.0, 628.0, 294.0),
        (244.0, 19.0, 244.0, 294.0),
        (354.0, 19.0, 354.0, 294.0),
        (504.0, 19.0, 504.0, 294.0),
        (595.0, 294.0, 595.0, 574.0),
        (628.0, 75.0, 628.0, 420.0),
    ]:
        ax.plot([x1, x2], [y1, y2], color="#CBD5E1", lw=0.8, zorder=1)

    # 1. TOP PLAN VIEW (Scale 1:8) at ox=132, oy=448
    sc_ortho = 1.0 / 8.0
    vp_top = ViewPort(ax, ox=132.0, oy=448.0, scale=sc_ortho)
    vp_top.view_title(132.0, 562.0, "TOP PLAN VIEW (SUBFRAME HIDDEN)", "SCALE 1:8")
    vp_top.centerline(-800, 0, 800, 0)
    vp_top.centerline(0, -390, 0, 390)
    vp_top.centerline(-COL_X, -350, -COL_X, 360)
    vp_top.centerline(COL_X, -350, COL_X, 360)

    top_poly = TabletopSpec.contour_points()
    vp_top.poly(top_poly, facecolor="#F3F4F6", edgecolor=C_OUTLINE, lw=1.5, zorder=5)
    vp_top.poly([(x * 0.992, y * 0.985) for x, y in top_poly], facecolor="none", edgecolor="#9CA3AF", lw=0.5, zorder=6)

    for ix, iy, iw, id_, ilbl in [
        (-430, 15, 220, 280, "INST 1\n(LENSMETER)"),
        (0, -10, 320, 360, "INST 2\n(AUTOREFRACTOR)"),
        (430, 25, 310, 350, "INST 3\n(TOPO / OCT)"),
    ]:
        vp_top.rect(ix - iw / 2, iy - id_ / 2, iw, id_, facecolor="none", edgecolor="#64748B", lw=0.65, ls=LS_PHANTOM, zorder=7)
        sx, sy = vp_top.pt(ix, iy)
        ax.text(sx, sy, ilbl, ha="center", va="center", fontsize=5.2, color="#475569", fontweight="bold", zorder=8,
                bbox=dict(boxstyle="square,pad=0.14", facecolor="#F3F4F6", edgecolor="none"))

    for sgn in (-1, 1):
        cx = sgn * COL_X
        vp_top.rect(cx - 80, COL_Y - 250, 160, 500, facecolor="none", edgecolor=C_HIDDEN, lw=0.7, ls=LS_HIDDEN, zorder=6)
        vp_top.rect(cx - 35, COL_Y - 45, 70, 90, facecolor="none", edgecolor=C_HIDDEN, lw=0.85, ls=LS_HIDDEN, zorder=6)
        vp_top.poly([(cx + fx, fy) for fx, fy in foot_contour_points()], facecolor="none", edgecolor=C_HIDDEN, lw=0.75, ls=LS_HIDDEN, zorder=6)
        for dx in (-50.0, 50.0):
            for yy in TabletopSpec.M8_INSERT_Y:
                vp_top.circle(cx + dx, yy, 6.0, facecolor="#FDE68A", edgecolor=C_OUTLINE, lw=0.6, zorder=7)
    vp_top.rect(-BeamSpec.L_CLEAR / 2, COL_Y - 60, BeamSpec.L_CLEAR, 120, facecolor="none", edgecolor=C_HIDDEN, lw=0.7, ls=LS_HIDDEN, zorder=6)
    vp_top.rect(-77.5, -341, 155, 46, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=0.8, zorder=7)
    vp_top.rect(-130, -140, 260, 115, facecolor="none", edgecolor=C_HIDDEN, lw=0.7, ls=LS_HIDDEN, zorder=6)
    vp_top.rect(-160, 135, 320, 62, facecolor="none", edgecolor=C_HIDDEN, lw=0.7, ls=LS_HIDDEN, zorder=6)

    vp_top.dim_h(-749.5, 749.5, 343.0, +22.0, text="1499.0* (59.0\")", fontsize=6.8)
    vp_top.dim_h(-COL_X, COL_X, 343.0, +11.5, text="1140.0 (COL SPAN)", fontsize=6.5)
    vp_top.dim_v(-343.0, 343.0, -749.5, -18.5, text="686.0* (27.0\")", fontsize=6.8)
    vp_top.dim_v(-343.0, 243.0, -749.5, -9.5, text="586.0 (CTR)", fontsize=6.5)
    vp_top.dim_v(-310.0, 330.0, 749.5, +7.0, text="640 (FOOT)", fontsize=6.3)

    vp_top.leader(0.0, -343.0, 132.0, 382.0, "FRONT ARC R2800.0 | OPERATOR (-Y)", ha="left", fontsize=5.8)
    vp_top.leader(0.0, 243.0, 108.0, 498.0, "REAR R1911.4 | WHEELCHAIR (+Y)", ha="left", fontsize=5.8)
    vp_top.leader(-714.0, 308.0, 68.0, 514.0, "4x R120", ha="right", fontsize=5.8)

    # 2. FRONT ELEVATION VIEW (Scale 1:8) at ox=132, oy=62 (Aligned below Top Plan!)
    vp_fr = ViewPort(ax, ox=132.0, oy=62.0, scale=sc_ortho)
    vp_fr.view_title(132.0, 280.0, "FRONT ELEVATION (NOM. 737* | 584*..1245*)", "SCALE 1:8")
    vp_fr.line(-860, 0, 860, 0, color=C_OUTLINE, lw=1.5, zorder=4)
    vp_fr.centerline(0, -30, 0, 1300)

    z_tbot = Z_TOP_SURF_NOM - 32.0
    z_bbot = z_tbot - STACK_UP["bracket_stack_h"]
    vp_fr.rect(-CLEAR_WHEELCHAIR_W / 2, 0, CLEAR_WHEELCHAIR_W, z_bbot,
               facecolor=C_ADA_FILL, edgecolor=C_ADA_EDGE, lw=0.85, ls="--", alpha=0.55, zorder=2)
    sx_ada, sy_ada = vp_fr.pt(0, 240)
    ax.text(sx_ada, sy_ada, "ADA WHEELCHAIR CLEARANCE\n1070.0 mm W x 689.0 mm H (NOM.)",
            ha="center", va="center", fontsize=6.2, fontweight="bold", color=C_ADA_EDGE, zorder=3)

    for z_surf, lbl, lx in [
        (Z_TOP_SURF_MIN, "H_MIN = 584* (23.0\")", -265),
        (Z_TOP_SURF_MAX, "H_MAX = 1244 / 1245* (49.0\")", 0),
    ]:
        vp_fr.rect(-749.5, z_surf - 32.0, 1499.0, 32.0, facecolor="none", edgecolor=C_PHANTOM, lw=0.7, ls=LS_PHANTOM, zorder=4)
        sx_g, sy_g = vp_fr.pt(lx, z_surf - 16.0)
        ax.text(sx_g, sy_g, lbl, ha="center", va="center", fontsize=5.6, color=C_PHANTOM, fontweight="bold", zorder=4,
                bbox=dict(boxstyle="square,pad=0.12", facecolor=C_PAPER, edgecolor="none"))

    for sgn in (-1, 1):
        cx = sgn * COL_X
        vp_fr.rect(cx - 21, Z_COL_BOT + 486, 42, STACK_UP["column_stroke"],
                   facecolor="none", edgecolor=C_PHANTOM, lw=0.6, ls=LS_PHANTOM, zorder=4)

    s3_bot = z_bbot - 210.0
    for sgn in (-1, 1):
        cx = sgn * COL_X
        vp_fr.centerline(cx, -25, cx, Z_TOP_SURF_MAX + 30)
        vp_fr.rect(cx - 28, 0, 56, 18, facecolor="#475569", edgecolor=C_OUTLINE, lw=0.95, zorder=6)
        vp_fr.rect(cx - 46, 18, 92, 46, facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=1.0, zorder=6)
        vp_fr.rect(cx - 35, Z_COL_BOT, 70, 450, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=1.0, zorder=7)
        vp_fr.rect(cx - 28, Z_COL_BOT + 450, 56, max(40, s3_bot - (Z_COL_BOT + 450) + 120),
                   facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.95, zorder=6)
        vp_fr.rect(cx - 21, s3_bot, 42, z_bbot - s3_bot, facecolor="#F1F5F9", edgecolor=C_OUTLINE, lw=0.95, zorder=7)
        slot_x = cx - 35 if sgn > 0 else cx + 31
        vp_fr.rect(slot_x, Z_COL_BOT + 220, 4, 160, facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=0.65, zorder=8)
        vp_fr.rect(cx - 80, z_tbot - 40, 160, 40, facecolor="#64748B", edgecolor=C_OUTLINE, lw=0.95, zorder=8)
        vp_fr.rect(cx - 55, z_bbot, 110, 16, facecolor="#475569", edgecolor=C_OUTLINE, lw=0.85, zorder=9)

    vp_fr.rect(-BeamSpec.L_CLEAR / 2, z_tbot - 42, BeamSpec.L_CLEAR, 42, facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=0.95, zorder=7)
    vp_fr.rect(-130, z_tbot - 48, 260, 48, facecolor="#334155", edgecolor=C_OUTLINE, lw=0.85, zorder=8)
    vp_fr.rect(-77.5, z_tbot - 22, 155, 22, facecolor="#1E293B", edgecolor=C_OUTLINE, lw=0.95, zorder=10)
    vp_fr.rect(-15, z_tbot - 16, 32, 10, facecolor="#FACC15", edgecolor=C_OUTLINE, lw=0.45, zorder=11)
    vp_fr.rect(-749.5, z_tbot, 1499.0, 32.0, facecolor="#E5E7EB", edgecolor=C_OUTLINE, lw=1.5, zorder=9)
    vp_fr.line(-749.5, z_tbot + 16, 749.5, z_tbot + 16, color="#9CA3AF", lw=0.45, zorder=10)

    vp_fr.dim_h(-COL_X, COL_X, 0.0, -8.5, text="1140.0 (COL SPAN)", fontsize=6.4)
    vp_fr.dim_h(-CLEAR_WHEELCHAIR_W / 2, CLEAR_WHEELCHAIR_W / 2, 0.0, -17.5, text="1070.0 CLEAR (ADA)", fontsize=6.4)
    vp_fr.dim_v(0.0, Z_TOP_SURF_MIN, -749.5, -7.0, text="584* MIN", fontsize=6.3)
    vp_fr.dim_v(0.0, Z_TOP_SURF_NOM, -749.5, -14.5, text="737* NOM", fontsize=6.3)
    vp_fr.dim_v(0.0, Z_TOP_SURF_MAX, -749.5, -22.0, text="1244 (1245*) MAX", fontsize=6.3)
    vp_fr.dim_v(Z_TOP_SURF_MIN, Z_TOP_SURF_MAX, 749.5, +8.5, text="660* STROKE", fontsize=6.3)

    vp_fr.balloon(-450, z_tbot + 24, 54, 188, 1, radius=3.6)
    vp_fr.balloon(-749.5, z_tbot + 12, 34, 174, 4, radius=3.6)
    vp_fr.balloon(-570, z_tbot - 12, 62, 128, 2, radius=3.6)
    vp_fr.balloon(-260, z_tbot - 22, 90, 124, 3, radius=3.6)
    vp_fr.balloon(-40, z_tbot - 30, 118, 120, 8, radius=3.6)
    vp_fr.balloon(25, z_tbot - 10, 146, 120, 9, radius=3.6)
    vp_fr.balloon(570, 320, 218, 108, 5, radius=3.6)
    vp_fr.balloon(570, 42, 218, 78, 6, radius=3.6)
    vp_fr.balloon(570, 9, 218, 64, 7, radius=3.6)

    # 3. RIGHT SIDE ELEVATION VIEW (Scale 1:8) at ox=296, oy=62
    vp_side = ViewPort(ax, ox=296.0, oy=62.0, scale=sc_ortho)
    vp_side.view_title(298.0, 280.0, "RIGHT SIDE ELEV.", "SCALE 1:8")
    vp_side.line(-420, 0, 420, 0, color=C_OUTLINE, lw=1.5, zorder=4)
    vp_side.centerline(COL_Y, -25, COL_Y, Z_TOP_SURF_MAX + 30)

    for z_surf in [Z_TOP_SURF_MIN, Z_TOP_SURF_MAX]:
        vp_side.rect(-343.0, z_surf - 32.0, 686.0, 32.0, facecolor="none", edgecolor=C_PHANTOM, lw=0.65, ls=LS_PHANTOM, zorder=4)
    vp_side.rect(COL_Y - 31, Z_COL_BOT + 486, 62, STACK_UP["column_stroke"],
                 facecolor="none", edgecolor=C_PHANTOM, lw=0.6, ls=LS_PHANTOM, zorder=4)

    for gy in FootSpec.GLIDE_Y:
        vp_side.rect(gy - 28, 0, 56, 18, facecolor="#475569", edgecolor=C_OUTLINE, lw=0.95, zorder=6)
    vp_side.poly([(y, z + 18.0) for y, z in foot_side_profile()], facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=1.0, zorder=7)
    vp_side.rect(COL_Y - 45, Z_COL_BOT, 90, 450, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=1.0, zorder=7)
    vp_side.rect(COL_Y - 38, Z_COL_BOT + 450, 76, max(40, s3_bot - (Z_COL_BOT + 450) + 120),
                 facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.95, zorder=6)
    vp_side.rect(COL_Y - 31, s3_bot, 62, z_bbot - s3_bot, facecolor="#F1F5F9", edgecolor=C_OUTLINE, lw=0.95, zorder=7)
    vp_side.rect(COL_Y - 250, z_tbot - 40, 500, 40, facecolor="#64748B", edgecolor=C_OUTLINE, lw=0.95, zorder=8)
    vp_side.rect(-341, z_tbot - 22, 46, 22, facecolor="#1E293B", edgecolor=C_OUTLINE, lw=0.85, zorder=9)
    vp_side.rect(-140, z_tbot - 48, 115, 48, facecolor="#334155", edgecolor=C_OUTLINE, lw=0.85, zorder=8)
    vp_side.rect(135, z_tbot - 38, 62, 38, facecolor="#475569", edgecolor=C_OUTLINE, lw=0.85, zorder=8)
    vp_side.rect(-343.0, z_tbot, 686.0, 32.0, facecolor="#E5E7EB", edgecolor=C_OUTLINE, lw=1.5, zorder=9)

    vp_side.dim_h(-343.0, 343.0, z_tbot + 32.0, +8.5, text="686.0* DEPTH", fontsize=6.4)
    vp_side.dim_h(-310.0, 330.0, 0.0, -8.5, text="640.0 FOOT", fontsize=6.4)
    vp_side.dim_h(-310.0, COL_Y, 64.0, +9.5, text="350", fontsize=6.2)
    vp_side.dim_h(COL_Y, 330.0, 64.0, +9.5, text="290", fontsize=6.2)
    vp_side.dim_v(0.0, Z_TOP_SURF_MAX, 343.0, +8.0, text="1244 MAX", fontsize=6.3)
    vp_side.balloon(166, z_tbot - 20, 324, 122, 10, radius=3.6)

    # 4. HERO 30-DEG EXPLODED ISOMETRIC ASSEMBLY (X in [246..592], Y in [300..566])
    ox_i, oy_i, sc_i = 420.0, 358.0, 0.094
    ax.text(420.0, 562.0, "EXPLODED 30° ISOMETRIC ASSEMBLY (ITEMS 01 - 16)",
            ha="center", va="center", fontsize=8.4, fontweight="bold", color=C_OUTLINE,
            bbox=dict(boxstyle="square,pad=0.25", facecolor="#F1F5F9", edgecolor="#CBD5E1", lw=0.7))

    Z_GLIDE, Z_M6_40, Z_FOOT, Z_COL, Z_M6_20, Z_ELEC, Z_BRK, Z_M8, Z_TOP = (
        0.0, -95.0, 160.0, 340.0, 910.0, 1040.0, 1160.0, 1320.0, 1440.0
    )

    for ax_x, ax_y, z0, z1 in [
        (-COL_X, COL_Y, -110, Z_TOP + 40),
        (COL_X, COL_Y, -110, Z_TOP + 40),
        (-COL_X, -275, -20, Z_FOOT + 50), (-COL_X, 295, -20, Z_FOOT + 50),
        (COL_X, -275, -20, Z_FOOT + 50), (COL_X, 295, -20, Z_FOOT + 50),
        (0.0, COL_Y, Z_ELEC - 30, Z_TOP),
    ]:
        p1, p2 = iso_project(ax_x, ax_y, z0, ox_i, oy_i, sc_i), iso_project(ax_x, ax_y, z1, ox_i, oy_i, sc_i)
        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=C_CENTER, lw=0.6, ls=LS_CENTER, zorder=3)

    faces_t1 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        for gy in FootSpec.GLIDE_Y:
            faces_t1.extend(make_cyl_faces(cx, gy, Z_GLIDE, 28, 18, "#64748B", "#475569"))
            faces_t1.extend(make_cyl_faces(cx, gy, Z_GLIDE + 18, 5, 25, "#94A3B8", "#64748B", n_seg=12))
        for dx in (-22, 22):
            for dy in (-32, 32):
                faces_t1.extend(make_cyl_faces(cx + dx, COL_Y + dy, Z_M6_40, 4.5, 40, "#CBD5E1", "#64748B", n_seg=10))
    render_iso_faces(ax, faces_t1, ox_i, oy_i, sc_i, zorder_base=5)

    faces_t2 = []
    f_loc = foot_contour_points()
    for sgn in (-1, 1):
        cx = sgn * COL_X
        faces_t2.extend(make_prism_faces([(cx + fx, fy) for fx, fy in f_loc], Z_FOOT, Z_FOOT + 28, "#94A3B8", "#64748B", "#475569", lw=0.75))
        faces_t2.extend(make_box_faces(cx, COL_Y, Z_FOOT + 24, 92, 110, 22, "#CBD5E1", "#94A3B8", "#64748B", lw=0.8))
    render_iso_faces(ax, faces_t2, ox_i, oy_i, sc_i, zorder_base=8)

    faces_t3 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        faces_t3.extend(make_box_faces(cx, COL_Y, Z_COL, 70, 90, 320, "#E2E8F0", "#CBD5E1", "#94A3B8", lw=0.9))
        faces_t3.extend(make_box_faces(cx, COL_Y, Z_COL + 320, 56, 76, 95, "#CBD5E1", "#94A3B8", "#64748B", lw=0.85))
        faces_t3.extend(make_box_faces(cx, COL_Y, Z_COL + 415, 42, 62, 75, "#F8FAFC", "#E2E8F0", "#CBD5E1", lw=0.85))
        faces_t3.extend(make_box_faces(cx, COL_Y, Z_COL + 490, 80, 110, 6, "#64748B", "#475569", "#334155", lw=0.85))
    render_iso_faces(ax, faces_t3, ox_i, oy_i, sc_i, zorder_base=11)

    faces_t4 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        for dx in (-25, 25):
            for dy in (-40, 40):
                faces_t4.extend(make_cyl_faces(cx + dx, COL_Y + dy, Z_M6_20, 4.5, 22, "#CBD5E1", "#64748B", n_seg=10))
    faces_t4.extend(make_box_faces(0, -82.5, Z_ELEC, 260, 115, 48, "#475569", "#334155", "#1E293B", lw=0.85))
    faces_t4.extend(make_box_faces(0, -318.0, Z_ELEC + 10, 155, 46, 22, "#334155", "#1E293B", "#0F172A", lw=0.85))
    faces_t4.extend(make_box_faces(0, 166.0, Z_ELEC, 320, 62, 38, "#64748B", "#475569", "#334155", lw=0.85))
    for px_c in (-260, 260):
        faces_t4.extend(make_box_faces(px_c, 60, Z_ELEC + 10, 24, 18, 12, "#94A3B8", "#64748B", "#475569", lw=0.65))
    render_iso_faces(ax, faces_t4, ox_i, oy_i, sc_i, zorder_base=14)

    faces_t5 = []
    faces_t5.extend(make_box_faces(0, COL_Y, Z_BRK, 1020, 120, 42, "#94A3B8", "#64748B", "#475569", lw=0.9))
    for sgn in (-1, 1):
        cx = sgn * COL_X
        faces_t5.extend(make_box_faces(cx, COL_Y, Z_BRK, 160, 500, 40, "#CBD5E1", "#94A3B8", "#64748B", lw=0.9))
        faces_t5.extend(make_box_faces(cx - sgn * 90, COL_Y, Z_BRK + 12, 18, 60, 12, "#E2E8F0", "#94A3B8", "#64748B", lw=0.65))
    render_iso_faces(ax, faces_t5, ox_i, oy_i, sc_i, zorder_base=17)

    g1 = iso_project(-COL_X + 80, COL_Y - 120, Z_BRK + 15, ox_i, oy_i, sc_i)
    g2 = iso_project(0, COL_Y - 140, Z_BRK - 35, ox_i, oy_i, sc_i)
    g3 = iso_project(COL_X - 80, COL_Y - 120, Z_BRK + 15, ox_i, oy_i, sc_i)
    ax.plot([g1[0], g2[0], g3[0]], [g1[1], g2[1], g3[1]], color="#16A34A", lw=1.6, ls="--", zorder=20)

    faces_t6 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        for dx in (-50, 50):
            for dy in (-210, 210):
                faces_t6.extend(make_cyl_faces(cx + dx, COL_Y + dy, Z_M8, 5.5, 22, "#E2E8F0", "#64748B", n_seg=10))
    render_iso_faces(ax, faces_t6, ox_i, oy_i, sc_i, zorder_base=21)

    top_pts_iso = TabletopSpec.contour_points(n_arc=70, n_corner=18)
    render_iso_faces(ax, make_prism_faces(top_pts_iso, Z_TOP, Z_TOP + 32, "#F3F4F6", "#D1D5DB", "#9CA3AF", lw=0.95),
                     ox_i, oy_i, sc_i, zorder_base=24)
    bot_rim = [iso_project(x, y, Z_TOP, ox_i, oy_i, sc_i) for x, y in top_pts_iso]
    ax.plot([p[0] for p in bot_rim] + [bot_rim[0][0]], [p[1] for p in bot_rim] + [bot_rim[0][1]],
            color="#4B5563", lw=1.2, zorder=28)

    left_iso = [
        (1,  (-420, 120, Z_TOP + 16),   "Tabletop (1499x686*)", 526.0),
        (4,  (-749, -40, Z_TOP + 8),    "Edge PVC Trim",        502.0),
        (13, (-620, -170, Z_M8 + 10),   "8x M8x20 + Washers*",  478.0),
        (2,  (-570, -140, Z_BRK + 25),  "Brackets L/R*",        454.0),
        (16, (-480, 40, Z_BRK + 18),    "Sec. Screw Kit",       430.0),
        (14, (-595, 80, Z_M6_20 + 10),  "8x M6x20 SHCS*",       406.0),
        (5,  (-570, 40, Z_COL + 210),   "2x Lifting Col.*",     380.0),
        (6,  (-570, -160, Z_FOOT + 18), "2x Foot Base*",        346.0),
    ]
    for itm, (tx3, ty3, tz3), tag, ly in left_iso:
        tx, ty = iso_project(tx3, ty3, tz3, ox_i, oy_i, sc_i)
        sheet_balloon(ax, tx, ty, 314.0, ly, itm, radius=3.7)
        ax.text(308.5, ly, tag, ha="right", va="center", fontsize=5.4, fontweight="bold", color=C_OUTLINE, zorder=19)

    right_iso = [
        (3,  (120, 40, Z_BRK + 22),     "Stiffener Beam",   482.0),
        (10, (120, 166, Z_ELEC + 20),   "Power Strip*",     458.0),
        (12, (220, -70, Z_BRK - 12),    "PE Ground Wire*",  434.0),
        (8,  (110, -82, Z_ELEC + 25),   "Control Box*",     410.0),
        (11, (260, 60, Z_ELEC + 16),    "6x P-Clamps",      386.0),
        (9,  (75, -318, Z_ELEC + 20),   "4-Mem Handset*",   362.0),
        (7,  (570, 295, Z_GLIDE + 10),  "4x Level Glides*", 336.0),
        (15, (592, 8, Z_M6_40 + 18),    "8x M6x40 SHCS*",   312.0),
    ]
    for itm, (tx3, ty3, tz3), tag, ly in right_iso:
        tx, ty = iso_project(tx3, ty3, tz3, ox_i, oy_i, sc_i)
        sheet_balloon(ax, tx, ty, 524.0, ly, itm, radius=3.7)
        ax.text(529.5, ly, tag, ha="left", va="center", fontsize=5.4, fontweight="bold", color=C_OUTLINE, zorder=19)

    # 4B. FINAL ASSEMBLED 3D ISOMETRIC VIEW (Lower-Center: X in [354..504], Y in [19..294])
    ox_a, oy_a, sc_a = 429.0, 122.0, 0.072
    ax.text(429.0, 280.0, "FINAL ASSEMBLED 3D VIEW (NOM. 737* mm)",
            ha="center", va="center", fontsize=7.8, fontweight="bold", color=C_OUTLINE,
            bbox=dict(boxstyle="square,pad=0.22", facecolor="#F1F5F9", edgecolor="#CBD5E1", lw=0.7))

    # Floor shadow polygon under feet footprint
    sh_pts = [iso_project(x, y, 0.0, ox_a, oy_a, sc_a)
              for x, y in [(-720, -340), (720, -340), (720, 350), (-720, 350)]]
    ax.add_patch(Polygon(sh_pts, closed=True, facecolor="#E2E8F0", edgecolor="none", alpha=0.45, zorder=4))

    # Tier 1: Glides (Z = 0..18)
    asm_t1 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        for gy in FootSpec.GLIDE_Y:
            asm_t1.extend(make_cyl_faces(cx, gy, 0.0, 28.0, 18.0, "#475569", "#334155"))
    render_iso_faces(ax, asm_t1, ox_a, oy_a, sc_a, zorder_base=5)

    # Tier 2: Cast Foot Bases (Z = 18..64)
    asm_t2 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        asm_t2.extend(make_prism_faces([(cx + fx, fy) for fx, fy in f_loc], 18.0, 44.0, "#94A3B8", "#64748B", "#475569", lw=0.7))
        asm_t2.extend(make_box_faces(cx, COL_Y, 40.0, 92.0, 110.0, 24.0, "#CBD5E1", "#94A3B8", "#64748B", lw=0.75))
    render_iso_faces(ax, asm_t2, ox_a, oy_a, sc_a, zorder_base=8)

    # Tier 3: Synchronized 3-Stage Columns (Z = 50..689)
    asm_t3 = []
    for sgn in (-1, 1):
        cx = sgn * COL_X
        asm_t3.extend(make_box_faces(cx, COL_Y, 50.0, 70.0, 90.0, 450.0, "#E2E8F0", "#CBD5E1", "#94A3B8", lw=0.85))
        # Dark recessed inner motor/cable slot on inner face
        slot_x = cx - 35.0 if sgn > 0 else cx + 35.0
        asm_t3.extend(make_box_faces(slot_x, COL_Y, 270.0, 6.0, 34.0, 160.0, "#64748B", "#475569", "#334155", lw=0.55))
        asm_t3.extend(make_box_faces(cx, COL_Y, 500.0, 56.0, 76.0, 85.0, "#CBD5E1", "#94A3B8", "#64748B", lw=0.8))
        asm_t3.extend(make_box_faces(cx, COL_Y, 585.0, 42.0, 62.0, 98.0, "#F8FAFC", "#E2E8F0", "#CBD5E1", lw=0.8))
        asm_t3.extend(make_box_faces(cx, COL_Y, 683.0, 80.0, 110.0, 6.0, "#475569", "#334155", "#1E293B", lw=0.75))
    render_iso_faces(ax, asm_t3, ox_a, oy_a, sc_a, zorder_base=11)

    # Tier 4: Subframe, Electronics & Digital Handset tucked at Z = 657..705
    asm_t4 = []
    asm_t4.extend(make_box_faces(0.0, COL_Y, 663.0, BeamSpec.L_CLEAR, 120.0, 42.0, "#64748B", "#475569", "#334155", lw=0.7))
    for sgn in (-1, 1):
        asm_t4.extend(make_box_faces(sgn * COL_X, COL_Y, 665.0, 160.0, 500.0, 40.0, "#64748B", "#475569", "#334155", lw=0.75))
    asm_t4.extend(make_box_faces(0.0, -82.5, 657.0, 260.0, 115.0, 48.0, "#334155", "#1E293B", "#0F172A", lw=0.7))
    asm_t4.extend(make_box_faces(0.0, 166.0, 667.0, 320.0, 62.0, 38.0, "#475569", "#334155", "#1E293B", lw=0.7))
    # Front Digital Handset peeking below front convex rim (Z = 681..705)
    asm_t4.extend(make_box_faces(0.0, -322.0, 681.0, 155.0, 46.0, 24.0, "#1E293B", "#0F172A", "#020617", lw=0.75))
    render_iso_faces(ax, asm_t4, ox_a, oy_a, sc_a, zorder_base=15)

    # Amber LED display indicator on front face of Handset
    led_pts = [iso_project(x, -345.5, z, ox_a, oy_a, sc_a) for x, z in [(-20, 687), (20, 687), (20, 697), (-20, 697)]]
    ax.add_patch(Polygon(led_pts, closed=True, facecolor="#FACC15", edgecolor=C_OUTLINE, lw=0.45, zorder=19))

    # Tier 5: Curved 3-Instrument Tabletop (Z = 705..737)
    render_iso_faces(ax, make_prism_faces(top_pts_iso, 705.0, 737.0, "#F8FAFC", "#E5E7EB", "#CBD5E1", lw=0.95),
                     ox_a, oy_a, sc_a, zorder_base=20)
    asm_rim = [iso_project(x, y, 705.0, ox_a, oy_a, sc_a) for x, y in top_pts_iso]
    ax.plot([p[0] for p in asm_rim] + [asm_rim[0][0]], [p[1] for p in asm_rim] + [asm_rim[0][1]],
            color="#64748B", lw=1.1, zorder=24)

    # Project 3 dashed instrument zones on the top surface Z = 737.5
    for ix, iy, iw, id_ in [(-430, 15, 220, 280), (0, -10, 320, 360), (430, 25, 310, 350)]:
        z_pts = [iso_project(x, y, 737.5, ox_a, oy_a, sc_a)
                 for x, y in [(ix - iw / 2, iy - id_ / 2), (ix + iw / 2, iy - id_ / 2),
                              (ix + iw / 2, iy + id_ / 2), (ix - iw / 2, iy + id_ / 2)]]
        ax.add_patch(Polygon(z_pts, closed=True, facecolor="none", edgecolor="#64748B", lw=0.55, ls=LS_PHANTOM, zorder=25))

    # Assembled 3D View Clean Annotations
    for tgt3, lbl_xy, txt, ha_a in [
        ((0.0, 243.0, 737.0), (402.0, 232.0), "1499* W x 686* D", "right"),
        ((749.5, 0.0, 720.0), (470.0, 226.0), "3-INST CURVED TOP", "left"),
        ((-570.0, 40.0, 360.0), (376.0, 136.0), "737* NOM\n(584..1245*)", "right"),
        ((0.0, -345.0, 692.0), (434.0, 142.0), "4-MEM HANDSET", "right"),
        ((0.0, 40.0, 60.0), (429.0, 82.0), "ADA OPEN BASE (1070 CLEAR)", "center"),
    ]:
        tx_a, ty_a = iso_project(tgt3[0], tgt3[1], tgt3[2], ox_a, oy_a, sc_a)
        if ha_a == "center":
            ax.text(lbl_xy[0], lbl_xy[1], txt, ha="center", va="center", fontsize=5.3,
                    fontweight="bold", color=C_ADA_EDGE, zorder=26,
                    bbox=dict(boxstyle="square,pad=0.14", facecolor="#F0FDF4", edgecolor=C_ADA_EDGE, lw=0.5))
        else:
            ax.plot([tx_a, lbl_xy[0]], [ty_a, lbl_xy[1]], color=C_DIM, lw=0.6, zorder=26)
            ax.add_patch(Circle((tx_a, ty_a), 0.7, facecolor=C_DIM, edgecolor=C_DIM, zorder=27))
            ax.text(lbl_xy[0] + (1.2 if ha_a == "left" else -1.2), lbl_xy[1], txt,
                    ha=ha_a, va="center", fontsize=5.2, fontweight="bold", color=C_DIM, zorder=27,
                    bbox=dict(boxstyle="square,pad=0.12", facecolor=C_PAPER, edgecolor="none"))

    ax.text(429.0, 32.0, "ASSEMBLED FOOTPRINT: 1499* x 686* mm\nNET WEIGHT: 51.3* kg | MAX LOAD: 136* kg",
            ha="center", va="center", fontsize=5.4, fontweight="bold", color=C_OUTLINE, zorder=26,
            bbox=dict(boxstyle="square,pad=0.22", facecolor="#F8FAFC", edgecolor="#CBD5E1", lw=0.6))

    # 5. SECTION A-A: 3-STAGE LIFTING COLUMN DRIVE (X in [506..626], Scale 1:4.8 = 0.208)
    vp_sec = ViewPort(ax, ox=532.0, oy=46.0, scale=0.208)
    vp_sec.view_title(566.0, 280.0, "SECTION A-A: COLUMN DRIVE", "1:4.8")
    vp_sec.centerline(0, -15, 0, 845)

    vp_sec.rect(-45, 0, 90, 8, facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=1.0, hatch="///", zorder=6)
    vp_sec.rect(-45, 8, 3.0, 450, facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(42, 8, 3.0, 450, facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(-38, 183, 2.5, 440, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(35.5, 183, 2.5, 440, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(-31, 380, 2.5, 430, facecolor="#F1F5F9", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(28.5, 380, 2.5, 430, facecolor="#F1F5F9", edgecolor=C_OUTLINE, lw=0.85, hatch="///", zorder=6)
    vp_sec.rect(-55, 810, 110, 6, facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=1.0, hatch="///", zorder=6)

    for py_s, px_s in [(445, -42), (445, 38), (190, -42), (190, 38), (610, -35.5), (610, 31), (385, -35.5), (385, 31)]:
        vp_sec.rect(px_s, py_s, 4.0, 14.0, facecolor="#FDE047", edgecolor=C_OUTLINE, lw=0.55, zorder=7)
    vp_sec.rect(-28, 16, 56, 84, facecolor="#334155", edgecolor=C_OUTLINE, lw=0.85, zorder=7)
    vp_sec.rect(-24, 100, 48, 22, facecolor="#475569", edgecolor=C_OUTLINE, lw=0.75, zorder=7)
    vp_sec.rect(-14, 122, 28, 12, facecolor="#F59E0B", edgecolor=C_OUTLINE, lw=0.65, zorder=8)
    vp_sec.rect(-8, 134, 16, 400, facecolor="#E2E8F0", edgecolor=C_OUTLINE, lw=0.75, zorder=6)
    vp_sec.rect(-16, 183, 32, 20, facecolor="#D97706", edgecolor=C_OUTLINE, lw=0.75, zorder=7)
    vp_sec.rect(-5, 370, 10, 440, facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.75, zorder=7)
    vp_sec.rect(-13, 380, 26, 20, facecolor="#D97706", edgecolor=C_OUTLINE, lw=0.75, zorder=8)

    vp_sec.dim_v(0, 816, -55, -6.5, text="L_MID=816 (486..1146)", fontsize=5.8)
    vp_sec.dim_h(-45, 45, 0, -6.5, text="90.0 (S1)", fontsize=5.8)

    vp_sec.leader(0, 816, 553, 218, "TOP FLANGE 110x80", ha="left", fontsize=5.1)
    vp_sec.leader(30, 690, 553, 194, "STAGE 3 (62x42)", ha="left", fontsize=5.1)
    vp_sec.leader(13, 390, 553, 168, "Tr10x4 SPINDLE", ha="left", fontsize=5.1)
    vp_sec.leader(37, 500, 553, 144, "STAGE 2 (76x56)", ha="left", fontsize=5.1)
    vp_sec.leader(40, 452, 553, 122, "POM PADS (4 mm)", ha="left", fontsize=5.1)
    vp_sec.leader(8, 280, 553, 100, "Tr16x4 HOLLOW", ha="left", fontsize=5.1)
    vp_sec.leader(44, 240, 553, 78, "STAGE 1 (90x70)", ha="left", fontsize=5.1)
    vp_sec.leader(28, 60, 553, 56, "24V MOTOR+HALL", ha="left", fontsize=5.1)
    ax.text(566.0, 25.0, "STROKE: 660* (330+330) | OVLP: 110/100", ha="center", va="center",
            fontsize=5.2, fontweight="bold", color=C_DIM)

    # 6. MASTER BOM TABLE (Top-Right: X in [600..826], Y in [426..572])
    bom_headers = ["ITM", "PART NAME / DESCRIPTION", "QTY", "MATERIAL", "KEY DIMENSIONS (MM)", "MASS"]
    bom_widths = [10.0, 68.0, 10.0, 48.0, 74.0, 16.0]
    bom_rows = [[f"{b.item:02d}", b.name, str(b.qty), b.material, b.key_dims, f"{b.total_mass_kg:.2f}"] for b in BOM_ITEMS]
    bom_rows.append(["--", "TOTAL ASSEMBLED NET MASS", "32+", "COMPLETE SYSTEM", "1499* x 686* x 584..1245* MM", "51.30*"])
    draw_table(
        ax, x0=600.0, y_top=572.0, col_widths=bom_widths, row_h=7.3,
        headers=bom_headers, rows=bom_rows,
        col_aligns=["center", "left", "center", "left", "left", "right"],
        fontsize=5.6, title_bar="MASTER BILL OF MATERIALS (ITEMS 01 - 16)",
    )

    # 7. THREE CRITICAL MECHANICAL SECTIONS (Mid-Right: X in [630..826], Y in [264..418])
    vp_bb = ViewPort(ax, ox=666.0, oy=344.0, scale=0.57)
    vp_bb.view_title(666.0, 412.0, "SEC. B-B: COLUMN", "1:1.75")
    vp_bb.centerline(-55, 0, 55, 0)
    vp_bb.centerline(0, -45, 0, 45)
    for w, d, t, fc in [(90, 70, 3.0, "#CBD5E1"), (76, 56, 2.5, "#E2E8F0"), (62, 42, 2.5, "#F8FAFC")]:
        vp_bb.rect(-w / 2, -d / 2, w, d, facecolor=fc, edgecolor=C_OUTLINE, lw=1.0, zorder=5)
        vp_bb.rect(-w / 2 + t, -d / 2 + t, w - 2 * t, d - 2 * t, facecolor="#FFFFFF", edgecolor=C_OUTLINE, lw=0.7, zorder=6)
    for sx_p in (-35.0, 35.0):
        for sy_p in (-31.5, 27.5):
            vp_bb.rect(sx_p - 6, sy_p, 12, 4.0, facecolor="#FDE047", edgecolor=C_OUTLINE, lw=0.55, zorder=7)
    vp_bb.circle(0, 0, 8.0, facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=0.8, zorder=7)
    vp_bb.dim_h(-45, 45, 35, +11.5, text="90 (S1)", fontsize=5.8)
    vp_bb.dim_h(-31, 31, -21, -16.0, text="62 (S3)", fontsize=5.8)
    vp_bb.dim_v(-35, 35, -45, -7.5, text="70", fontsize=5.8)
    vp_bb.dim_v(-28, 28, 38, +10.5, text="56", fontsize=5.8)

    vp_cc = ViewPort(ax, ox=736.0, oy=332.0, scale=0.45)
    vp_cc.view_title(736.0, 412.0, "SEC. C-C: FOOT PKT", "1:2.2")
    vp_cc.poly([(-46, 0), (46, 0), (46, 46), (36, 46), (36, 32), (-36, 32), (-36, 46), (-46, 46)],
               facecolor="#CBD5E1", edgecolor=C_OUTLINE, lw=1.0, hatch="///", zorder=5)
    vp_cc.dim_h(-36, 36, 32, +6.5, text="72 PKT", fontsize=5.8)
    vp_cc.dim_h(-46, 46, 0, -6.5, text="92 BOSS", fontsize=5.8)
    vp_cc.dim_v(0, 32, 46, +5.5, text="32 SEAT", fontsize=5.8)

    vp_da = ViewPort(ax, ox=778.0, oy=334.0, scale=0.45)
    vp_da.view_title(794.0, 412.0, "DETAIL A: EDGE", "1:2.2")
    vp_da.rect(0, 0, 65, 32, facecolor="#E5E7EB", edgecolor=C_OUTLINE, lw=1.0, hatch="///", zorder=5)
    vp_da.poly([(0, 0), (-6, 6), (-6, 26), (0, 32)], facecolor="#94A3B8", edgecolor=C_OUTLINE, lw=1.0, zorder=6)
    vp_da.rect(36, 0, 12, 20, facecolor="#FBBF24", edgecolor=C_OUTLINE, lw=0.8, zorder=7)
    vp_da.rect(38, 0, 8, 17, facecolor="#FEF3C7", edgecolor=C_OUTLINE, lw=0.5, zorder=8)
    vp_da.dim_v(0, 32, 65, +5.5, text="32.0", fontsize=5.8)
    vp_da.dim_h(-6, 0, 32, +6.0, text="R6 PVC", fontsize=5.6)
    vp_da.leader(42, 10, 788.0, 306.0, "M8x20 INSERT", ha="left", fontsize=5.4)

    ax.add_patch(Rectangle((634.0, 264.0), 192.0, 26.0, facecolor="#F8FAFC", ec="#CBD5E1", lw=0.75, zorder=8))
    ax.text(730.0, 282.5, "SUBFRAME & FASTENER PITCH SUMMARY (MM):", ha="center", va="center",
            fontsize=5.8, fontweight="bold", color=C_DIM, zorder=9)
    ax.text(730.0, 275.0, "Part 02 Bracket: 500x160x40 (t=4+12 pad) | Top 4x Dia9 (420x100) | Col 4x Dia6.6 (80x50)",
            ha="center", va="center", fontsize=5.1, color=C_OUTLINE, zorder=9)
    ax.text(730.0, 268.5, "Part 03 Beam: 1140x120x42 (t=2.5, 3x Dia30) | Part 06 Foot: 640x92->66 | Glides: M10 (570 pitch)",
            ha="center", va="center", fontsize=5.1, color=C_OUTLINE, zorder=9)

    # 8. ELECTRICAL & PE GROUNDING SCHEMATIC (X in [636..826], Y in [168..254])
    sx0, sy0, sw, sh = 636.0, 168.0, 190.0, 86.0
    ax.add_patch(Rectangle((sx0, sy0), sw, sh, facecolor="#F8FAFC", ec=C_BORDER, lw=1.0, zorder=5))
    ax.add_patch(Rectangle((sx0, sy0 + sh - 8.0), sw, 8.0, facecolor="#1E293B", ec=C_BORDER, lw=0.8, zorder=6))
    ax.text(sx0 + sw / 2, sy0 + sh - 4.0, "ELECTRICAL POWER, SYNC & PE GROUNDING SCHEMATIC*",
            ha="center", va="center", fontsize=5.8, fontweight="bold", color="#FFFFFF", zorder=7)

    def blk(bx, by, bw, bh, txt, fc="#DBEAFE", tc=C_OUTLINE):
        ax.add_patch(Rectangle((bx, by), bw, bh, facecolor=fc, ec=C_OUTLINE, lw=0.9, zorder=8))
        ax.text(bx + bw / 2, by + bh / 2, txt, ha="center", va="center", fontsize=5.0, fontweight="bold", color=tc, zorder=9)

    blk(641, 224, 40, 18, "MAINS AC IN\n120/230 VAC*", fc="#FEE2E2")
    blk(691, 224, 48, 18, "PART 10\nPOWER STRIP (15A)", fc="#E0E7FF")
    blk(749, 226, 72, 16, "3x INSTRUMENT OUTLETS*\n(SLIT LAMP / AR / OCT)", fc="#F1F5F9")
    blk(691, 194, 52, 20, "PART 08\nCONTROL BOX (SMPS)\nANTI-COLLISION™", fc="#DBEAFE")
    blk(641, 194, 40, 18, "PART 09\n4-MEM HANDSET", fc="#FEF3C7")
    blk(753, 198, 32, 14, "LEFT COL\nM1 (24V)", fc="#DCFCE7")
    blk(790, 198, 32, 14, "RIGHT COL\nM2 (24V)", fc="#DCFCE7")
    blk(691, 172, 131, 14, "PE GROUND HARNESS (PART 12) -> BONDED TO BOTH BRACKETS (PART 02)*",
        fc="#DCFCE7", tc="#14532D")

    ax.plot([681, 691], [233, 233], color="#B91C1C", lw=1.2, zorder=8)
    ax.plot([739, 749], [234, 234], color="#B91C1C", lw=1.0, zorder=8)
    ax.plot([715, 715], [224, 214], color="#B91C1C", lw=1.0, zorder=8)
    ax.plot([681, 691], [203, 203], color="#1D4ED8", lw=1.0, zorder=8)
    ax.plot([743, 753], [206, 206], color="#0F172A", lw=1.0, zorder=8)
    ax.plot([743, 749, 749, 806, 806], [200, 200, 193, 193, 198], color="#0F172A", lw=1.0, zorder=8)
    ax.plot([681, 686, 686, 691], [226, 226, 179, 179], color="#16A34A", lw=1.2, ls="--", zorder=8)

    # 9. ASSEMBLY SEQUENCE & TORQUES BOX (X in [636..826], Y in [80..162])
    ax.add_patch(Rectangle((636.0, 80.0), 190.0, 82.0, facecolor="#F8FAFC", ec=C_BORDER, lw=1.0, zorder=10))
    ax.add_patch(Rectangle((636.0, 154.0), 190.0, 8.0, facecolor="#1E293B", ec=C_BORDER, lw=0.8, zorder=11))
    ax.text(731.0, 158.0, "ASSEMBLY SEQUENCE, TORQUE & VERTICAL STACK-UP", ha="center", va="center",
            fontsize=5.8, fontweight="bold", color="#FFFFFF", zorder=12)
    asm_lines = [
        "TOOLS: 4 mm & 5 mm Hex Wrenches, #2 Phillips Screwdriver (2 Persons Recommended).*",
        "1. Invert Tabletop (01) on soft mat. Remove 4x M8 screws (13) from Brackets (02); DO NOT",
        "   remove PE ground wire (12) from bracket M5 ground stud!*",
        "2. Attach Columns (05) to Brackets (02) w/ 8x M6x20 (14) [Torque: 9.5 N.m].",
        "3. Bolt Beam (03) & Brackets (02) to Tabletop (01) w/ 8x M8x20 + Washers (13) [22 N.m].*",
        "4. Mount Foot Bases (06) to Columns (05) w/ 8x M6x40 (15) [10 N.m]; fit Glides (07).*",
        "5. Mount Electronics (08,09,10), clamp cables (11), flip upright, test Anti-Collision™.*",
        "VERTICAL STACK-UP (MIN): 18(07) + 32(06) + 486(05) + 16(02) + 32(01) = 584.0* mm (MAX 1244)",
    ]
    for idx, ln in enumerate(asm_lines):
        col = "#B91C1C" if "DO NOT" in ln else (C_DIM if "VERTICAL" in ln else C_OUTLINE)
        fw = "bold" if ("DO NOT" in ln or "TOOLS:" in ln or "VERTICAL" in ln) else "normal"
        ax.text(638.5, 147.0 - idx * 8.4, ln, ha="left", va="center", fontsize=5.1, color=col, fontweight=fw, zorder=12)

    png_out = os.path.join(BASE_DIR, "AIT-350W_Master_Assembly_OneSheet.png")
    pdf_out = os.path.join(BASE_DIR, "AIT-350W_Master_Assembly_OneSheet.pdf")
    fig.savefig(png_out, dpi=200)
    fig.savefig(pdf_out)
    plt.close(fig)
    print(f"Saved One-Sheet PNG & PDF in {BASE_DIR}")


# ===========================================================================
# 5. PURE NATIVE AUTOCAD-2027-SAFE 1:1 MM DXF EXPORTER
# ===========================================================================
def _new_safe_dxf():
    doc = ezdxf.new("R2010", setup=True)
    doc.units = units.MM
    doc.header["$INSUNITS"] = 4
    doc.header["$MEASUREMENT"] = 1
    doc.header["$LUNITS"] = 2

    layers = [
        ("OUTLINE", 7, "CONTINUOUS", 35),
        ("HIDDEN", 8, "DASHED", 18),
        ("CENTER", 1, "CENTER", 15),
        ("HOLES", 3, "CONTINUOUS", 25),
        ("DIMENSIONS", 5, "CONTINUOUS", 18),
        ("TEXT", 2, "CONTINUOUS", 18),
        ("PHANTOM", 6, "DASHDOT", 15),
    ]
    for name, color, ltype, lw in layers:
        lt = ltype if ltype in doc.linetypes else "CONTINUOUS"
        if name in doc.layers:
            lyr = doc.layers.get(name)
            lyr.color = color
            lyr.dxf.linetype = lt
            lyr.dxf.lineweight = lw
        else:
            doc.layers.add(name, color=color, linetype=lt, lineweight=lw)
    return doc, doc.modelspace()


def _dxf_rect(msp, x0, y0, w, h, layer="OUTLINE"):
    msp.add_lwpolyline([(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)],
                       close=True, dxfattribs={"layer": layer})


def _dxf_text(msp, txt, x, y, height=24.0, rotation=0.0, layer="TEXT"):
    msp.add_text(txt, height=height, rotation=rotation, dxfattribs={"layer": layer}).set_placement(
        (x, y), align=TextEntityAlignment.MIDDLE_CENTER
    )


def _dxf_arrow(msp, tip_x, tip_y, dx_dir, dy_dir, size=14.0, layer="DIMENSIONS"):
    """Pure SOLID triangle arrowhead pointing toward (tip_x, tip_y) along (dx_dir, dy_dir)."""
    bx = tip_x - dx_dir * size
    by = tip_y - dy_dir * size
    hw = size * 0.28
    px, py = -dy_dir * hw, dx_dir * hw
    msp.add_solid([(tip_x, tip_y), (bx + px, by + py), (bx - px, by - py)], dxfattribs={"layer": layer})


def _dxf_h_dim(msp, x1, x2, y_ref, offset, label):
    """Pure LINE + SOLID + TEXT horizontal dimension (zero anonymous *D blocks)."""
    yd = y_ref + offset
    sgn = 1.0 if offset >= 0 else -1.0
    msp.add_line((x1, y_ref + 6.0 * sgn), (x1, yd + 12.0 * sgn), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x2, y_ref + 6.0 * sgn), (x2, yd + 12.0 * sgn), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x1, yd), (x2, yd), dxfattribs={"layer": "DIMENSIONS"})
    d = 1.0 if x2 >= x1 else -1.0
    _dxf_arrow(msp, x1, yd, -d, 0.0)
    _dxf_arrow(msp, x2, yd, d, 0.0)
    _dxf_text(msp, label, 0.5 * (x1 + x2), yd + 18.0 * sgn, height=20.0, layer="DIMENSIONS")


def _dxf_v_dim(msp, y1, y2, x_ref, offset, label):
    """Pure LINE + SOLID + TEXT vertical dimension (zero anonymous *D blocks)."""
    xd = x_ref + offset
    sgn = 1.0 if offset >= 0 else -1.0
    msp.add_line((x_ref + 6.0 * sgn, y1), (xd + 12.0 * sgn, y1), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((x_ref + 6.0 * sgn, y2), (xd + 12.0 * sgn, y2), dxfattribs={"layer": "DIMENSIONS"})
    msp.add_line((xd, y1), (xd, y2), dxfattribs={"layer": "DIMENSIONS"})
    d = 1.0 if y2 >= y1 else -1.0
    _dxf_arrow(msp, xd, y1, 0.0, -d)
    _dxf_arrow(msp, xd, y2, 0.0, d)
    _dxf_text(msp, label, xd - 18.0 if sgn < 0 else xd + 18.0, 0.5 * (y1 + y2),
              height=20.0, rotation=90.0, layer="DIMENSIONS")


def _dxf_tabletop_arcs(msp, ox=0.0, oy=0.0, layer="OUTLINE"):
    T = TabletopSpec
    a_f_deg = math.degrees(T.ANG_F)
    msp.add_arc((ox, oy + T.Y_CF), T.R_FRONT, 270.0 - a_f_deg, 270.0 + a_f_deg, dxfattribs={"layer": layer})
    a_fr_start = math.degrees(math.atan2(T.TF_Y - T.CF_Y, T.TF_X - T.CX)) % 360.0
    msp.add_arc((ox + T.CX, oy + T.CF_Y), T.R_CORNER, a_fr_start, 360.0, dxfattribs={"layer": layer})
    msp.add_line((ox + T.HALF_W, oy + T.CF_Y), (ox + T.HALF_W, oy + T.CR_Y), dxfattribs={"layer": layer})
    a_rr_end = math.degrees(math.atan2(T.TR_Y - T.CR_Y, T.TR_X - T.CX)) % 360.0
    msp.add_arc((ox + T.CX, oy + T.CR_Y), T.R_CORNER, 0.0, a_rr_end, dxfattribs={"layer": layer})
    a_r_deg = math.degrees(T.ANG_R)
    msp.add_arc((ox, oy + T.Y_CR), T.R_REAR, 270.0 - a_r_deg, 270.0 + a_r_deg, dxfattribs={"layer": layer})
    a_rl_start = math.degrees(math.atan2(T.TR_Y - T.CR_Y, -T.TR_X + T.CX)) % 360.0
    msp.add_arc((ox - T.CX, oy + T.CR_Y), T.R_CORNER, a_rl_start, 180.0, dxfattribs={"layer": layer})
    msp.add_line((ox - T.HALF_W, oy + T.CR_Y), (ox - T.HALF_W, oy + T.CF_Y), dxfattribs={"layer": layer})
    a_fl_end = math.degrees(math.atan2(T.TF_Y - T.CF_Y, -T.TF_X + T.CX)) % 360.0
    msp.add_arc((ox - T.CX, oy + T.CF_Y), T.R_CORNER, 180.0, a_fl_end, dxfattribs={"layer": layer})


def build_one_sheet_dxf():
    os.makedirs(CAD_DIR, exist_ok=True)
    doc, msp = _new_safe_dxf()

    # Zone 1: Top Plan centered at (0, 1750)
    ox_t, oy_t = 0.0, 1750.0
    _dxf_tabletop_arcs(msp, ox_t, oy_t, "OUTLINE")
    msp.add_line((ox_t - 820, oy_t), (ox_t + 820, oy_t), dxfattribs={"layer": "CENTER"})
    msp.add_line((ox_t, oy_t - 400), (ox_t, oy_t + 400), dxfattribs={"layer": "CENTER"})
    for sgn in (-1, 1):
        cx = ox_t + sgn * COL_X
        _dxf_rect(msp, cx - 80, oy_t + COL_Y - 250, 160, 500, "HIDDEN")
        _dxf_rect(msp, cx - 35, oy_t + COL_Y - 45, 70, 90, "HIDDEN")
        _dxf_rect(msp, cx - 46, oy_t - 310, 92, 640, "HIDDEN")
        for dx in (-50.0, 50.0):
            for yy in TabletopSpec.M8_INSERT_Y:
                msp.add_circle((cx + dx, oy_t + yy), 6.0, dxfattribs={"layer": "HOLES"})
    _dxf_rect(msp, -BeamSpec.L_CLEAR / 2, oy_t + COL_Y - 60, BeamSpec.L_CLEAR, 120, "HIDDEN")
    _dxf_rect(msp, -77.5, oy_t - 341, 155, 46, "OUTLINE")
    _dxf_rect(msp, -130, oy_t - 140, 260, 115, "HIDDEN")
    _dxf_rect(msp, -160, oy_t + 135, 320, 62, "HIDDEN")
    _dxf_h_dim(msp, -749.5, 749.5, oy_t + 343.0, +140.0, "1499.0* (59.0\")")
    _dxf_h_dim(msp, -COL_X, COL_X, oy_t + 343.0, +70.0, "1140.0")
    _dxf_v_dim(msp, oy_t - 343.0, oy_t + 343.0, -749.5, -130.0, "686.0* (27.0\")")
    _dxf_text(msp, "TOP PLAN VIEW (1:1 MM)", 0, oy_t + 560, height=30.0)

    # Zone 2: Front Elevation at Z = 0..1244
    msp.add_line((-860, 0), (860, 0), dxfattribs={"layer": "OUTLINE"})
    z_tbot = Z_TOP_SURF_NOM - 32.0
    z_bbot = z_tbot - 16.0
    for sgn in (-1, 1):
        cx = sgn * COL_X
        msp.add_line((cx, -40), (cx, 1300), dxfattribs={"layer": "CENTER"})
        _dxf_rect(msp, cx - 28, 0, 56, 18, "OUTLINE")
        _dxf_rect(msp, cx - 46, 18, 92, 46, "OUTLINE")
        _dxf_rect(msp, cx - 35, 50, 70, 450, "OUTLINE")
        _dxf_rect(msp, cx - 28, 500, 56, 80, "OUTLINE")
        _dxf_rect(msp, cx - 21, 580, 42, z_bbot - 580, "OUTLINE")
        _dxf_rect(msp, cx - 80, z_tbot - 40, 160, 40, "OUTLINE")
        _dxf_rect(msp, cx - 21, 536, 42, STACK_UP["column_stroke"], "PHANTOM")
    _dxf_rect(msp, -BeamSpec.L_CLEAR / 2, z_tbot - 42, BeamSpec.L_CLEAR, 42, "OUTLINE")
    _dxf_rect(msp, -749.5, z_tbot, 1499.0, 32.0, "OUTLINE")
    _dxf_rect(msp, -749.5, Z_TOP_SURF_MIN - 32, 1499.0, 32.0, "PHANTOM")
    _dxf_rect(msp, -749.5, Z_TOP_SURF_MAX - 32, 1499.0, 32.0, "PHANTOM")
    _dxf_h_dim(msp, -COL_X, COL_X, 0.0, -80.0, "1140.0")
    _dxf_h_dim(msp, -CLEAR_WHEELCHAIR_W / 2, CLEAR_WHEELCHAIR_W / 2, 0.0, -160.0, "1070.0 ADA")
    _dxf_v_dim(msp, 0.0, Z_TOP_SURF_MIN, -749.5, -90.0, "584.0* MIN")
    _dxf_v_dim(msp, 0.0, Z_TOP_SURF_NOM, -749.5, -175.0, "737.0* NOM")
    _dxf_v_dim(msp, 0.0, Z_TOP_SURF_MAX, -749.5, -260.0, "1244.0 (1245*) MAX")
    _dxf_text(msp, "FRONT ELEVATION (1:1 MM)", 0, 1340, height=30.0)

    # Zone 3: Right Side Elevation at X = 1750
    sx_s = 1750.0
    msp.add_line((sx_s - 420, 0), (sx_s + 420, 0), dxfattribs={"layer": "OUTLINE"})
    for gy in FootSpec.GLIDE_Y:
        _dxf_rect(msp, sx_s + gy - 28, 0, 56, 18, "OUTLINE")
    msp.add_lwpolyline([
        (sx_s - 310, 18), (sx_s + 330, 18), (sx_s + 330, 40),
        (sx_s + 100, 64), (sx_s - 20, 64), (sx_s - 310, 40)
    ], close=True, dxfattribs={"layer": "OUTLINE"})
    _dxf_rect(msp, sx_s + COL_Y - 45, 50, 90, 450, "OUTLINE")
    _dxf_rect(msp, sx_s + COL_Y - 38, 500, 76, 80, "OUTLINE")
    _dxf_rect(msp, sx_s + COL_Y - 31, 580, 62, z_bbot - 580, "OUTLINE")
    _dxf_rect(msp, sx_s - 343.0, z_tbot, 686.0, 32.0, "OUTLINE")
    _dxf_h_dim(msp, sx_s - 343.0, sx_s + 343.0, z_tbot + 32.0, +90.0, "686.0* DEPTH")
    _dxf_h_dim(msp, sx_s - 310.0, sx_s + 330.0, 0.0, -80.0, "640.0 FOOT")
    _dxf_text(msp, "RIGHT SIDE ELEVATION (1:1 MM)", sx_s, 1340, height=30.0)

    # Zone 4: Section A-A (50% stroke column) at X = 3000
    xs_c = 3000.0
    _dxf_rect(msp, xs_c - 45, 0, 90, 8, "OUTLINE")
    _dxf_rect(msp, xs_c - 45, 8, 90, 450, "OUTLINE")
    _dxf_rect(msp, xs_c - 38, 183, 76, 440, "OUTLINE")
    _dxf_rect(msp, xs_c - 31, 380, 62, 430, "OUTLINE")
    _dxf_rect(msp, xs_c - 55, 810, 110, 6, "OUTLINE")
    _dxf_rect(msp, xs_c - 28, 16, 56, 84, "HIDDEN")
    _dxf_rect(msp, xs_c - 8, 134, 16, 400, "HIDDEN")
    _dxf_rect(msp, xs_c - 5, 370, 10, 440, "HIDDEN")
    _dxf_v_dim(msp, 0, 816, xs_c + 55, +90.0, "816.0 (486..1146)")
    _dxf_text(msp, "SECTION A-A: LIFTING COLUMN (1:1 MM)", xs_c, 920, height=28.0)

    # Zone 5: Nested Cross-Section B-B, Foot Pocket C-C, Detail A
    for w, d, t in [(90, 70, 3.0), (76, 56, 2.5), (62, 42, 2.5)]:
        _dxf_rect(msp, xs_c - w / 2, 1750 - d / 2, w, d, "OUTLINE")
        _dxf_rect(msp, xs_c - w / 2 + t, 1750 - d / 2 + t, w - 2 * t, d - 2 * t, "OUTLINE")
    _dxf_text(msp, "SEC B-B: 90x70 / 76x56 / 62x42", xs_c, 1850, height=20.0)

    msp.add_lwpolyline([
        (xs_c - 46, 1450), (xs_c + 46, 1450), (xs_c + 46, 1496), (xs_c + 36, 1496),
        (xs_c + 36, 1482), (xs_c - 36, 1482), (xs_c - 36, 1496), (xs_c - 46, 1496)
    ], close=True, dxfattribs={"layer": "OUTLINE"})
    _dxf_text(msp, "SEC C-C: FOOT POCKET 92x72x14", xs_c, 1545, height=20.0)

    # Detail A edge & M8 insert at (3000, 1180)
    _dxf_rect(msp, xs_c, 1180, 65, 32, "OUTLINE")
    msp.add_lwpolyline([(xs_c, 1180), (xs_c - 6, 1186), (xs_c - 6, 1206), (xs_c, 1212)], close=True, dxfattribs={"layer": "OUTLINE"})
    _dxf_rect(msp, xs_c + 36, 1180, 12, 20, "HIDDEN")
    _dxf_text(msp, "DETAIL A: 32MM EDGE + M8 INSERT", xs_c + 30, 1250, height=18.0)

    # Zone 6: Final Assembled 3D Isometric Projection (1:1 Isometric MM at (1750, 1850))
    ox_d, oy_d = 1750.0, 1850.0

    def _dxf_iso_box(cx, cy, z0, wx, wy, hz, layer="OUTLINE"):
        hx, hy = wx / 2.0, wy / 2.0
        base = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
        b_pts = [iso_project(x, y, z0, ox_d, oy_d, 1.0) for x, y in base]
        t_pts = [iso_project(x, y, z0 + hz, ox_d, oy_d, 1.0) for x, y in base]
        msp.add_lwpolyline(t_pts, close=True, dxfattribs={"layer": layer})
        msp.add_lwpolyline(b_pts, close=True, dxfattribs={"layer": layer})
        for bp, tp in zip(b_pts, t_pts):
            msp.add_line(bp, tp, dxfattribs={"layer": layer})

    # Assembled Tabletop (Z = 705..737)
    t_poly = TabletopSpec.contour_points(n_arc=48, n_corner=12)
    msp.add_lwpolyline([iso_project(x, y, 737.0, ox_d, oy_d, 1.0) for x, y in t_poly],
                       close=True, dxfattribs={"layer": "OUTLINE"})
    msp.add_lwpolyline([iso_project(x, y, 705.0, ox_d, oy_d, 1.0) for x, y in t_poly],
                       close=True, dxfattribs={"layer": "OUTLINE"})
    # Front Handset (Z = 681..705)
    _dxf_iso_box(0.0, -322.0, 681.0, 155.0, 46.0, 24.0, "OUTLINE")
    # Columns, Foot Bases, Glides
    f_poly = foot_contour_points()
    for sgn in (-1, 1):
        cx = sgn * COL_X
        _dxf_iso_box(cx, COL_Y, 50.0, 70.0, 90.0, 450.0, "OUTLINE")
        _dxf_iso_box(cx, COL_Y, 500.0, 56.0, 76.0, 85.0, "OUTLINE")
        _dxf_iso_box(cx, COL_Y, 585.0, 42.0, 62.0, 104.0, "OUTLINE")
        msp.add_lwpolyline([iso_project(cx + fx, fy, 44.0, ox_d, oy_d, 1.0) for fx, fy in f_poly],
                           close=True, dxfattribs={"layer": "OUTLINE"})
        msp.add_lwpolyline([iso_project(cx + fx, fy, 18.0, ox_d, oy_d, 1.0) for fx, fy in f_poly],
                           close=True, dxfattribs={"layer": "OUTLINE"})
        for gy in FootSpec.GLIDE_Y:
            _dxf_iso_box(cx, gy, 0.0, 48.0, 48.0, 18.0, "OUTLINE")
    _dxf_text(msp, "ASSEMBLED 3D ISOMETRIC VIEW (NOM. 737* MM)", ox_d, oy_d + 1350.0, height=30.0)

    dxf_out = os.path.join(CAD_DIR, "AIT-350W_Master_Assembly_OneSheet.dxf")
    doc.saveas(dxf_out)

    # Audit & Tabletop BBOX verification (Top Plan only: X < 900, Y > 1350)
    d_chk = ezdxf.readfile(dxf_out)
    aud = d_chk.audit()
    assert len(aud.errors) == 0, f"DXF audit errors: {aud.errors}"

    msp_chk = d_chk.modelspace()
    pts = []
    for e in msp_chk.query('ARC[layer=="OUTLINE"]'):
        cx, cy = e.dxf.center.x, e.dxf.center.y
        r = e.dxf.radius
        a0, a1 = e.dxf.start_angle, e.dxf.end_angle
        if a1 < a0:
            a1 += 360.0
        for k in range(61):
            ang = math.radians(a0 + (a1 - a0) * k / 60.0)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    for e in msp_chk.query('LINE[layer=="OUTLINE"]'):
        if e.dxf.start.x < 900 and e.dxf.start.y > 1350 and e.dxf.end.y > 1350:
            pts.append((e.dxf.start.x, e.dxf.start.y))
            pts.append((e.dxf.end.x, e.dxf.end.y))
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    bw, bd = max(xs) - min(xs), max(ys) - min(ys)
    assert abs(bw - 1499.0) < 0.05 and abs(bd - 686.0) < 0.05, f"BBOX mismatch: {bw} x {bd}"
    print(f"Verified AutoCAD-safe One-Sheet DXF: {dxf_out}")
    print(f"  -> entities={len(msp_chk)} | layers={len(d_chk.layers)} | audit_errors={len(aud.errors)} | tabletop_bbox={bw:.3f} x {bd:.3f} mm")


def main():
    build_master_one_sheet()
    build_one_sheet_dxf()


if __name__ == "__main__":
    main()
