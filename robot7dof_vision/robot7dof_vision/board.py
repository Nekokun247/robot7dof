"""Bảng hiệu chuẩn: lưới marker ArUco in trên giấy, tự định nghĩa tọa độ từng góc.

Hệ tọa độ của bảng (board):
  - gốc O = góc dưới-trái (BL) của marker ở hàng dưới cùng, cột trái cùng (góc đen sắc nét,
    đo được bằng thước);
  - x theo mũi tên X in trên giấy (sang phải), y theo mũi tên Y (lên trên), z hướng ra khỏi
    mặt giấy (về phía camera). Đơn vị mm.
Hàng r = 0 là hàng trên cùng khi nhìn tờ giấy đúng chiều chữ.
"""
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
import yaml

PAGES_MM = {"A4": (297.0, 210.0), "A3": (420.0, 297.0)}  # khổ ngang (rộng, cao)


@dataclass
class BoardSpec:
    dictionary: str = "DICT_4X4_50"
    cols: int = 4
    rows: int = 3
    marker_mm: float = 60.0
    gap_mm: float = 30.0
    marker_x_mm: Optional[float] = None
    marker_y_mm: Optional[float] = None
    gap_x_mm: Optional[float] = None
    gap_y_mm: Optional[float] = None
    first_id: int = 0
    page: str = "A3"

    @property
    def sx(self):
        return self.marker_mm if self.marker_x_mm is None else self.marker_x_mm

    @property
    def sy(self):
        return self.marker_mm if self.marker_y_mm is None else self.marker_y_mm

    @property
    def gx(self):
        return self.gap_mm if self.gap_x_mm is None else self.gap_x_mm

    @property
    def gy(self):
        return self.gap_mm if self.gap_y_mm is None else self.gap_y_mm

    @property
    def pitch_x(self):
        return self.sx + self.gx

    @property
    def pitch_y(self):
        return self.sy + self.gy

    @property
    def pitch(self):
        return self.marker_mm + self.gap_mm

    @property
    def ids(self):
        return list(range(self.first_id, self.first_id + self.cols * self.rows))

    def rc(self, marker_id):
        k = marker_id - self.first_id
        return k // self.cols, k % self.cols

    def corners_mm(self, marker_id):
        """4 góc TL, TR, BR, BL (đúng thứ tự ArUco trả về) trong hệ board, mm, z = 0."""
        r, c = self.rc(marker_id)
        x = c * self.pitch_x
        y = (self.rows - 1 - r) * self.pitch_y + self.sy
        return np.array([
            [x, y, 0],
            [x + self.sx, y, 0],
            [x + self.sx, y - self.sy, 0],
            [x, y - self.sy, 0],
        ], dtype=float)

    def center_mm(self):
        w = (self.cols - 1) * self.pitch_x + self.sx
        h = (self.rows - 1) * self.pitch_y + self.sy
        return np.array([w / 2, h / 2, 0.0])


@dataclass
class VerifySpec:
    dictionary: str = "DICT_4X4_50"
    ids: list = field(default_factory=lambda: [40, 41, 42, 43])
    marker_mm: float = 40.0


def load_config(path):
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    b = cfg.get("board", {})
    board = BoardSpec(
        dictionary=b.get("dictionary", "DICT_4X4_50"),
        cols=int(b.get("cols", 4)),
        rows=int(b.get("rows", 3)),
        marker_mm=float(b.get("marker_mm", 60.0)),
        gap_mm=float(b.get("gap_mm", 30.0)),
        marker_x_mm=float(b["marker_x_mm"]) if b.get("marker_x_mm") is not None else None,
        marker_y_mm=float(b["marker_y_mm"]) if b.get("marker_y_mm") is not None else None,
        gap_x_mm=float(b["gap_x_mm"]) if b.get("gap_x_mm") is not None else None,
        gap_y_mm=float(b["gap_y_mm"]) if b.get("gap_y_mm") is not None else None,
        first_id=int(b.get("first_id", 0)),
        page=str(b.get("page", "A3")),
    )
    v = cfg.get("verify", {})
    verify = VerifySpec(
        dictionary=v.get("dictionary", board.dictionary),
        ids=[int(i) for i in v.get("ids", [40, 41, 42, 43])],
        marker_mm=float(v.get("marker_mm", 40.0)),
    )
    return cfg, board, verify


# ----------------------------------------------------------------------------- in ấn
def _font(px):
    from PIL import ImageFont
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
              "/usr/share/fonts/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(p, px)
        except OSError:
            pass
    try:
        return ImageFont.load_default(size=px)
    except TypeError:
        return ImageFont.load_default()


def _arrow(draw, p0, p1, w, head):
    import math
    draw.line([p0, p1], fill=0, width=w)
    ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    a1, a2 = ang + math.radians(150), ang - math.radians(150)
    draw.polygon([p1,
                  (p1[0] + head * math.cos(a1), p1[1] + head * math.sin(a1)),
                  (p1[0] + head * math.cos(a2), p1[1] + head * math.sin(a2))], fill=0)


def render_board(spec: BoardSpec, dpi=300):
    """Ảnh PIL (mode L) của bảng, đúng kích thước thật khi in 100 %."""
    from PIL import Image, ImageDraw
    from .aruco_compat import get_dictionary, marker_image

    pw, ph = PAGES_MM[spec.page]
    k = dpi / 25.4
    W, H = int(round(pw * k)), int(round(ph * k))
    img = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(img)
    dic = get_dictionary(spec.dictionary)

    gw = (spec.cols - 1) * spec.pitch + spec.marker_mm
    gh = (spec.rows - 1) * spec.pitch + spec.marker_mm
    if gw + 40 > pw or gh + 30 > ph:
        raise ValueError(f"lưới {gw:.0f}x{gh:.0f} mm không vừa khổ {spec.page}")
    left = (pw - gw) / 2
    top = (ph - gh) / 2
    side = int(round(spec.marker_mm * k))
    for mid in spec.ids:
        r, c = spec.rc(mid)
        x = int(round((left + c * spec.pitch) * k))
        y = int(round((top + r * spec.pitch) * k))
        img.paste(Image.fromarray(marker_image(dic, mid, side)), (x, y))

    # gốc O và hai mũi tên trục, vẽ ngoài vùng marker
    ox, oy = left * k, (top + gh) * k
    lw = max(2, int(round(0.4 * k)))
    d.line([(ox - 12 * k, oy), (ox - 2 * k, oy)], fill=0, width=lw)
    d.line([(ox, oy + 2 * k), (ox, oy + 12 * k)], fill=0, width=lw)
    _arrow(d, (ox, oy + 8 * k), (ox + 60 * k, oy + 8 * k), lw, 4 * k)
    _arrow(d, (ox - 8 * k, oy), (ox - 8 * k, oy - 60 * k), lw, 4 * k)
    f_big, f_small = _font(int(6 * k)), _font(int(3.2 * k))
    d.text((ox + 63 * k, oy + 5 * k), "X", fill=0, font=f_big)
    d.text((ox - 11 * k, oy - 70 * k), "Y", fill=0, font=f_big)
    d.text((ox - 6 * k, oy + 13 * k), "O", fill=0, font=f_big)
    info = (f"robot7dof calib | {spec.dictionary} | ids {spec.ids[0]}-{spec.ids[-1]} | "
            f"marker {spec.marker_mm:.1f} mm | pitch {spec.pitch:.1f} mm | "
            f"in 100% (actual size), do lai canh marker sau khi in")
    d.text((left * k, max(2 * k, (top - 9) * k)), info, fill=0, font=f_small)
    return img


def render_verify(spec: VerifySpec, dpi=300):
    """Tờ A4 dọc, 4 marker kiểm chứng, có vạch tâm ở 4 phía và đường cắt."""
    from PIL import Image, ImageDraw
    from .aruco_compat import get_dictionary, marker_image

    pw, ph = 210.0, 297.0
    k = dpi / 25.4
    img = Image.new("L", (int(round(pw * k)), int(round(ph * k))), 255)
    d = ImageDraw.Draw(img)
    dic = get_dictionary(spec.dictionary)
    side = int(round(spec.marker_mm * k))
    f = _font(int(4 * k))
    cells = [(pw / 4, ph / 4), (3 * pw / 4, ph / 4), (pw / 4, 3 * ph / 4), (3 * pw / 4, 3 * ph / 4)]
    lw = max(2, int(round(0.3 * k)))
    for mid, (cx, cy) in zip(spec.ids, cells):
        x0 = int(round((cx - spec.marker_mm / 2) * k))
        y0 = int(round((cy - spec.marker_mm / 2) * k))
        img.paste(Image.fromarray(marker_image(dic, mid, side)), (x0, y0))
        h = spec.marker_mm / 2
        for (a, b) in [((cx, cy - h - 3), (cx, cy - h - 13)), ((cx, cy + h + 3), (cx, cy + h + 13)),
                       ((cx - h - 3, cy), (cx - h - 13, cy)), ((cx + h + 3, cy), (cx + h + 13, cy))]:
            d.line([(a[0] * k, a[1] * k), (b[0] * k, b[1] * k)], fill=0, width=lw)
        d.text(((cx - 14) * k, (cy + h + 16) * k), f"id {mid}  {spec.marker_mm:.0f} mm", fill=0, font=f)
    for x in (pw / 2,):
        for yy in range(0, int(ph), 6):
            d.line([(x * k, yy * k), (x * k, (yy + 3) * k)], fill=128, width=1)
    for y in (ph / 2,):
        for xx in range(0, int(pw), 6):
            d.line([(xx * k, y * k), ((xx + 3) * k, y * k)], fill=128, width=1)
    return img