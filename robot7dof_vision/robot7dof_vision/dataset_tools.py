"""Công cụ cho tập ảnh YOLO-seg (tài liệu YOLO, bước 5–6). Không cần camera.

    ros2 run robot7dof_vision prelabel --ros-args -p model:=runs/segment/nhap/weights/best.pt \\
        -p images:=$HOME/datasets/vat_gap/raw -p conf:=0.25
    ros2 run robot7dof_vision check_labels --ros-args -p root:=$HOME/datasets/vat_gap/raw
    ros2 run robot7dof_vision split_dataset --ros-args -p root:=$HOME/datasets/vat_gap \\
        -p val:="[s07]" -p test:="[s08]" -p names:="[tru_tron, hop_vuong]"

Cấu trúc: <root>/raw/<phiên>/<ảnh>.png + nhãn cạnh ảnh, là một trong hai loại:
  <ảnh>.json  X-AnyLabeling tự lưu khi gán (đọc thẳng, KHÔNG cần xuất ra YOLO; X-AnyLabeling 4 cũng không cho xuất vào thư mục ảnh)
  <ảnh>.txt   nhãn YOLO-seg
Có cả hai thì dùng .json. Tên lớp lấy từ -p names hoặc <root>/raw/classes.txt (mỗi dòng một tên, đúng thứ tự).
Ảnh nền (không có vật gắp) cần nhãn rỗng: phím n của capture_dataset, hoặc file .txt rỗng, hoặc .json không còn hình nào. Ảnh không
có file nhãn là "chưa gán nhãn" và không được đưa vào tập huấn luyện.
"""
import json
import os
import shutil
import sys
from collections import Counter, defaultdict

import cv2
import numpy as np

from .targets import read_xlabel_json, read_yolo_seg, simplify_poly, write_xlabel_json, write_yolo_seg

IMG_EXT = (".png", ".jpg", ".jpeg", ".bmp")
PALETTE = [(80, 200, 255), (255, 170, 40), (120, 255, 120), (255, 90, 200), (90, 90, 255), (255, 255, 90)]


# ----------------------------------------------------------------------------- lõi (kiểm thử được)
def list_images(root):
    out = []
    for dp, dn, fn in os.walk(root):
        dn[:] = sorted(d for d in dn if not d.startswith("_"))      # bỏ _preview ...
        out += [os.path.join(dp, f) for f in sorted(fn) if f.lower().endswith(IMG_EXT)]
    return out


def label_path(img):
    return os.path.splitext(img)[0] + ".txt"


def json_path(img):
    return os.path.splitext(img)[0] + ".json"


def has_label(img):
    return os.path.isfile(json_path(img)) or os.path.isfile(label_path(img))


def json_labels(root):
    """Các tên lớp xuất hiện trong nhãn X-AnyLabeling dưới root (đã sắp xếp)."""
    out = set()
    for img in list_images(root):
        try:
            with open(json_path(img), encoding="utf-8") as f:
                out |= {str(s.get("label", "")).strip() for s in json.load(f).get("shapes") or []}
        except (OSError, ValueError):
            pass
    return sorted(out)


def read_label(img, names, w, h):
    """Nhãn của một ảnh: (danh sách [(lớp, đa giác điểm ảnh)], [lỗi]); (None, []) nếu chưa gán."""
    jp, tp = json_path(img), label_path(img)
    if os.path.isfile(jp):
        try:
            return read_xlabel_json(jp, names or [])
        except (ValueError, TypeError, AttributeError) as e:
            return [], [f"file nhãn .json hỏng: {e}"]
    if not os.path.isfile(tp):
        return None, []
    items = read_yolo_seg(tp, w, h)
    bad = ["dòng nhãn lỗi (không đọc được số)" for c, _ in items if c < 0]
    return [it for it in items if it[0] >= 0], bad


def session_of(img, raw_root):
    rel = os.path.relpath(img, raw_root)
    parts = rel.split(os.sep)
    return parts[0] if len(parts) > 1 else "(goc)"


def read_names(*candidates):
    """Tên lớp từ data.yaml (names) hoặc classes.txt (mỗi dòng một tên). Trả về list hoặc None."""
    for p in candidates:
        if not p or not os.path.isfile(p):
            continue
        if p.endswith(".txt"):
            with open(p, encoding="utf-8") as f:
                names = [s.strip() for s in f if s.strip()]
            if names:
                return names
        else:
            import yaml
            with open(p, encoding="utf-8") as f:
                d = yaml.safe_load(f) or {}
            n = d.get("names")
            if isinstance(n, dict):
                return [n[k] for k in sorted(n)]
            if isinstance(n, list):
                return n
    return None


def check_dataset(raw_root, names=None, min_side_px=10, max_side_px=250, preview_dir=None):
    """Soát nhãn. Trả về dict: counts[phiên][lớp], unlabeled, background, problems [(ảnh, mô tả)]."""
    counts = defaultdict(Counter)
    images_per = Counter()
    unlabeled, background, problems = [], [], []
    nc = len(names) if names else None
    for img in list_images(raw_root):
        s = session_of(img, raw_root)
        images_per[s] += 1
        if not has_label(img):
            unlabeled.append(img)
            continue
        im = cv2.imread(img, cv2.IMREAD_COLOR)
        if im is None:
            problems.append((img, "không mở được ảnh"))
            continue
        h, w = im.shape[:2]
        items, bad = read_label(img, names, w, h)
        problems += [(img, m) for m in bad]
        if not items and not bad:
            background.append(img)
        for c, poly in items:
            if nc is not None and c >= nc:
                problems.append((img, f"số lớp {c} ngoài phạm vi 0..{nc - 1}"))
            if len(poly) < 3:
                problems.append((img, f"đa giác lớp {c} chỉ có {len(poly)} đỉnh"))
                continue
            x, y, bw, bh = cv2.boundingRect(np.round(poly).astype(np.int32))
            side = max(bw, bh)
            if side < min_side_px:
                problems.append((img, f"vật lớp {c} quá nhỏ ({side} px)"))
            elif side > max_side_px:
                problems.append((img, f"vật lớp {c} quá lớn ({side} px) - viền vẽ nhầm?"))
            counts[s][c] += 1
        if preview_dir:
            for c, poly in items:
                if len(poly) < 3:
                    continue
                col = PALETTE[c % len(PALETTE)]
                pts = np.round(poly).astype(np.int32)
                cv2.polylines(im, [pts], True, col, 2, cv2.LINE_AA)
                nm = names[c] if names and c < len(names) else str(c)
                cv2.putText(im, nm, (int(pts[:, 0].min()), int(max(pts[:, 1].min() - 5, 12))),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1, cv2.LINE_AA)
            out = os.path.join(preview_dir, s, os.path.splitext(os.path.basename(img))[0] + ".jpg")
            os.makedirs(os.path.dirname(out), exist_ok=True)
            cv2.imwrite(out, im, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return {"counts": counts, "images": images_per, "unlabeled": unlabeled, "background": background,
            "problems": problems}


def _img_size(path):
    im = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    return im.shape[:2]


def format_report(rep, names=None):
    counts = rep["counts"]
    classes = sorted({c for s in counts.values() for c in s})
    nm = (lambda c: names[c] if names and 0 <= c < len(names) else str(c))
    lines = ["phiên      ảnh  " + "  ".join(f"{nm(c):>14}" for c in classes)]
    tot = Counter()
    for s in sorted(rep["images"]):
        tot.update(counts[s])
        lines.append(f"{s:<9} {rep['images'][s]:>4}  " + "  ".join(f"{counts[s][c]:>14}" for c in classes))
    lines.append(f"{'tổng':<9} {sum(rep['images'].values()):>4}  " + "  ".join(f"{tot[c]:>14}" for c in classes))
    lines.append(f"ảnh nền (nhãn rỗng): {len(rep['background'])}; chưa gán nhãn: {len(rep['unlabeled'])}")
    few = [nm(c) for c in classes if tot[c] < 150]
    if few:
        lines.append(f"lớp ít hơn 150 vật (nên chụp/gán thêm): {', '.join(few)}")
    if rep["unlabeled"]:
        lines.append("  chưa gán: " + ", ".join(os.path.basename(i) for i in rep["unlabeled"][:10])
                     + (" ..." if len(rep["unlabeled"]) > 10 else ""))
    if rep["problems"]:
        lines.append(f"{len(rep['problems'])} lỗi:")
        lines += [f"  {os.path.basename(i)}: {m}" for i, m in rep["problems"][:50]]
        if len(rep["problems"]) > 50:
            lines.append(f"  ... và {len(rep['problems']) - 50} lỗi khác")
    return "\n".join(lines)


def split_dataset(root, val, test, names, link=True):
    """raw/<phiên> -> images|labels/{train,val,test} theo phiên + data.yaml. Trả về dict đếm số ảnh.
    Nhãn hỏng ở bất kỳ ảnh nào thì báo lỗi và không đụng tới tập đang có."""
    raw = os.path.join(root, "raw")
    val, test = set(val), set(test)
    if val & test:
        raise ValueError(f"phiên vừa ở val vừa ở test: {sorted(val & test)}")
    sessions = sorted(d for d in os.listdir(raw) if os.path.isdir(os.path.join(raw, d)) and not d.startswith("_"))
    missing = (val | test) - set(sessions)
    if missing:
        raise ValueError(f"không có phiên {sorted(missing)} trong {raw} (có: {sessions})")
    todo, skipped, bad = [], 0, []
    for s in sessions:
        for img in list_images(os.path.join(raw, s)):
            if not has_label(img):
                skipped += 1
                continue
            h, w = _img_size(img)
            items, errs = read_label(img, names, w, h)
            errs += [f"số lớp {c} ngoài phạm vi 0..{len(names) - 1}" for c, _ in items if c >= len(names)]
            bad += [f"{os.path.basename(img)}: {m}" for m in errs]
            todo.append((s, img, items, w, h))
    if bad:
        raise ValueError(f"{len(bad)} nhãn hỏng, sửa rồi chạy lại (xem bằng check_labels):\n  " + "\n  ".join(bad[:10]))
    for part in ("images", "labels"):
        for sp in ("train", "val", "test"):
            d = os.path.join(root, part, sp)
            if os.path.isdir(d):
                shutil.rmtree(d)
            os.makedirs(d)
    n = Counter()
    for s, img, items, w, h in todo:
        sp = "val" if s in val else "test" if s in test else "train"
        base = f"{s}_{os.path.basename(img)}" if not os.path.basename(img).startswith(s) else os.path.basename(img)
        dst_i = os.path.join(root, "images", sp, base)
        if link:
            os.symlink(os.path.abspath(img), dst_i)
        else:
            shutil.copy2(img, dst_i)
        write_yolo_seg(os.path.join(root, "labels", sp, os.path.splitext(base)[0] + ".txt"), items, w, h)
        n[sp] += 1
    with open(os.path.join(root, "data.yaml"), "w", encoding="utf-8") as f:
        f.write(f"path: {os.path.abspath(root)}\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n")
        for i, nm in enumerate(names):
            f.write(f"  {i}: {nm}\n")
    n["skipped"] = skipped
    return n


def prelabel_image(model, img_path, conf, imgsz, device):
    """Cho mô hình gán trước một ảnh; trả về [(lớp, đa giác điểm ảnh)]."""
    r = model.predict(img_path, conf=conf, imgsz=imgsz, device=device, retina_masks=True, verbose=False)[0]
    if r.masks is None:
        return []
    cls = r.boxes.cls.cpu().numpy().astype(int)
    return [(int(c), simplify_poly(p, 1.0)) for c, p in zip(cls, r.masks.xy) if len(p) >= 3]


# ----------------------------------------------------------------------------- tham số ROS
def ros_params(node_name, defaults):
    """Đọc tham số --ros-args -p ... rồi đóng node (các công cụ này không cần chạy liên tục)."""
    import rclpy
    from rclpy.node import Node
    rclpy.init(args=sys.argv)
    n = Node(node_name)
    out = {}
    for k, v in defaults.items():
        n.declare_parameter(k, v)
        out[k] = n.get_parameter(k).value
    n.destroy_node()
    rclpy.try_shutdown()
    return out


def _expand(p):
    return os.path.abspath(os.path.expanduser(p))


# ----------------------------------------------------------------------------- điểm vào
def main_prelabel(args=None):
    p = ros_params("prelabel", {"model": "", "images": os.path.expanduser("~/datasets/vat_gap/raw"),
                                "conf": 0.25, "imgsz": 1280, "device": "0", "overwrite": False})
    if not p["model"] or not os.path.isfile(_expand(p["model"])):
        print(f"không thấy mô hình '{p['model']}' (-p model:=.../best.pt)")
        return 1
    try:
        from .yolo_env import import_yolo
        YOLO = import_yolo()
    except ImportError as e:
        print(e)
        return 1
    model = YOLO(_expand(p["model"]), task="segment")
    root = _expand(p["images"])
    imgs = list_images(root)
    todo = [i for i in imgs if p["overwrite"] or not has_label(i)]
    print(f"{len(imgs)} ảnh, {len(todo)} ảnh cần gán trước (bỏ qua ảnh đã có nhãn)", flush=True)
    n_obj = 0
    for k, img in enumerate(todo, 1):
        items = prelabel_image(model, img, float(p["conf"]), int(p["imgsz"]), str(p["device"]))
        if items:                                        # không thấy gì: để trống cho người gán
            h, w = _img_size(img)
            write_xlabel_json(json_path(img), items, model.names, w, h, os.path.basename(img))
            n_obj += len(items)
        if k % 50 == 0:
            print(f"  {k}/{len(todo)}", flush=True)
    cls_file = os.path.join(root, "classes.txt")
    if not os.path.isfile(cls_file):
        with open(cls_file, "w", encoding="utf-8") as f:
            f.write("\n".join(model.names[i] for i in sorted(model.names)) + "\n")
    print(f"xong: {n_obj} vật được gán trước. Mở thư mục ảnh bằng X-AnyLabeling để SOÁT TỪNG ẢNH rồi mới huấn luyện")
    return 0


def main_check(args=None):
    p = ros_params("check_labels", {"root": os.path.expanduser("~/datasets/vat_gap/raw"), "names": [""],
                                    "min_side_px": 10, "max_side_px": 250, "preview": True})
    root = _expand(p["root"])
    names = [n for n in p["names"] if n] or read_names(os.path.join(root, "classes.txt"),
                                                       os.path.join(root, "..", "data.yaml"))
    found = json_labels(root)
    if not names and found:
        names = found
        print(f"CHÚ Ý: chưa có {os.path.join(root, 'classes.txt')}; tạm dùng các tên thấy trong nhãn: {found}")
    prev = os.path.join(root, "_preview") if p["preview"] else None
    rep = check_dataset(root, names, int(p["min_side_px"]), int(p["max_side_px"]), prev)
    print(format_report(rep, names))
    if prev:
        print(f"ảnh vẽ chồng nhãn: {prev}")
    return 1 if rep["problems"] else 0


def main_split(args=None):
    p = ros_params("split_dataset", {"root": os.path.expanduser("~/datasets/vat_gap"), "val": [""], "test": [""],
                                     "names": [""], "link": True})
    root = _expand(p["root"])
    names = [n for n in p["names"] if n] or read_names(os.path.join(root, "raw", "classes.txt"))
    if not names:
        print("cần tên lớp: -p names:=\"[ten_lop_0, ten_lop_1, ...]\" (đúng thứ tự số lớp đã gán)")
        return 1
    try:
        n = split_dataset(root, [s for s in p["val"] if s], [s for s in p["test"] if s], names, bool(p["link"]))
    except ValueError as e:
        print(f"lỗi: {e}")
        return 1
    print(f"train {n['train']} · val {n['val']} · test {n['test']} ảnh; bỏ {n['skipped']} ảnh chưa gán nhãn")
    print(f"đã ghi {os.path.join(root, 'data.yaml')}")
    if not n["val"] or not n["test"]:
        print("CHÚ Ý: val hoặc test rỗng (-p val:=\"[s07]\" -p test:=\"[s08]\")")
    return 0
