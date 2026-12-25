"""Nhãn X-AnyLabeling (.json cạnh ảnh) đi thẳng vào check_labels / split_dataset; bộ lọc ảnh trùng của capture_dataset."""
import json
import os

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from robot7dof_vision import dataset_tools as dt  # noqa: E402
from robot7dof_vision.targets import read_xlabel_json, read_yolo_seg, write_xlabel_json  # noqa: E402

SQ = np.array([[100, 100], [140, 100], [140, 140], [100, 140]], float)


def add(root, s, k, label=None, items=()):
    d = root / "raw" / s
    d.mkdir(parents=True, exist_ok=True)
    img = str(d / f"{s}_{k:04d}.png")
    cv2.imwrite(img, np.zeros((720, 1280, 3), np.uint8))
    if label == "json":
        write_xlabel_json(dt.json_path(img), items, ["hop", "tru"], 1280, 720, os.path.basename(img))
    elif label == "txt":
        open(dt.label_path(img), "w").close()
    return img


def edit(img, fn):
    with open(dt.json_path(img)) as f:
        d = json.load(f)
    fn(d)
    with open(dt.json_path(img), "w") as f:
        json.dump(d, f)


def test_json_labels_through_check_and_split(tmp_path):
    a = add(tmp_path, "s01", 1, "json", [(0, SQ), (1, SQ + 200)])
    add(tmp_path, "s01", 2, "txt")                       # ảnh nền: phím n
    add(tmp_path, "s02", 1, "json")                      # xoá hết hình trong X-AnyLabeling: ảnh nền
    add(tmp_path, "s03", 1, "json", [(1, SQ)])
    add(tmp_path, "s03", 2)                              # chưa gán
    names = ["hop", "tru"]
    rep = dt.check_dataset(str(tmp_path / "raw"), names)
    assert not rep["problems"] and len(rep["background"]) == 2 and len(rep["unlabeled"]) == 1
    assert rep["counts"]["s01"] == {0: 1, 1: 1}
    n = dt.split_dataset(str(tmp_path), ["s02"], ["s03"], names)
    assert (n["train"], n["val"], n["test"], n["skipped"]) == (2, 1, 1, 1)
    got = read_yolo_seg(str(tmp_path / "labels/train/s01_0001.txt"), 1280, 720)
    assert [c for c, _ in got] == [0, 1] and np.allclose(got[0][1], SQ, atol=0.01)
    assert os.path.getsize(tmp_path / "labels/val/s02_0001.txt") == 0
    assert dt.json_labels(str(tmp_path / "raw")) == names
    with open(dt.label_path(a), "w") as f:               # có cả .txt cũ: .json (bản sửa sau cùng) thắng
        f.write("0 0.1 0.1 0.2 0.1 0.2 0.2\n")
    assert len(dt.read_label(a, names, 1280, 720)[0]) == 2


@pytest.mark.parametrize("change, word", [
    (lambda d: d["shapes"][0].update(label="Hop"), "Hop"),
    (lambda d: d["shapes"][0].update(shape_type="rectangle"), "rectangle"),
])
def test_bad_json_is_reported_and_split_keeps_old_set(tmp_path, change, word):
    add(tmp_path, "s01", 1, "json", [(0, SQ)])
    b = add(tmp_path, "s02", 1, "json", [(0, SQ)])
    dt.split_dataset(str(tmp_path), ["s02"], [], ["hop"])
    edit(b, change)
    rep = dt.check_dataset(str(tmp_path / "raw"), ["hop"])
    assert len(rep["problems"]) == 1 and word in rep["problems"][0][1] and not rep["background"]
    with pytest.raises(ValueError, match=word):
        dt.split_dataset(str(tmp_path), ["s02"], [], ["hop"])
    assert (tmp_path / "labels/train/s01_0001.txt").exists()
    with open(dt.json_path(b), "w") as f:
        f.write("{hỏng")
    assert "hỏng" in dt.check_dataset(str(tmp_path / "raw"), ["hop"])["problems"][0][1]


def test_roundtrip_json(tmp_path):
    p = str(tmp_path / "a.json")
    write_xlabel_json(p, [(1, SQ)], {0: "hop", 1: "tru"}, 1280, 720, "a.png")
    items, bad = read_xlabel_json(p, ["hop", "tru"])
    assert not bad and items[0][0] == 1 and np.allclose(items[0][1], SQ)


def test_change_filter_sees_rotation_but_not_noise():
    pytest.importorskip("rclpy")
    from robot7dof_vision.capture_dataset import scene_change, thumb
    rng = np.random.default_rng(0)

    def im(ang):
        a = np.full((720, 1280, 3), (110, 150, 185), np.uint8)
        q = cv2.boxPoints(((640.0, 360.0), (41.0, 41.0), ang))
        cv2.fillConvexPoly(a, np.rint(q).astype(np.int32), (90, 130, 160 - 60))
        return np.clip(a + rng.normal(0, 3, a.shape), 0, 255).astype(np.uint8)
    assert scene_change(thumb(im(0)), thumb(im(0))) < 0.01
    assert scene_change(thumb(im(0)), thumb(im(30))) > 0.03
