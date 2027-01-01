"""Tiền xử lý ảnh độ sâu và ảnh màu (thuần numpy/OpenCV, không cần ROS).

Ảnh độ sâu: mảng float32 đơn vị mét, 0 = không có độ sâu.
Thứ tự lọc trong DepthFilter.apply:
  0. hiệu chỉnh độ sâu  1/Z_đúng = 1/Z_đo − inv_offset (bù lệch độ lệch ảnh stereo)
  1. ngưỡng khoảng cách bỏ điểm gần/xa hơn vùng làm việc
  2. điểm bay           bỏ điểm lơ lửng giữa hai mức sâu ở mép vật (giữ nguyên cạnh thật)
  3. trung vị không gian giảm nhiễu hạt, chỉ trên điểm hợp lệ
  4. lấp lỗ nhỏ         chỉ lấp lỗ mà xung quanh cùng một mặt phẳng (không lấp qua cạnh)
  5. lọc thời gian      trung bình trượt có đặt lại khi cảnh đổi (vật cản bán tĩnh vẫn được cập nhật)
"""

from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from . import scheduler_probe
from .depth_merge import merge_registered_bands


@dataclass
class DepthFilterParams:
    inv_offset: float = (
        0.0  # 1/m; 0 = không hiệu chỉnh (đo bằng check_depth mode:=step)
    )
    min_m: float = 0.30
    max_m: float = 1.20
    flying: bool = True
    flying_abs_m: float = 0.008  # ngưỡng chênh tối thiểu
    flying_rel: float = 0.02  # hoặc 2 % độ sâu, lấy số lớn hơn
    median: bool = True
    median_ksize: int = 5  # 3 hoặc 5
    fill_holes: bool = True
    fill_ksize: int = 5
    fill_min_valid: float = 0.5  # tỉ lệ điểm hợp lệ tối thiểu quanh lỗ
    fill_max_range_m: float = 0.010  # các điểm quanh lỗ phải lệch nhau dưới 10 mm
    temporal: bool = True
    temporal_alpha: float = 0.3  # trọng số khung mới
    temporal_delta_m: float = (
        0.015  # chênh hơn 15 mm = cảnh đổi -> lấy ngay giá trị mới
    )
    temporal_persist: int = 3  # giữ giá trị cũ tối đa N khung khi điểm tạm mất


def correct_depth(d, inv_offset):
    """Bù lệch cố định của độ lệch ảnh (disparity) stereo: Z = f·B/d nên lệch d một lượng hằng
    tương đương 1/Z lệch một hằng số. 1/Z_đúng = 1/Z_đo − inv_offset (đơn vị 1/m)."""
    if inv_offset == 0.0:
        return d
    out = np.zeros_like(d)
    v = d > 0
    den = 1.0 / d[v] - inv_offset
    z = np.where(den > 1e-6, 1.0 / np.maximum(den, 1e-6), 0.0)
    out[v] = z.astype(d.dtype)
    return out


def inv_offset_from_step(board_m, top_m, h_m):
    """inv_offset (1/m) để hiệu hai độ sâu đo được (mặt ván, mặt vật) sau hiệu chỉnh đúng bằng h.

    1/(A−c) − 1/(B−c) = h với A = 1/board, B = 1/top -> h·c² − h(A+B)·c + h·A·B − (B−A) = 0.
    """
    A, B = 1.0 / board_m, 1.0 / top_m
    disc = (A + B) ** 2 - 4 * (A * B - (B - A) / h_m)
    if disc < 0:
        return float("nan")
    return float(((A + B) - np.sqrt(disc)) / 2)


def threshold_depth(d, zmin, zmax):
    out = d.copy()
    out[(out < zmin) | (out > zmax)] = 0.0
    return out


def flying_mask(d, abs_m, rel):
    """True ở điểm bay: lệch xa cả hai hàng xóm đối diện (trái–phải hoặc trên–dưới).

    Điểm ở mép thật của vật bằng một trong hai hàng xóm, nên không bị bỏ.
    """
    v = d > 0
    p = np.pad(d, 1, mode="edge")
    L, R = p[1:-1, :-2], p[1:-1, 2:]
    U, D = p[:-2, 1:-1], p[2:, 1:-1]
    t = np.maximum(abs_m, rel * d)
    horiz = (np.abs(d - L) > t) & (np.abs(d - R) > t) & (L > 0) & (R > 0)
    vert = (np.abs(d - U) > t) & (np.abs(d - D) > t) & (U > 0) & (D > 0)
    return v & (horiz | vert)


def median_valid(d, k):
    """Trung vị k×k; điểm không hợp lệ vẫn không hợp lệ."""
    mm = np.clip(d * 1000.0, 0, 65535).astype(np.uint16)
    med = cv2.medianBlur(mm, k).astype(np.float32) / 1000.0
    out = np.where(d > 0, med, 0.0).astype(np.float32)
    # trung vị lẫn số 0 ở rìa lỗ có thể cho 0: giữ giá trị gốc ở đó
    bad = (d > 0) & (out <= 0)
    out[bad] = d[bad]
    return out


def fill_small_holes(d, k, min_valid, max_range):
    """Lấp lỗ bằng trung bình hàng xóm hợp lệ, chỉ khi hàng xóm cùng một mặt (max − min nhỏ)."""
    v = (d > 0).astype(np.float32)
    s = cv2.boxFilter(d, -1, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT)
    n = cv2.boxFilter(v, -1, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT)
    big = np.where(d > 0, d, 1e3).astype(np.float32)
    kern = np.ones((k, k), np.uint8)
    lo = cv2.erode(big, kern, borderType=cv2.BORDER_CONSTANT, borderValue=1e3)
    hi = cv2.dilate(d, kern, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    hole = (d <= 0) & (n >= min_valid * k * k) & ((hi - lo) < max_range)
    out = d.copy()
    out[hole] = s[hole] / n[hole]
    return out, int(hole.sum())


class TemporalFilter:
    def __init__(self, alpha, delta_m, persist):
        self.alpha, self.delta, self.persist = alpha, delta_m, persist
        self.state = None
        self.age = None

    def reset(self):
        self.state = None

    def apply(self, d):
        if self.state is None or self.state.shape != d.shape:
            self.state = d.copy()
            self.age = np.zeros(d.shape, np.int16)
            return d.copy()
        s, a = self.state, self.age
        cur = d > 0
        prev = s > 0
        both = cur & prev
        jump = both & (np.abs(d - s) > self.delta)
        smooth = both & ~jump
        out = np.zeros_like(d)
        out[smooth] = self.alpha * d[smooth] + (1 - self.alpha) * s[smooth]
        out[jump] = d[jump]
        new = cur & ~prev
        out[new] = d[new]
        a[cur] = 0
        keep = ~cur & prev & (a < self.persist)
        out[keep] = s[keep]
        a[~cur] += 1
        self.state = out
        return out.copy()


# ----------------------------------------------------------------------------- lõi nhanh (mm, uint16)
def depth_lut(inv_offset, min_m, max_m):
    """Bảng tra 65536 phần tử: độ sâu thô (mm) -> độ sâu đã hiệu chỉnh (mm), 0 nếu ngoài [min_m, max_m]."""
    z = np.arange(65536, dtype=np.float64) / 1000.0
    with np.errstate(divide="ignore"):
        den = np.where(z > 0, 1.0 / np.maximum(z, 1e-9) - inv_offset, 0.0)
    zc = np.where(den > 1e-6, 1.0 / np.maximum(den, 1e-6), 0.0)
    zc[(zc < min_m) | (zc > max_m)] = 0.0
    zc[0] = 0.0
    return np.clip(np.rint(zc * 1000.0), 0, 65535).astype(np.uint16)


def flying_mask_mm(d, abs_mm, rel):
    """Như flying_mask nhưng trên uint16 mm; trả về mảng bool cùng kích thước."""
    C = d[1:-1, 1:-1]
    t = cv2.addWeighted(C, float(rel), C, 0.0, 0.0)
    np.maximum(t, np.uint16(abs_mm), out=t)
    m = None
    for A, B in ((d[1:-1, :-2], d[1:-1, 2:]), (d[:-2, 1:-1], d[2:, 1:-1])):
        a = cv2.min(cv2.absdiff(C, A), A)
        b = cv2.min(cv2.absdiff(C, B), B)
        mm = cv2.min(a, b)
        m = mm if m is None else cv2.max(m, mm)
    out = np.zeros(d.shape, np.uint8)
    out[1:-1, 1:-1] = cv2.compare(m, t, cv2.CMP_GT)
    out[d == 0] = 0
    return out.view(bool)


def median_valid_mm(d, k, compact=False):
    med = cv2.medianBlur(d, k)
    if compact:
        # Both exceptions (hole at center or zero median) keep the input.
        cv2.copyTo(d, cv2.compare(cv2.min(d, med), 0, cv2.CMP_EQ), med)
        return med
    valid = cv2.compare(d, 0, cv2.CMP_GT)
    med = cv2.bitwise_and(med, med, mask=valid)
    lost = cv2.bitwise_and(valid, cv2.compare(med, 0, cv2.CMP_EQ))
    if cv2.countNonZero(lost):
        np.copyto(med, d, where=lost.view(bool))
    return med


def fill_small_holes_mm(d, k, min_valid, max_range_mm, candidate_filter=None):
    valid = cv2.compare(d, 0, cv2.CMP_GT)
    hole0 = cv2.bitwise_not(valid)
    if not cv2.countNonZero(hole0):
        return d, 0
    # Check eligible holes before expensive range/sum passes. Same masks,
    # borders, count threshold and rounding as v0.4.2.
    n = (
        cv2.boxFilter(
            valid, cv2.CV_32F, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT
        )
        / 255.0
    )
    many = cv2.compare(n, float(min_valid * k * k), cv2.CMP_GE)
    candidates = cv2.bitwise_and(hole0, many)
    count = cv2.countNonZero(candidates)
    if not count:
        return d, 0
    # Large blank regions make the image sparse, yet only a thin boundary
    # can pass the support test. Avoid three further full-image passes there.
    if (candidate_filter and k in (3, 5) and 0 < min_valid <= 1 and 0 <= max_range_mm <= 65535
            and count <= .04*d.size and d.flags.c_contiguous and d.flags.aligned):
        buf, filled = candidate_filter(d, *d.shape, k, float(min_valid), int(max_range_mm), candidates)
        return np.frombuffer(buf, np.uint16).reshape(d.shape), filled
    kern = np.ones((k, k), np.uint8)
    lo = cv2.erode(
        d - np.uint16(1), kern, borderType=cv2.BORDER_CONSTANT, borderValue=65535
    ) + np.uint16(1)
    hi = cv2.dilate(d, kern, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    rng_ok = cv2.compare(cv2.subtract(hi, lo), int(max_range_mm), cv2.CMP_LT)
    hole = cv2.bitwise_and(candidates, rng_ok).view(bool)
    cnt = int(np.count_nonzero(hole))
    if cnt:
        s = cv2.boxFilter(
            d, cv2.CV_32F, (k, k), normalize=False, borderType=cv2.BORDER_CONSTANT
        )
        out = d.copy()
        out[hole] = np.rint(s[hole] / np.maximum(n[hole], 1e-6)).astype(np.uint16)
        return out, cnt
    return d, 0


class TemporalFilterMM:
    """Lọc theo thời gian trên mm (trạng thái float32 để giữ phần lẻ của trung bình trượt)."""

    def __init__(self, alpha, delta_mm, persist):
        self.alpha, self.delta, self.persist = (
            float(alpha),
            float(delta_mm),
            int(persist),
        )
        self.state = None
        self.age = None
        self.native_select = None

    def reset(self):
        self.state = None

    def apply(self, d16, copy_output=True):
        x = d16.astype(np.float32)
        if self.state is None or self.state.shape != x.shape:
            self.state = x
            self.age = np.zeros(x.shape, np.uint8)
            return x.copy() if copy_output else x
        s = self.state
        if (self.native_select is not None and x.ndim == 2 and x.flags.c_contiguous
                and s.flags.c_contiguous and 0 <= self.persist <= 255):
            blend = cv2.addWeighted(x, self.alpha, s, 1.0 - self.alpha, 0.0)
            buf = self.native_select(x, s, blend, self.age, *x.shape, self.delta, self.persist)
            self.state = np.frombuffer(buf, np.float32, count=x.size).reshape(x.shape)
            self.age = np.frombuffer(buf, np.uint8, offset=x.nbytes).reshape(x.shape)
            return self.state.copy() if copy_output else self.state
        cur = cv2.compare(x, 0, cv2.CMP_GT)
        prev = cv2.compare(s, 0, cv2.CMP_GT)
        close = cv2.compare(cv2.absdiff(x, s), self.delta, cv2.CMP_LE)
        smooth = cv2.bitwise_and(cv2.bitwise_and(cur, prev), close)
        # x is a newly allocated float image; reuse it after masks have been computed.
        out = x
        cv2.copyTo(
            cv2.addWeighted(x, self.alpha, s, 1.0 - self.alpha, 0.0), smooth, out
        )
        young = cv2.compare(self.age, self.persist, cv2.CMP_LT)
        keep = cv2.bitwise_and(cv2.bitwise_and(prev, cv2.bitwise_not(cur)), young)
        cv2.copyTo(s, keep, out)
        self.age = cv2.bitwise_and(cv2.add(self.age, 1), cv2.bitwise_not(cur))
        self.state = out
        return out.copy() if copy_output else out


class DepthFilter:
    """Chuỗi lọc độ sâu. apply_mm(uint16 mm) -> uint16 mm là đường chạy thật (nhanh);
    apply(float mét) -> float mét giữ cho mã cũ và kiểm thử."""

    def __init__(self, p: DepthFilterParams = None):
        self.p = p or DepthFilterParams()
        self.temporal = TemporalFilterMM(
            self.p.temporal_alpha,
            self.p.temporal_delta_m * 1000.0,
            self.p.temporal_persist,
        )
        self.last_stats = {}
        self._lut = None
        self._lut_key = None
        self.spatial = None
        self.candidate_filter = None
        self._threshold_key = None

    def reset(self):
        self.temporal.reset()

    def sync_params(self):
        t = self.temporal
        t.alpha, t.delta, t.persist = (
            float(self.p.temporal_alpha),
            float(self.p.temporal_delta_m) * 1000.0,
            int(self.p.temporal_persist),
        )
        t.reset()

    def lut(self):
        key = (self.p.inv_offset, self.p.min_m, self.p.max_m)
        if key != self._lut_key:
            self._lut, self._lut_key = depth_lut(*key), key
        return self._lut

    def _run(self, d16, shared_lut=None):
        p = self.p
        st = {}
        lut = self.lut() if shared_lut is None else shared_lut
        if self.spatial and p.flying:
            key = (p.flying_abs_m, p.flying_rel)
            if self._threshold_key != key:
                levels = np.arange(65536, dtype=np.uint16).reshape(256, 256)
                limits = cv2.addWeighted(levels, float(p.flying_rel), levels, 0., 0.)
                np.maximum(limits, np.uint16(p.flying_abs_m * 1000.), out=limits)
                self._threshold, self._threshold_key = limits, key
            buf, st["flying"] = self.spatial.clean(d16, lut, self._threshold, *d16.shape)
            x = np.frombuffer(buf, np.uint16).reshape(d16.shape)
        else:
            x = lut[d16]
        if p.flying and not self.spatial:
            m = flying_mask_mm(x, p.flying_abs_m * 1000.0, p.flying_rel)
            st["flying"] = int(np.count_nonzero(m))
            if st["flying"]:
                x[m] = 0
        if p.median:
            x = median_valid_mm(x, int(p.median_ksize), compact=self.temporal.native_select is not None)
        # Dense holes favour OpenCV's full-frame morphology.
        if (p.fill_holes and self.spatial and p.fill_ksize in (3, 5)
                and 0 < p.fill_min_valid <= 1 and p.fill_max_range_m >= 0
                and cv2.countNonZero(x) > (.80 if self.temporal.native_select else .90) * x.size):
            buf, st["filled"] = self.spatial.fill(
                x, *x.shape, int(p.fill_ksize), float(p.fill_min_valid),
                int(p.fill_max_range_m * 1000.))
            x = np.frombuffer(buf, np.uint16).reshape(x.shape)
        elif p.fill_holes:
            x, st["filled"] = fill_small_holes_mm(
                x, int(p.fill_ksize), p.fill_min_valid, p.fill_max_range_m * 1000.0,
                candidate_filter=self.candidate_filter
            )
        xf = self.temporal.apply(x, copy_output=False) if p.temporal else x.astype(np.float32)
        self.last_stats = st
        return xf

    def apply_mm(self, d16):
        xf = self._run(np.ascontiguousarray(d16, dtype=np.uint16))
        return np.rint(xf).astype(np.uint16)

    def apply(self, d_m):
        d16 = np.clip(np.rint(np.asarray(d_m, np.float32) * 1000.0), 0, 65535).astype(
            np.uint16
        )
        return self._run(d16) / 1000.0


class BandedDepthFilter:
    """Chạy DepthFilter song song trên các dải ngang của ảnh."""

    PAD = 6

    def __init__(self, p: DepthFilterParams = None, bands=3):
        self.p = p or DepthFilterParams()
        self.bands = max(1, int(bands))
        self.subs = []
        self.native_select = None
        self.spatial = None
        self.shape = None
        self.pool = None
        self.last_stats = {}
        self.candidate_filter = None
        self.direct_mm = False
        self.trace_join = False
        self.measure_work = False
        self.last_work_ms = None
        self._shared_lut = None
        self._shared_lut_key = None

    def _setup(self, shape):
        from concurrent.futures import ThreadPoolExecutor

        self.last_work_ms = None
        h = shape[0]
        edges = np.linspace(0, h, self.bands + 1).astype(int)
        self.cuts = [(int(edges[i]), int(edges[i + 1])) for i in range(self.bands)]
        self.subs = [DepthFilter(self.p) for _ in self.cuts]
        for sub in self.subs:
            sub.spatial = self.spatial
            sub.candidate_filter = self.candidate_filter
            sub.temporal.native_select = self.native_select
        self.shape = shape
        if self.pool is None and self.bands > 1:
            self.pool = ThreadPoolExecutor(max_workers=self.bands - int(self.direct_mm))

    def sync_params(self):
        for f in self.subs:
            f.sync_params()

    def reset(self):
        """Quên trạng thái lọc thời gian (gọi khi luồng vừa nghỉ một lúc: khung cũ không còn liên quan)."""
        self.last_work_ms = None
        for f in self.subs:
            f.reset()

    def _one(self, i, d16, lut):
        r0, r1 = self.cuts[i]
        a, b = max(0, r0 - self.PAD), min(d16.shape[0], r1 + self.PAD)
        out = self.subs[i]._run(d16[a:b], shared_lut=lut)
        return i, out[r0 - a : r0 - a + (r1 - r0)], self.subs[i].last_stats

    def _write_band(self, i, d16, lut, out):
        _, band, stats = self._one(i, d16, lut)
        a, b = self.cuts[i]
        # Non-overlapping rows only. Keep fractional temporal state intact.
        np.rint(band, out=out[a:b], casting="unsafe")
        return stats

    def _timed_band(self, i, d16, lut, out, submitted, runqueue=True):
        begin = time.perf_counter()
        probe = scheduler_probe.start(True, runqueue=runqueue)
        if self.measure_work:
            work_start = time.perf_counter()
            cpu_start = time.thread_time_ns()
        stats = self._write_band(i, d16, lut, out)
        if self.measure_work:
            work_cpu = (time.thread_time_ns() - cpu_start) / 1e6
            work_ms = (time.perf_counter() - work_start) * 1000
        prefix = f"band{i}"
        metrics = scheduler_probe.finish(probe, prefix)
        metrics[prefix + "_ms"] = (time.perf_counter() - begin) * 1000
        if self.measure_work:
            metrics[prefix + "_work_ms"] = work_ms
            metrics[prefix + "_work_cpu_ms"] = work_cpu
            metrics[prefix + "_probe_ms"] = max(0., metrics[prefix + "_ms"] - work_ms)
        metrics[prefix + "_dispatch_ms"] = (begin - submitted) * 1000
        return stats, metrics

    def _direct_bands(self, d16, lut, out, metrics=None, serial=False, runqueue=True):
        from concurrent.futures import wait

        pending = []
        try:
            def run(i, submitted):
                if metrics is None and not self.measure_work:
                    return self._write_band(i, d16, lut, out), {}
                if metrics is None:
                    cpu = time.thread_time_ns()
                    stats = self._write_band(i, d16, lut, out)
                    return stats, {f"band{i}_work_cpu_ms": (time.thread_time_ns()-cpu)/1e6}
                return self._timed_band(i, d16, lut, out, submitted, runqueue)

            work_cpu = 0.

            def merge(result):
                nonlocal work_cpu
                band_stats, timing = result
                if self.measure_work:
                    work_cpu += sum(v for k,v in timing.items() if k.endswith("_work_cpu_ms"))
                if metrics is not None:
                    metrics.update(timing)
                for key, value in band_stats.items():
                    stats[key] = stats.get(key, 0) + value

            stats = {}
            if not serial:
                for i in range(1, len(self.cuts)):
                    pending.append(self.pool.submit(run, i, time.perf_counter()))
            for i in range(len(self.cuts) if serial else 1):
                merge(run(i, time.perf_counter()))
            trace = metrics is not None and pending and self.trace_join
            if trace:
                join_cpu = time.thread_time_ns()
            joined = time.perf_counter()
            for job in pending:
                merge(job.result())
            if metrics is not None:
                metrics["band_join_ms"] = (time.perf_counter() - joined) * 1000 if pending else 0.
                if trace:
                    cpu_ms = (time.thread_time_ns() - join_cpu) / 1e6
                    metrics["band_join_offcpu_ms"] = max(0., metrics["band_join_ms"] - cpu_ms)
                metrics["band_serial"] = int(serial)
                if self.measure_work:
                    metrics.update(band_work_cpu_ms=work_cpu, band_schedstat_sample=int(runqueue))
        except BaseException:
            # A reset after an error must not race a temporal update.
            if pending:
                wait(pending)
            raise
        self.last_stats = stats
        if self.measure_work:
            self.last_work_ms = work_cpu
        return out

    def _apply_bands(self, d16, output_mm, metrics=None, serial=False, runqueue=True):
        d16 = np.ascontiguousarray(d16, dtype=np.uint16)
        if self.shape != d16.shape:
            self._setup(d16.shape)
        # All bands share identical threshold/calibration parameters. Build
        # the read-only LUT once per lane/parameter revision, not per band.
        key = (self.p.inv_offset, self.p.min_m, self.p.max_m)
        if key != self._shared_lut_key:
            self._shared_lut = depth_lut(*key)
            self._shared_lut.flags.writeable = False
            self._shared_lut_key = key
        lut = self._shared_lut
        out = np.empty(d16.shape, np.uint16 if output_mm else np.float32)
        if output_mm and self.direct_mm:
            return self._direct_bands(d16, lut, out, metrics, serial, runqueue)
        st = {}
        res = (
            self.pool.map(lambda i: self._one(i, d16, lut), range(len(self.cuts)))
            if self.pool
            else [self._one(i, d16, lut) for i in range(len(self.cuts))]
        )
        for i, band, s in res:
            r0, r1 = self.cuts[i]
            # Same np.rint rounding as the float-frame path, without building
            # and rounding another full-resolution float32 image.
            out[r0:r1] = np.rint(band) if output_mm else band
            for k, v in s.items():
                st[k] = st.get(k, 0) + v
        self.last_stats = st
        return out

    def apply_f32(self, d16):
        return self._apply_bands(d16, output_mm=False)

    def apply_mm(self, d16, *, metrics=None, serial=False, runqueue=True):
        return self._apply_bands(d16, output_mm=True, metrics=metrics, serial=serial, runqueue=runqueue)

    def apply(self, d_m):
        d16 = np.clip(np.rint(np.asarray(d_m, np.float32) * 1000.0), 0, 65535).astype(
            np.uint16
        )
        return self.apply_f32(d16) / 1000.0


# ----------------------------------------------------------------------------- hiệu chỉnh độ sâu theo vị trí
def poly_terms(x, y, deg):
    """Các số hạng đa thức 2 biến bậc <= deg: 1, x, y, x², xy, y², ..."""
    return np.stack(
        [x ** (i - j) * y**j for i in range(deg + 1) for j in range(i + 1)], axis=-1
    )


def bias_map(coef, deg, size, K, bounds=None):
    """Bản đồ c(u, v) (1/m) trên lưới ảnh cỡ size = (w, h) từ hệ số đa thức theo tọa độ chuẩn hóa."""
    w, h = size
    vv, uu = np.mgrid[0:h, 0:w].astype(np.float64)
    x, y = (uu - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1]
    if bounds is not None:
        x = np.clip(x, bounds[0], bounds[1])
        y = np.clip(y, bounds[2], bounds[3])
    return (poly_terms(x, y, deg) @ np.asarray(coef, float)).astype(np.float32)


def decimate_min(d, k):
    """Giảm mẫu ảnh độ sâu uint16 k lần: mỗi khối k×k lấy điểm GẦN NHẤT có độ sâu (0 = không có).
    Bảo thủ cho phát hiện vật cản: vật nhỏ / mép vật không bị mất như khi lấy trung bình hoặc bỏ cách. Cắt phần dư
    ở mép phải / dưới khi kích thước không chia hết cho k."""
    if k <= 1:
        return d
    h, w = (d.shape[0] // k) * k, (d.shape[1] // k) * k
    v = np.asarray(d[:h, :w], np.uint16) - np.uint16(1)      # 0 -> 65535: lỗ không bao giờ là nhỏ nhất
    m = v[0::k, 0::k].copy()
    for i in range(k):                                        # min theo k² ảnh con cách bước: ~0.7 ms cho 1280x800
        for j in range(k):                                    # (reshape + min theo trục: ~11 ms)
            if i or j:
                np.minimum(m, v[i::k, j::k], out=m)
    return m + np.uint16(1)                                   # 65535 (cả khối là lỗ) -> 0


def decimate_mean(a, k):
    """Trung bình theo khối k×k (bản đồ hiệu chỉnh, ảnh float)."""
    if k <= 1:
        return a
    h, w = (a.shape[0] // k) * k, (a.shape[1] // k) * k
    return a[:h, :w].reshape(h // k, k, w // k, k).mean(axis=(1, 3))


def load_depth_bias(size, K, path=""):
    """Đọc bản đồ hiệu chỉnh độ sâu (depth_flatfield). Trả về (c(u,v) theo 1/m, mô tả) hoặc None."""
    import os
    import yaml

    w, h = size
    path = path or os.path.expanduser(
        f"~/.ros/robot7dof_vision/depth_bias_{w}x{h}.yaml"
    )
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        y = yaml.safe_load(f)
    if [int(y["image_width"]), int(y["image_height"])] != [w, h]:
        return None
    Kf = np.array(y["K"], float).reshape(3, 3)
    c = bias_map(y["coef"], int(y["degree"]), size, Kf, y.get("bounds"))
    return (
        c,
        f"{path} (bậc {y['degree']}, độ lõm trước {y.get('bowl_before_mm', '?')} mm)",
    )


# ----------------------------------------------------------------------------- căn độ sâu theo ảnh màu
class DepthRegistrar:
    """Căn ảnh độ sâu theo ảnh màu bằng phần mềm (bản tính đầy đủ cho kiểm thử)."""

    def __init__(self, Kd, Dd, size_d, Kc, Dc, size_c, R, t_mm):
        wd, hd = size_d
        self.wc, self.hc = size_c
        vv, uu = np.mgrid[0:hd, 0:wd].astype(np.float32)
        pts = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
        n = cv2.undistortPoints(
            pts, np.asarray(Kd, float), np.asarray(Dd, float)
        ).reshape(-1, 2)
        R = np.asarray(R, np.float64)
        rays = np.column_stack([n, np.ones(len(n))])
        abc = rays @ R.T
        self.a, self.b, self.c = (abc[:, i].astype(np.float32) for i in range(3))
        self.t = np.asarray(t_mm, np.float32).reshape(3)
        Kc = np.asarray(Kc, float)
        self.fx, self.fy, self.cx, self.cy = (
            np.float32(Kc[0, 0]),
            np.float32(Kc[1, 1]),
            np.float32(Kc[0, 2]),
            np.float32(Kc[1, 2]),
        )
        dc = np.zeros(8)
        dc[: min(8, len(Dc))] = np.asarray(Dc, float)[:8]
        self.k1, self.k2, self.p1, self.p2, self.k3 = (np.float32(v) for v in dc[:5])
        self.size_d = (wd, hd)
        self.out = np.zeros(self.wc * self.hc, np.uint16)

    def apply(self, d16):
        z = d16.reshape(-1).astype(np.float32)
        t = self.t
        Zc = self.c * z
        Zc += t[2]
        iz = np.reciprocal(np.maximum(Zc, 1.0))
        xn = self.a * z
        xn += t[0]
        xn *= iz
        yn = self.b * z
        yn += t[1]
        yn *= iz
        r2 = xn * xn
        r2 += yn * yn
        rad = r2 * self.k3
        rad += self.k2
        rad *= r2
        rad += self.k1
        rad *= r2
        rad += 1.0
        xy2 = xn * yn
        xy2 *= 2.0
        u = xn * rad
        u += self.p1 * xy2 + self.p2 * (r2 + 2.0 * xn * xn)
        u *= self.fx
        u += self.cx + 0.5
        v = yn * rad
        v += self.p1 * (r2 + 2.0 * yn * yn) + self.p2 * xy2
        v *= self.fy
        v += self.cy + 0.5
        ui = u.astype(np.int32)
        vi = v.astype(np.int32)
        ok = (z > 0) & (u >= 0) & (ui < self.wc) & (v >= 0) & (vi < self.hc)
        lin = vi[ok] * self.wc + ui[ok]
        zc = (Zc[ok] + 0.5).astype(np.uint16)
        out = self.out
        out.fill(0)
        out[lin] = zc
        for _ in range(2):
            nearer = zc < out[lin]
            if not nearer.any():
                break
            out[lin[nearer]] = zc[nearer]
        return out.reshape(self.hc, self.wc).copy()


class DepthRegistrarFast:
    """Căn độ sâu theo ảnh màu kiểu chiếu thuận tuyến tính hóa theo w = 1/z."""

    def __init__(
        self, Kd, Dd, size_d, Kc, Dc, size_c, R, t_mm, z_near=0.45, z_far=1.20, bands=3
    ):
        Kd, Kc = np.asarray(Kd, float), np.asarray(Kc, float)
        if not (
            np.all(np.isfinite(Kd)) and Kd[0, 0] > 0 and Kd[1, 1] > 0 and Kc[0, 0] > 0
        ):
            raise ValueError(
                f"thông số nội không hợp lệ: Kd={Kd.ravel().tolist()} Kc={Kc.ravel().tolist()}"
            )
        wd, hd = size_d
        self.wc, self.hc = size_c
        R = np.asarray(R, float)
        t = np.asarray(t_mm, float).reshape(3)
        vv, uu = np.mgrid[0:hd, 0:wd].astype(np.float32)
        n = cv2.undistortPoints(
            np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2),
            Kd,
            np.asarray(Dd, float),
        ).reshape(-1, 2)
        rays = np.column_stack([n, np.ones(len(n))])
        Rr = rays @ R.T
        zero = np.zeros(3)

        def proj(z_mm):
            P = z_mm * Rr + t
            uv, _ = cv2.projectPoints(
                P.reshape(-1, 1, 3), zero, zero, Kc, np.asarray(Dc, float)
            )
            return uv.reshape(-1, 2)

        a, b = z_near * 1000.0, z_far * 1000.0
        uva, uvb = proj(a), proj(b)
        wa, wb = 1.0 / a, 1.0 / b
        k = (uva - uvb) / (wa - wb)
        uv0 = uva - k * wa
        self.u0, self.v0 = (uv0[:, 0] + 0.5).astype(np.float32), (
            uv0[:, 1] + 0.5
        ).astype(np.float32)
        self.ku, self.kv = k[:, 0].astype(np.float32), k[:, 1].astype(np.float32)
        self.cz = Rr[:, 2].astype(np.float32)
        self.tz = np.float32(t[2])
        w = np.zeros(65536, np.float32)
        w[1:] = 1.0 / np.arange(1, 65536, dtype=np.float32)
        self._wlut0 = w
        self.wlut = w
        self.offset = 0.0
        self.size_d = (wd, hd)
        self.bands = max(1, int(bands))
        self.outs = [
            np.zeros(self.wc * self.hc + 1, np.uint16) for _ in range(self.bands)
        ]
        self.pool = None
        edges = np.linspace(0, wd * hd, self.bands + 1).astype(int)
        self.slices = [slice(int(edges[i]), int(edges[i + 1])) for i in range(self.bands)]
        self._merge_scratch = np.empty(self.wc * self.hc, np.uint16) if self.bands > 1 else None
        self.project_native = None
        self.cmap = None

    def set_bias(self, cmap_per_mm):
        """Bản đồ hiệu chỉnh độ sâu theo vị trí (1/mm, cỡ ảnh độ sâu): 1/z_đúng = 1/z_đo − c(u, v)."""
        self.cmap = (
            None
            if cmap_per_mm is None
            else np.ascontiguousarray(cmap_per_mm, np.float32).reshape(-1)
        )

    def set_offset(self, inv_offset_per_m):
        """Bù lệch chung 1/z_đúng = 1/z_đo − o (o theo 1/m) NGAY TRONG phép chiếu. Trước v0.3.1 phần bù này áp sau khi đã chiếu,
        nên điểm ảnh rơi lệch t_x·fx·o (~0.7 px ngang ở camera này)."""
        o = float(inv_offset_per_m)
        if o == self.offset:
            return
        w = self._wlut0 - np.float32(o / 1000.0)
        w[0] = 0.0
        self.wlut, self.offset = (w if o != 0.0 else self._wlut0), o

    def _band(self, z, sl, out):
        w = self.wlut[z[sl]]
        if self.cmap is not None or self.offset != 0.0:
            if self.cmap is not None:
                w -= self.cmap[sl]
            np.maximum(w, 1e-6, out=w)
            zz = np.reciprocal(w)
        else:
            zz = z[sl].astype(np.float32)
        u = self.ku[sl] * w
        u += self.u0[sl]
        v = self.kv[sl] * w
        v += self.v0[sl]
        ok = (z[sl] > 0) & (u >= 0) & (u < self.wc) & (v >= 0) & (v < self.hc)
        lin = v.astype(np.int32)
        lin *= self.wc
        lin += u.astype(np.int32)
        dump = self.wc * self.hc
        zc = zz * self.cz[sl]
        zc += self.tz + 0.5
        # Match native registration. Invalid candidates must not compete
        # with a valid point at the same pixel, even after depth correction.
        ok &= (z[sl] != 65535) & (zc >= 1.) & (zc < 65535.)
        lin[~ok] = dump
        zc[~ok] = 65535
        zc = zc.astype(np.uint16)
        out.fill(0)
        out[lin] = zc
        nearer = zc < out[lin]
        if nearer.any():
            out[lin[nearer]] = zc[nearer]
        return out

    def apply(self, d16):
        z = np.ascontiguousarray(d16, dtype=np.uint16).reshape(-1)
        n, nb = z.size, self.bands
        if n != self.size_d[0] * self.size_d[1]:
            raise ValueError("registration input size mismatch")
        dump = self.wc * self.hc
        if self.project_native is not None:
            buf = self.project_native(z, self.wlut, self.ku, self.kv, self.u0, self.v0,
                                      self.cz, self.cmap, tuple(s.stop for s in self.slices),
                                      self.wc, self.hc, float(self.tz + 0.5), self.offset != 0.)
            return np.frombuffer(buf, np.uint16).reshape(self.hc, self.wc)
        if nb <= 1:
            parts = [self._band(z, self.slices[0], self.outs[0])]
        else:
            if self.pool is None:
                from concurrent.futures import ThreadPoolExecutor

                self.pool = ThreadPoolExecutor(max_workers=nb)
            parts = list(
                self.pool.map(
                    lambda i: self._band(z, self.slices[i], self.outs[i]),
                    range(nb),
                )
            )
        return merge_registered_bands(parts, dump, self._merge_scratch).reshape(self.hc, self.wc)


# ----------------------------------------------------------------------------- ảnh màu
def enhance_color(bgr, mode="none", gamma=1.0, clahe_clip=2.0, clahe_tile=8):
    """none | gamma | clahe (chỉ trên kênh sáng L của Lab, giữ nguyên màu)."""
    if mode == "gamma" and abs(gamma - 1.0) > 1e-3:
        return cv2.LUT(bgr, gamma_lut(gamma))
    if mode == "clahe":
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        cl = cv2.createCLAHE(
            clipLimit=clahe_clip, tileGridSize=(clahe_tile, clahe_tile)
        )
        lab[:, :, 0] = cl.apply(lab[:, :, 0])
        return cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    return bgr


def gamma_lut(gamma):
    return np.clip(((np.arange(256) / 255.0) ** (1.0 / gamma)) * 255.0, 0, 255).astype(
        np.uint8
    )


def denoise_color(img, mode="none", chroma_ksize=5, luma_sigma=15.0, d=5, enc="bgr8"):
    """Khử nhiễu không gian bảo toàn cạnh cho ảnh màu 8-bit MJPG (hỗ trợ cả rgb8 và bgr8).

    mode:
      - none:      tắt (không sao chép ảnh)
      - ycrcb:     lọc Gaussian trên 2 kênh sắc độ Cr, Cb (khử nhiễu/khối màu MJPG, không làm mờ biên)
                   + lọc bilateralFilter bảo toàn cạnh trên kênh sáng Y (nếu luma_sigma > 0)
      - bilateral: lọc song phương trực tiếp trên cả 3 kênh
      - median:    lọc trung vị k x k (k lẻ >= 3)
    """
    if not mode or mode == "none":
        return img
    if mode == "ycrcb":
        to_ycrcb = cv2.COLOR_RGB2YCrCb if enc == "rgb8" else cv2.COLOR_BGR2YCrCb
        from_ycrcb = cv2.COLOR_YCrCb2RGB if enc == "rgb8" else cv2.COLOR_YCrCb2BGR
        ycrcb = cv2.cvtColor(img, to_ycrcb)
        y, cr, cb = cv2.split(ycrcb)
        ck = int(chroma_ksize)
        if ck >= 3:
            ck |= 1
            cr = cv2.GaussianBlur(cr, (ck, ck), 0)
            cb = cv2.GaussianBlur(cb, (ck, ck), 0)
        ls = float(luma_sigma)
        if ls > 0.0:
            kd = max(3, int(d))
            y = cv2.bilateralFilter(y, kd, ls, ls)
        return cv2.cvtColor(cv2.merge((y, cr, cb)), from_ycrcb)
    if mode == "bilateral":
        ls = float(luma_sigma)
        if ls <= 0.0:
            return img
        return cv2.bilateralFilter(img, max(3, int(d)), ls, ls)
    if mode == "median":
        k = int(chroma_ksize)
        if k < 3:
            return img
        return cv2.medianBlur(img, k | 1)
    return img


class AutoGamma:
    """Gamma thích nghi: chọn γ để độ sáng trung bình về `target`, làm mượt theo thời gian."""

    def __init__(self, target=110.0, g_min=1.0, g_max=2.2, alpha=0.1, roi=None):
        self.target, self.g_min, self.g_max, self.alpha = target, g_min, g_max, alpha
        self.roi = roi
        self.gamma = None

    def apply(self, bgr):
        m = roi_mean_brightness(bgr, self.roi)
        m = min(max(m, 1.0), 254.0)
        g = np.log(m / 255.0) / np.log(self.target / 255.0)
        g = float(np.clip(g, self.g_min, self.g_max))
        self.gamma = (
            g if self.gamma is None else (1 - self.alpha) * self.gamma + self.alpha * g
        )
        return cv2.LUT(bgr, gamma_lut(self.gamma))


_SRGB_LIN = None
WHITE_CARD_SRGB = 185.0  # mức đích chuẩn hóa cho thẻ Trắng lì


def _srgb_to_lin(x):
    """Đổi giá trị sRGB chuẩn hóa [0, 1] -> tuyến tính (chính xác phần lẻ)."""
    x = np.clip(np.asarray(x, dtype=np.float64), 0.0, 1.0)
    return np.where(x <= 0.04045, x / 12.92, np.power((x + 0.055) / 1.055, 2.4))


def _srgb_tables():
    """Bảng đổi giá trị 8 bit sRGB -> tuyến tính."""
    global _SRGB_LIN
    if _SRGB_LIN is None:
        _SRGB_LIN = _srgb_to_lin(np.arange(256, dtype=np.float64) / 255.0)
    return _SRGB_LIN


def _lin_to_srgb(y):
    y = np.clip(y, 0.0, 1.0)
    return np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(y, 1.0 / 2.4) - 0.055)


def roi_mean_brightness(bgr, roi=None):
    small = bgr if roi is None else bgr[roi[1] : roi[3], roi[0] : roi[2]]
    return float(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).mean())


_LUMA_SYM = np.array(
    [0.25, 0.50, 0.25], dtype=np.float64
)  # đối xứng kênh 0/2 -> bất biến rgb8 vs bgr8


class ReferenceNormalizer:
    """Chuẩn hóa cân bằng trắng và độ sáng theo thẻ Trắng lì, gộp nâng sáng gamma cố định ngay trong LUT.

    - gamma = 1.0: thuần tuyến tính.
    - gamma > 1.0 (ví dụ 1.20): nâng vùng tối/trung gian và giảm nguy cơ cháy sáng vùng đèn, trong khi
      thẻ Trắng lì vẫn được neo chính xác tại mức `target` (nhờ tính t_pre = (target/255)^gamma).
    - max_chroma_ratio + scene_guard (có tự mở khóa): chặn vật màu bão hòa hoặc khâu robot tối che kín thẻ.
    - Tách update(bgr) và apply_lut(bgr) để bỏ qua bước áp LUT khi không có node nhận ảnh đầu ra.
    """

    def __init__(
        self,
        roi,
        target=200.0,
        alpha=0.2,
        k_min=0.4,
        k_max=8.0,
        sat_level=250,
        sat_frac=0.02,
        dark_level=12.0,
        max_std=18.0,
        wb_only=False,
        max_chroma_ratio=0.0,
        scene_guard=False,
        scene_jump_log=0.35,
        scene_relock_frames=90,
        gamma=1.0,
    ):
        self.roi = tuple(int(v) for v in roi)
        self.target = float(min(max(target, 20.0), 245.0))
        self.alpha = float(min(max(alpha, 0.01), 1.0))
        self.k_min, self.k_max = float(k_min), float(k_max)
        self.sat_level, self.sat_frac = int(sat_level), float(sat_frac)
        self.dark_level, self.max_std = float(dark_level), float(max_std)
        self.wb_only = bool(wb_only)
        self.max_chroma_ratio = float(max_chroma_ratio)
        self.scene_guard = bool(scene_guard)
        self.scene_jump_log = float(scene_jump_log)
        self.scene_relock_frames = max(1, int(scene_relock_frames))
        self.gamma = float(min(max(gamma, 0.4), 3.0))
        self.k = None
        self.status = "init"
        self.last_mean = None
        self._prev_card_y = None
        self._prev_scene_y = None
        self._anom_count = 0
        self._anom_card_y = None
        self._lut = None
        self._lut_k = None
        self._lut_gamma = None

    def measure(self, bgr):
        h, w = bgr.shape[:2]
        u0, v0, u1, v1 = self.roi
        if u0 < 0 or v0 < 0 or u1 > w or v1 > h or u1 <= u0 or v1 <= v0:
            return None, "roi_oob"
        patch = bgr[v0:v1, u0:u1]
        n = patch.shape[0] * patch.shape[1]
        if n < 20:
            return None, "roi_small"
        p = np.ascontiguousarray(patch).reshape(-1, 3)
        if (
            int(p.max()) >= self.sat_level
            and float(np.mean(np.any(p >= self.sat_level, axis=1))) > self.sat_frac
        ):
            return None, "saturated"
        _, std = cv2.meanStdDev(patch)
        if float(std.mean()) > self.max_std:
            return None, "occluded"
        lo = int(0.1 * n)
        hi = max(lo + 1, int(0.9 * n))
        kth = (lo, hi - 1) if hi - 1 > lo else lo
        m = np.partition(p, kth, axis=0)[lo:hi].mean(axis=0, dtype=np.float64)
        if float(m.mean()) < self.dark_level:
            return None, "dark"
        self.last_mean = m.copy()
        return m, "ok"

    @staticmethod
    def _scene_luma_lin(bgr):
        """Độ sáng tuyến tính trung bình toàn ảnh lấy mẫu thưa 16x16 bằng cv2.mean SIMD (~0.02 ms)."""
        mean_c = np.array(cv2.mean(bgr[::16, ::16])[:3], dtype=np.float64)
        return max(float(_srgb_to_lin(mean_c / 255.0) @ _LUMA_SYM), 1e-4)

    def update(self, bgr):
        """Chỉ đo thẻ tham chiếu và cập nhật hệ số k (< 0.1 ms), không áp LUT toàn ảnh."""
        m, st = self.measure(bgr)
        self.status = st
        if m is None:
            self._anom_count = 0
            self._anom_card_y = None
            return self.status

        m_lin = np.maximum(_srgb_to_lin(m / 255.0), 1e-6)
        if self.max_chroma_ratio > 1.0 and (
            float(m_lin.max() / m_lin.min()) > self.max_chroma_ratio
        ):
            self.status = "colored_occluded"
            self._anom_count = 0
            self._anom_card_y = None
            return self.status

        t_srgb = self.target / 255.0
        t_srgb_pre = (t_srgb**self.gamma) if abs(self.gamma - 1.0) > 1e-3 else t_srgb
        t_lin = float(_srgb_to_lin(t_srgb_pre))
        card_y = max(float(m_lin @ _LUMA_SYM), 1e-4)
        if self.scene_guard:
            scene_y = self._scene_luma_lin(bgr)
            if self._prev_card_y is not None and self._prev_scene_y is not None:
                d_card = math.log(card_y / self._prev_card_y)
                d_scene = math.log(scene_y / self._prev_scene_y)
                if (
                    abs(d_card) > self.scene_jump_log
                    and abs(d_card - d_scene) > self.scene_jump_log
                ):
                    dark_ref = 0.08 if self.wb_only else min(0.15, 0.25 * t_lin)
                    recover_bright = d_card > 0.0 and self._prev_card_y < dark_ref
                    if not recover_bright:
                        if (
                            self._anom_card_y is not None
                            and abs(math.log(card_y / self._anom_card_y)) < 0.12
                        ):
                            self._anom_count += 1
                            self._anom_card_y = 0.2 * card_y + 0.8 * self._anom_card_y
                        else:
                            self._anom_count = 1
                            self._anom_card_y = card_y
                        if self._anom_count < self.scene_relock_frames:
                            self.status = "occluded_uniform"
                            return self.status
                    self._prev_card_y = card_y
                    self._prev_scene_y = scene_y
                    self._anom_count = 0
                    self._anom_card_y = None
                else:
                    self._anom_count = 0
                    self._anom_card_y = None
                    self._prev_card_y = (
                        1.0 - self.alpha
                    ) * self._prev_card_y + self.alpha * card_y
                    self._prev_scene_y = (
                        1.0 - self.alpha
                    ) * self._prev_scene_y + self.alpha * scene_y
            else:
                self._prev_card_y = card_y
                self._prev_scene_y = scene_y

        k_raw = (card_y / m_lin) if self.wb_only else (t_lin / m_lin)
        k = np.clip(k_raw, self.k_min, self.k_max)
        if np.any((k_raw > self.k_max) | (k_raw < self.k_min)):
            self.status = "clamped"
        self.k = k if self.k is None else (1.0 - self.alpha) * self.k + self.alpha * k
        return self.status

    def apply_lut(self, bgr):
        """Áp bảng tra 256x3 đã lưu đệm (gộp chuẩn hóa màu + nâng sáng gamma cố định)."""
        if self.k is None:
            return bgr
        if (
            self._lut is None
            or self._lut_k is None
            or self._lut_gamma != self.gamma
            or float(np.max(np.abs(self.k - self._lut_k))) > 1e-4
        ):
            lin = _srgb_tables()
            use_g = abs(self.gamma - 1.0) > 1e-3
            inv_g = 1.0 / self.gamma
            cols = []
            for kc in self.k:
                srgb = _lin_to_srgb(lin * kc)
                if use_g:
                    srgb = np.power(srgb, inv_g)
                cols.append(np.round(srgb * 255.0))
            self._lut = np.stack(cols, axis=1).astype(np.uint8).reshape(1, 256, 3)
            self._lut_k = self.k.copy()
            self._lut_gamma = self.gamma
        return cv2.LUT(bgr, self._lut)

    def apply(self, bgr):
        self.update(bgr)
        return self.apply_lut(bgr)


# ----------------------------------------------------------------------------- chỉ số chất lượng
def color_metrics(frames):
    """frames: list ảnh BGR của cảnh đứng yên."""
    g = [cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in frames]
    g0 = g[len(g) // 2]
    f0 = frames[len(frames) // 2].astype(np.float32)
    means = f0.reshape(-1, 3).mean(axis=0)  # B, G, R
    noise = [
        np.std(a.astype(np.float32) - b.astype(np.float32)) / np.sqrt(2)
        for a, b in zip(g, g[1:])
    ]
    return {
        "brightness": float(g0.mean()),
        "contrast": float(g0.std()),
        "clip_high_pct": float(100 * np.mean(g0 >= 250)),
        "clip_low_pct": float(100 * np.mean(g0 <= 5)),
        "sharpness": float(cv2.Laplacian(g0, cv2.CV_64F).var()),
        "noise": float(np.median(noise)) if noise else float("nan"),
        "cast_pct": float(100 * (means.max() - means.min()) / max(means.mean(), 1e-6)),
        "bgr_mean": [round(float(v), 1) for v in means],
        "flicker_pct": float(
            100
            * np.std([x.mean() for x in g])
            / max(np.mean([x.mean() for x in g]), 1e-6)
        ),
    }


def plane_fit(depth_m, K, roi, D=None, outlier_mm=10.0):
    """Khớp mặt phẳng trong roi (u0, v0, u1, v1), bỏ điểm ngoại lai (vật lạ) qua 3 vòng."""
    u0, v0, u1, v1 = roi
    z = depth_m[v0:v1, u0:u1].astype(np.float64)
    vv, uu = np.mgrid[v0:v1, u0:u1].astype(np.float64)
    m = z > 0
    if m.sum() < 100:
        return {
            "rms_mm": float("nan"),
            "p99_mm": float("nan"),
            "bowl_mm": float("nan"),
            "n": int(m.sum()),
            "resid": None,
        }
    if D is not None and np.any(np.abs(np.asarray(D, float)) > 0):
        pts = np.column_stack([uu[m], vv[m]]).reshape(-1, 1, 2)
        xn, yn = cv2.undistortPoints(pts, K, np.asarray(D, float)).reshape(-1, 2).T
    else:
        xn, yn = (uu[m] - K[0, 2]) / K[0, 0], (vv[m] - K[1, 2]) / K[1, 1]
    zz = z[m]
    x, y = xn * zz, yn * zz
    keep = np.ones_like(zz, bool)
    for _ in range(3):
        A = np.column_stack([x, y, np.ones_like(x)])
        coef, *_ = np.linalg.lstsq(A[keep], zz[keep], rcond=None)
        r = zz - A @ coef
        keep = np.abs(r) < outlier_mm / 1000.0
        if keep.sum() < 100:
            keep = np.ones_like(zz, bool)
            break
    rk = r[keep] * 1000
    xc, yc = x[keep] - x[keep].mean(), y[keep] - y[keep].mean()
    rho2 = xc**2 + yc**2
    A2 = np.column_stack([xc, yc, np.ones_like(xc), rho2])
    c2, *_ = np.linalg.lstsq(A2, zz[keep], rcond=None)
    bowl = float(-c2[3] * rho2.max() * 1000)
    resid = np.full(z.shape, np.nan)
    idx = np.flatnonzero(m.ravel())
    rr = np.full(zz.shape, np.nan)
    rr[keep] = rk
    resid.ravel()[idx] = rr
    return {
        "rms_mm": float(np.sqrt(np.mean(rk**2))),
        "p99_mm": float(np.percentile(np.abs(rk), 99)),
        "bowl_mm": bowl,
        "n": int(keep.sum()),
        "resid": resid,
    }


def plane_rms(depth_m, K, roi, D=None):
    """RMS (mm) và số điểm của mặt phẳng khớp trong roi (giữ cho mã cũ)."""
    f = plane_fit(depth_m, K, roi, D)
    return f["rms_mm"], f["n"]


def depth_metrics(stack, K=None, roi=None, D=None):
    """stack: list ảnh độ sâu của cảnh đứng yên, float mét hoặc uint16 mm."""
    import warnings

    h, w = stack[0].shape
    to_m = (
        (lambda a: a.astype(np.float32) / 1000.0)
        if stack[0].dtype == np.uint16
        else (lambda a: a)
    )
    c = np.stack([to_m(f[h // 4 : 3 * h // 4, w // 4 : 3 * w // 4]) for f in stack])
    valid_all = np.all(c > 0, axis=0)
    tstd = (
        np.std(c, axis=0)[valid_all] * 1000 if valid_all.any() else np.array([np.nan])
    )
    last = to_m(stack[-1])
    fm = flying_mask(last, 0.008, 0.02)
    out = {
        "fill_center_pct": float(100 * np.mean(c > 0)),
        "temporal_std_mm": float(np.median(tstd)),
        "temporal_std_p95_mm": float(np.percentile(tstd, 95)),
        "flying_pct": float(100 * fm.sum() / max((last > 0).sum(), 1)),
    }
    del c
    if K is not None:
        roi = roi or (w // 2 - 40, h // 2 - 40, w // 2 + 40, h // 2 + 40)
        u0, v0, u1, v1 = roi
        st = np.stack([to_m(f[v0:v1, u0:u1]) for f in stack]).astype(np.float32)
        st[st <= 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            crop = np.nan_to_num(np.nanmedian(st, axis=0))
        med = np.zeros((h, w), np.float32)
        med[v0:v1, u0:u1] = crop
        f = plane_fit(med, K, roi, D)
        out["plane_rms_mm"], out["plane_n"] = f["rms_mm"], f["n"]
        out["plane_p99_mm"], out["plane_bowl_mm"] = f["p99_mm"], f["bowl_mm"]
        out["_plane_resid"] = f["resid"]
    return out
