"""Shared-depth parameter construction (no ROS imports)."""
def lane_overrides(*, register, inv_offset, auto_offset, hd_rate, hd_threads,
                   fast_threads, fast_decimate, capture_guard, use_sim_time=False):
    """Keep exactly the same per-lane parameters as camera.launch."""
    if fast_decimate <= 1 or fast_threads < 1 or hd_threads == 0 or hd_threads < -1:
        raise ValueError("shared ingress requires two valid depth lanes")

    def guard(inp, out, reserve):
        return {"input_max_age_s": inp if capture_guard else 0.0,
                "output_max_age_s": out if capture_guard else 0.0,
                "filter_reserve_s": reserve if capture_guard else 0.0}

    common = dict(register=register, inv_offset=float(inv_offset),
                  auto_offset=auto_offset, use_sim_time=use_sim_time)
    hd = dict(**common, max_hz=float(hd_rate), **guard(.15, .22, .025))
    if hd_threads > 0:
        hd["threads"] = hd_threads
    fast = dict(**common, threads=fast_threads, decimate=fast_decimate,
                output="/camera/depth_fast/image_raw", output_info="/camera/depth_fast/camera_info",
                aligned_output="/camera/depth_fast_aligned/image_raw", **guard(.10, .15, .012))
    return hd, fast

