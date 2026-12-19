"""Offline mapping candidate from three independently measured stationary poses.
Never commands the robot, generates firmware config, or authorizes motion.
"""
import argparse
import json
from fractions import Fraction
from pathlib import Path
from group_test import passed, uart_integrity, MCU_ERRORS

LIMITS = [(-9000, 9000), (-2000, 11500), (-4000, 12000),
          (-12000, 6500), (-12000, 12000), (-18000, 6500)]


def integer(x):
    return type(x) is int


def read_pose(entry, base):
    cd = entry["joint_cd"]
    u = entry["uncertainty_cd"]
    if len(cd) != 6 or len(u) != 6 or any(
            not integer(q) or not lo <= q <= hi or not integer(e) or not 0 <= e <= 50
            for q, e, (lo, hi) in zip(cd, u, LIMITS)):
        raise ValueError("Six measured joint angles and uncertainties in centidegrees required")
    path = (base / entry["capture"]).resolve()
    log = json.loads(path.read_text(encoding="utf-8"))
    report = log["report"]
    final = log["final"]
    if (log["result"] != "PASS" or log["test"] != "T09" or not passed(report)
            or uart_integrity(log["uart"]) or not log["uart_startup"]["qualified"]
            or any(log["last_telemetry"][k] for k in MCU_ERRORS)
            or final["preop"] != 63 or final["live"] != 63 or final["bus_fault"]
            or final["motion_enabled"] or final["configured_node"]
            or final["scan_ok_count"] != 216
            or any(not integer(a["position"]) or not -(2**31) <= a["position"] < 2**31
                   or not 0 <= a["peak_drift"] <= 4 for a in report["axes"])):
        raise ValueError("Requires stationary, successful standalone T09 report (<=4 raw-count drift)")
    return cd, u, [a["position"] for a in report["axes"]], path


def fit(poses):
    if len(poses) != 3 or len({p[3] for p in poses}) != 3:
        raise ValueError("Require three distinct T09 captures; third pose is independent validation")
    maps = []
    for j, (lo, hi) in enumerate(LIMITS):
        a,b,c = [(p[0][j],p[1][j],p[2][j]) for p in poses]
        dq = b[0]-a[0]
        if abs(dq) < 500 or not min(a[0],b[0])+100 <= c[0] <= max(a[0],b[0])-100:
            raise ValueError(f"J{j+1}: insufficient calibration span or independent interior pose")
        if abs(dq) <= 10*(a[1]+b[1]):
            raise ValueError(f"J{j+1}: angle uncertainty too high for calibration span")
        scale = Fraction(b[2]-a[2],dq)
        if not scale or abs(scale.numerator) >= 2**31 or scale.denominator > 36000:
            raise ValueError(f"J{j+1}: invalid raw scale")
        estimate = a[2]+scale*(c[0]-a[0])
        residual = abs(estimate-c[2])
        # Worst-case angular uncertainty of interpolated endpoints + third pose;
        # add 8 raw counts for the two independently observed positions.
        t = Fraction(c[0]-a[0],dq)
        tolerance = 8+abs(scale)*((1-t)*a[1]+t*b[1]+c[1])
        if residual > tolerance:
            raise ValueError(f"J{j+1}: independent residual exceeds uncertainty budget")
        for q in (lo,hi):
            raw = a[2]+scale*(q-a[0])
            if not -(2**31) <= raw <= 2**31-1:
                raise ValueError(f"J{j+1}: raw range overflow")
        maps.append(dict(anchor_cd=a[0],anchor_raw=a[2],num=abs(scale.numerator),
                         den=scale.denominator,sign=1 if scale>0 else -1,
                         residual_raw=float(residual),tolerance_raw=float(tolerance)))
    return maps


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("observations",type=Path)
    args=p.parse_args()
    try:
        data=json.loads(args.observations.read_text(encoding="utf-8"))
        poses=[read_pose(x,args.observations.parent) for x in data["poses"]]
        print(json.dumps(dict(status="CANDIDATE_ONLY",motion_authorized=False,
                              maps=fit(poses),captures=[str(x[3]) for x in poses]),indent=2))
    except (OSError,ValueError,TypeError,KeyError,IndexError) as e:
        p.exit(1,f"Rejected: {e}\n")


if __name__=="__main__":
    main()
