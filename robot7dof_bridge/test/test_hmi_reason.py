"""Mã lý do cho màn hình giám sát. Đọc thẳng mã nguồn để câu lỗi MỚI không lọt lên màn hình mà không ai phân loại."""
import ast
import re
import sys
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PKG), str(PKG / "robot7dof_bridge")]

from robot7dof_bridge import cycle_timer, hmi_reason as hr, pc_tool      # noqa: E402

SRC = PKG / "robot7dof_bridge"
UNITY = PKG.parent / "Unity_DigitalTwin" / "Assets" / "Scripts" / "HmiText.cs"


def text_of(node):
    """Chuỗi của một biểu thức; phần thay đổi lúc chạy thay bằng 'X'."""
    if isinstance(node, ast.Constant):
        return str(node.value)
    if isinstance(node, ast.JoinedStr):
        return "".join(v.value if isinstance(v, ast.Constant) else "X" for v in node.values)
    return None


def raised(files, names):
    for f in files:
        for n in ast.walk(ast.parse((SRC / f).read_text(encoding="utf-8"))):
            if isinstance(n, ast.Raise) and isinstance(n.exc, ast.Call) and getattr(n.exc.func, "id", "") in names and n.exc.args:
                t = text_of(n.exc.args[0])
                if t is not None and t.strip("X: "):
                    yield f"{f}:{n.lineno}", t


def test_every_fail_text_has_a_code():
    got = list(raised(("pick_place.py", "pick_access.py", "grasp_candidates.py", "pick_vision.py", "pick_safety.py"), {"Fail", "PlanFail"}))
    assert len(got) >= 12
    bad = [x for x in got if hr.code_of(x[1]) in ("", "OTHER")]
    assert not bad, bad


def test_every_service_error_has_a_code():
    got = list(raised(("move_pose.py", "motion_exec.py", "far_move.py", "online_exec.py"), {"RuntimeError", "TimeoutError"}))
    assert len(got) >= 10
    bad = [x for x in got if hr.code_of(x[1]) not in ("SOFTWARE",) and "geom" not in x[1]]
    assert not bad, bad


def test_firmware_reasons():
    assert len(hr.BLOCK_CODES) == len(pc_tool.MOTION_REASON)
    for i in range(1, len(pc_tool.MOTION_REASON)):                       # số của firmware và câu chữ phải cho cùng một mã
        assert hr.code_of(pc_tool.reason_text(i)) == hr.block_code(i), (i, pc_tool.reason_text(i))
    assert hr.block_code(99) == "OTHER"


def test_known_sentences():
    for t, c in (("ĐÃ NHẬN LỆNH STOP lúc 17:00:00: robot đang được giữ. Cho chạy lại: chạy lệnh mới, hoặc gọi /robot/resume", "STOPPED"),
                 ("tới điểm chờ: INVALID_GOAL_CONSTRAINTS", "PLAN_FAILED"), ("về home: START_STATE_INVALID", "PLAN_FAILED"),
                 ("đi: PREEMPTED", "EXEC_FAILED"), ("nhấc: CONTROL_FAILED", "EXEC_FAILED"), ("chọn tư thế: FAILURE", "PLAN_FAILED"),
                 ("tới: GOAL_IN_COLLISION", "GOAL_COLLISION"), ("người dùng huỷ", "CANCELLED"), ("", ""), (None, ""), ("câu lạ", "OTHER"),
                 ("nâng: va chạm sau 40 % quãng đường (link5 - wall)", "PATH_BLOCKED"),
                 ("nâng: chạm giới hạn khớp J4: đích ngoài tầm với theo đường thẳng", "JOINT_LIMIT")):
        assert hr.code_of(t) == c, (t, hr.code_of(t))
    assert {c for c, _ in hr._RULES} | set(hr.BLOCK_CODES) - {""} <= set(hr.CODES)


def test_task_state_carries_code(tmp_path):
    t = cycle_timer.CycleTimer(tmp_path / "c.jsonl")
    t.begin("cube", "m")
    assert t.snapshot()["code"] == ""
    t.end(False, "các ô thả dự kiến đều bị vật cản chiếm chỗ")
    assert t.snapshot()["code"] == "PLACE_BLOCKED"


def test_unity_knows_every_code():
    """Bảng câu bên Unity phải có đủ mã (bỏ qua nếu repo chưa có bản Unity mới)."""
    s = UNITY.read_text(encoding="utf-8") if UNITY.exists() else ""
    if "Reasons" not in s:
        import pytest
        pytest.skip("repo chưa có HmiText.cs bản 3.5")
    have = set(re.findall(r'\{ "([A-Z0-9_]+)",', s))
    assert not set(hr.CODES) - have
