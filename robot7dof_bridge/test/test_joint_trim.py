"""Khớp đứng đúng giới hạn, số đọc nhiễu ra ngoài: /joint_states phải ở trong giới hạn; vượt thật thì phải thấy được."""
import pytest

bn = pytest.importorskip("robot7dof_bridge.bridge_node")


def test_noise_at_the_limit_is_trimmed_but_a_real_excess_is_shown():
    q = [0.0, -20.0, 0.0, 65.02, 0.0, 0.0, -125.4]
    assert bn.trim_to_limits(q) == [0.0, -20.0, 0.0, 65, 0.0, 0.0, -125]
    assert bn.trim_to_limits([0, 0, 0, 0, 0, 0, 128.0])[6] == 128.0
