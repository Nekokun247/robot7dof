"""print() của pick_place: luồng lập trước gom lời in vào bộ đệm riêng, chỉ in ra khi kết quả lập trước được dùng."""
from __future__ import annotations

import builtins
import threading

_TL = threading.local()


def print(*a, **k):  # noqa: A001
    buf = getattr(_TL, "buf", None)
    if buf is not None and k.get("file") is None:
        buf.append(k.get("sep", " ").join(str(x) for x in a))
        return
    builtins.print(*a, **k)
