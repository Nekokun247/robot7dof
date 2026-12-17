"""Lõi C++ của robot7dof_bridge.geom (xem src/geom_core.cpp). Chưa build được module -> ImportError, geom.py tự
chạy bản Python."""
import coal  # noqa: F401  - nạp libcoal.so trước module C++

from ._geom_core import Kernel  # noqa: F401
