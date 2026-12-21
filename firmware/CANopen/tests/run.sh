#!/bin/sh
set -eu
export ASAN_OPTIONS=detect_leaks=0
export UBSAN_OPTIONS=halt_on_error=1
cd "$(dirname "$0")/.."
d=$(mktemp -d)
trap 'rm -rf "$d"' EXIT
run_test(){
 cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test.c App/Src/co.c "$@" -o "$d/test"
 "$d/test"
}
run_test
run_test -DCO_ARM=1 -DCO_PROFILE=1 -DCO_HOME_METHOD=-2 -DCO_PP_SPEED=5 -DCO_JOG_MAX=5 -DCO_RAMP=10
python3 -B tests/check.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_diag.c -o "$d/diag"
"$d/diag"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_scan.c App/Src/co_scan.c App/Src/co.c -o "$d/scan"
"$d/scan"
python3 -B tests/check_commission.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_hold.c App/Src/co_group.c App/Src/co_hold.c App/Src/co_scan.c App/Src/co.c -o "$d/hold"
"$d/hold"
python3 -B tests/check_hold_host.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_HOME_WIRE=1 -DCO_FEEDBACK_WINDOW=1 tests/test_probe.c App/Src/pdo_probe.c App/Src/home_wire.c App/Src/feedback_window.c App/Src/traj_rx.c App/Src/co.c -o "$d/wire"
"$d/wire" > "$d/pages"
grep "^PASS " "$d/pages"
python3 -B tests/check_group.py "$d/pages"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_probe.c App/Src/pdo_probe.c App/Src/traj_rx.c App/Src/co.c -o "$d/probe"
"$d/probe"
for mode in 1 2; do
    cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_GROUP_BENCH=$mode tests/test_drive.c App/Src/group_drive.c App/Src/pdo_probe.c App/Src/co_hold.c App/Src/co_scan.c App/Src/co.c -o "$d/drive"
    "$d/drive"
done
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_uart_rx.c -o "$d/uart_rx"
"$d/uart_rx"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_ros_contract.c App/Src/traj_rx.c App/Src/co.c -o "$d/ros_contract"
"$d/ros_contract"
# T12 shadow and actual passive PDO transport regression.
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_TRAJ_SHADOW=1 tests/test_shadow.c App/Src/traj_shadow.c App/Src/co.c -o "$d/shadow"
"$d/shadow"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_TRAJ_SHADOW=1 tests/test_probe.c App/Src/pdo_probe.c App/Src/traj_shadow.c App/Src/traj_rx.c App/Src/co.c -o "$d/shadow_probe"
"$d/shadow_probe"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_csp_reference.c App/Src/csp_reference.c App/Src/co.c -o "$d/csp_ref"
"$d/csp_ref"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_TRAJ_SHADOW=1 -DCO_CSP_MODEL=1 tests/test_probe.c App/Src/pdo_probe.c App/Src/traj_shadow.c App/Src/traj_rx.c App/Src/co.c App/Src/csp_reference.c App/Src/csp_model.c -o "$d/model_probe"
"$d/model_probe"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_TRAJ_SHADOW=1 -DCO_CSP_MODEL=1 -DMODEL_EXPECTED_HASH=3766415542u tests/test_shadow.c App/Src/traj_shadow.c App/Src/co.c App/Src/csp_reference.c App/Src/csp_model.c -o "$d/model_stream"
"$d/model_stream"
python3 -B tests/check_csp_host.py
python3 -B tests/check_t13_patch.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_home_audit.c App/Src/home_audit.c App/Src/co.c -o "$d/home_audit"
"$d/home_audit"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_csp_session.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/session"
"$d/session"
python3 -B tests/check_home_audit.py
printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc -DCO_HOME_AUDIT=1 - >/dev/null
if printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc -DCO_HOME_AUDIT=1 -DCO_PDO_PROBE=1 - >"$d/forbidden" 2>&1; then
    echo "Unsafe mixed audit/PDO build accepted"; exit 1
fi
echo "PASS T14 exclusive build guard"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_home_sequence.c App/Src/home_sequence.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/home_sequence"
"$d/home_sequence"
python3 -B tests/check_coordinate.py
python3 -B tests/check_direction.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_HOME_AUDIT=1 tests/test_preflight.c App/Src/home_audit.c App/Src/co.c -o "$d/preflight"
python3 -B tests/check_preflight.py "$d/preflight"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc tests/test_home_controller.c App/Src/home_controller.c App/Src/home_sequence.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/controller"
"$d/controller"
python3 -B tests/check_preflight.py "$d/preflight" --installed
python3 -B tests/check_preflight.py "$d/preflight" --transport
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DT18_SIL tests/test_home_transport.c App/Src/home_transport.c App/Src/home_controller.c App/Src/home_sequence.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/transport"
"$d/transport"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_HOME_AUDIT=1 tests/test_home_shadow.c App/Src/home_shadow.c App/Src/home_audit.c App/Src/home_transport.c App/Src/home_controller.c App/Src/home_sequence.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/home_shadow"
python3 -B tests/check_preflight.py "$d/preflight" --transport "$d/home_shadow"

for flags in "-DCO_PDO_PROBE=0" "-DCO_PDO_PROBE=1 -DCO_TRAJ_SHADOW=1" "-DCO_PDO_PROBE=1 -DCO_GROUP_BENCH=1" "-DCO_PDO_PROBE=1 -DCO_ARM=1"; do
    if printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc -DCO_HOME_WIRE=1 $flags - >"$d/forbidden" 2>&1; then
        echo "Unsafe T20 build accepted"; exit 1
    fi
done
echo "PASS T20 exclusive build guards"
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    tests/test_robot_runtime.c App/Src/robot_runtime.c App/Src/home_sequence.c \
    App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/runtime"
"$d/runtime"

cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    tests/test_feedback_audit.c App/Src/feedback_audit.c App/Src/co.c -o "$d/feedback"
"$d/feedback" > "$d/feedback_pages"
grep "^PASS " "$d/feedback_pages"
python3 -B tests/check_feedback_audit.py "$d/feedback_pages"
printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc -DCO_HOME_AUDIT=1 -DCO_FEEDBACK_AUDIT=1 - >/dev/null
for flags in "-DCO_FEEDBACK_AUDIT=1" "-DCO_FEEDBACK_AUDIT=1 -DCO_HOME_AUDIT=1 -DCO_PDO_PROBE=1" "-DCO_FEEDBACK_AUDIT=1 -DCO_HOME_AUDIT=1 -DCO_ARM=1"; do
    if printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc $flags - >"$d/forbidden" 2>&1; then
        echo "Unsafe T21 build accepted"; exit 1
    fi
done
echo "PASS T21 exclusive read-only build guards"

cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    tests/test_feedback_window.c App/Src/feedback_window.c App/Src/co.c -o "$d/qualification"
"$d/qualification"
printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc -DCO_HOME_WIRE=1 -DCO_PDO_PROBE=1 -DCO_FEEDBACK_WINDOW=1 - >/dev/null
for flags in "-DCO_FEEDBACK_WINDOW=1" "-DCO_FEEDBACK_WINDOW=1 -DCO_HOME_WIRE=1 -DCO_PDO_PROBE=1 -DCO_ARM=1" "-DCO_FEEDBACK_WINDOW=1 -DCO_HOME_WIRE=1 -DCO_PDO_PROBE=1 -DCO_HOME_AUDIT=1"; do
    if printf '#include "commission.h"\n' | cc -E -x c -IApp/Inc $flags - >"$d/forbidden" 2>&1; then
        echo "Unsafe T22 build accepted"; exit 1
    fi
done
echo "PASS T22 exclusive build guards"
python3 -B tests/check_feedback_evidence.py
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc -DCO_PDO_PROBE=1 -DCO_HOME_WIRE=1 \
    tests/test_probe.c App/Src/pdo_probe.c App/Src/home_wire.c App/Src/traj_rx.c App/Src/co.c -o "$d/legacy_wire"
"$d/legacy_wire" > "$d/legacy_wire_pages"
echo "PASS T20/T20C native binary without optional T22 trace storage"

cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    tests/test_readiness_pages.c App/Src/robot_runtime.c App/Src/feedback_window.c \
    App/Src/home_sequence.c App/Src/csp_session.c App/Src/csp_reference.c App/Src/co.c -o "$d/readiness"
python3 -B tests/check_readiness.py "$d/readiness"

for mask in 63 16; do
    cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
       -DCO_GROUP_BENCH=3 -DTEST_MASK="$mask" -DCO_HOME_MASK="$mask" tests/test_home_run.c App/Src/home_install.c App/Src/home_run.c \
       App/Src/group_drive.c App/Src/pdo_probe.c App/Src/co_hold.c App/Src/co_scan.c \
       App/Src/home_sequence.c App/Src/csp_reference.c App/Src/co.c -o "$d/home_run"
    "$d/home_run"
done

# Explicit zero inhibits HOME. The second build uses the calibrated firmware defaults.
for scale_flags in "-DCO_PP_V_PER_RPM=0" ""; do
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
   -DCO_GROUP_BENCH=3 -DCO_LOCAL_HOME=1 $scale_flags -DTEST_MASK=63 -DCO_HOME_MASK=63 \
   tests/test_home_run.c App/Src/home_install.c App/Src/home_run.c App/Src/group_drive.c \
   App/Src/pdo_probe.c App/Src/co_hold.c App/Src/co_scan.c App/Src/home_sequence.c \
   App/Src/csp_reference.c App/Src/co.c -o "$d/local_home"
"$d/local_home"
done

# T24 local startup regression: real group scan path, not just synthetic drive setup.
cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    -DCO_GROUP_BENCH=3 -DCO_LOCAL_HOME=1 tests/test_hold.c App/Src/co_group.c App/Src/co_hold.c App/Src/co_scan.c App/Src/co.c -o "$d/local_scan"
"$d/local_scan"

cc -std=c11 -Wall -Wextra -Werror -g -fsanitize=undefined,address -no-pie -IApp/Inc \
    -DCO_GROUP_BENCH=3 -DCO_LOCAL_HOME=1 -DCO_ROS2=1 tests/test_ros_motion.c \
    App/Src/ros_motion.c App/Src/home_install.c App/Src/co.c -o "$d/ros_motion"
"$d/ros_motion"
