#!/bin/sh
set -eu
export ASAN_OPTIONS=detect_leaks=0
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
python3 -B tests/check_group.py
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
