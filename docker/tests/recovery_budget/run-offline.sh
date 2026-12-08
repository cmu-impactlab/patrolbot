#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 && ! ( $# == 4 && $3 == --bridge-wire ) ]]; then
    printf 'Usage: bash %s CACHED_NAV2_IMAGE NEW_EVIDENCE_DIRECTORY [--bridge-wire INTERFACE_INSTALL]\n' "$0" >&2
    exit 2
fi

root=$(git -C "$(dirname -- "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)
image=$1
mkdir -- "$2"
evidence=$(realpath -- "$2")
fixture="$root/docker/tests"
config="$root/ros2_ws/src/patrolbot_navigation/config"
docker=(docker --host unix:///var/run/docker.sock)
image=$("${docker[@]}" image inspect --format '{{.Id}}' "$image")
printf '%s\n' "$image" > "$evidence/image-id.txt"
git -C "$root" rev-parse HEAD > "$evidence/source-head.txt"
sha256sum "$fixture/integration_recovery_tree.py" "$fixture/recovery_budget/"*.py \
    "$fixture/recovery_budget/"*.hpp "$fixture/recovery_budget/"*.cpp \
    "$fixture/recovery_budget/run-offline.sh" \
    "$root/ros2_ws/src/patrolbot_bridge/patrolbot_bridge/"{bridge_node,drive_generations}.py \
    "$root/ros2_ws/src/patrolbot_bridge/test/test_fake_sbc_integration.py" \
    "$config/behavior_trees/"*.xml > "$evidence/inputs.sha256"

container=("${docker[@]}" run --rm --pull=never --network=none --read-only
    --security-opt=no-new-privileges --cap-drop=ALL --user "$(id -u):$(id -g)"
    --shm-size=192m --tmpfs /tmp:rw,nosuid,nodev,size=128m
    -e HOME=/tmp --entrypoint /entrypoint.sh)
mkdir -- "$evidence/build"
"${container[@]}" \
    --mount "type=bind,src=$fixture/recovery_budget,dst=/source,readonly" \
    --mount "type=bind,src=$evidence/build,dst=/build" \
    "$image" bash -ec '
        g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror /source/test_recovery_budget.cpp -o /build/test-policy
        /build/test-policy
        g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror /source/test_private_retirement.cpp -o /build/test-private-retirement
        /build/test-private-retirement
        cmake -S /source -B /build -DCMAKE_BUILD_TYPE=Release
        cmake --build /build -j2
        sha256sum /build/libpatrolbot_offline_recovery_budget.so
    ' > "$evidence/build.log" 2>&1

modes=(exhaust fault-clears budget-follow budget-backup budget-thaw
    budget-reject-cancel budget-late-ack)
extra=()
probe_args=()
if [[ $# == 4 ]]; then
    interfaces=$(realpath -- "$4")
    printf '%s\n' "$interfaces" > "$evidence/interface-install.txt"
    extra+=(--mount "type=bind,src=$interfaces,dst=/interfaces,readonly")
    probe_args+=(--bridge-wire)
    modes=(budget-reject-cancel)
fi
failed=0
for tree in to-pose through-poses; do
    for mode in "${modes[@]}"; do
        run="$evidence/$tree-$mode"
        mkdir -- "$run"
        status=0
        "${container[@]}" -e ROS_LOG_DIR=/tmp/ros -e ROS_DOMAIN_ID=97 -e ROS_LOCALHOST_ONLY=1 \
            -e PATROLBOT_ISOLATED_TEST=1 -e PYTHONDONTWRITEBYTECODE=1 \
            --mount "type=bind,src=$root,dst=/validation,readonly" \
            --mount "type=bind,src=$config,dst=/opt/patrolbot_ws/install/patrolbot_navigation/share/patrolbot_navigation/config,readonly" \
            --mount "type=bind,src=$evidence/build,dst=/probe,readonly" \
            --mount "type=bind,src=$run,dst=/out" \
            "${extra[@]}" "$image" bash -ec '
                if [[ -f /interfaces/local_setup.bash ]]; then
                    source /interfaces/local_setup.bash
                fi
                export PYTHONPATH=/validation/ros2_ws/src/patrolbot_bridge:$PYTHONPATH
                export LD_LIBRARY_PATH=/probe:$LD_LIBRARY_PATH
                exec timeout --kill-after=5s 130s python3 -u /validation/docker/tests/integration_recovery_tree.py \
                    --tree "$1" --mode "$2" --output /out/trace.json "${@:3}"
            ' bash "$tree" "$mode" "${probe_args[@]}" > "$run/container.log" 2>&1 || status=$?
        if [[ "$mode" == budget-thaw && "$status" == 0 ]]; then
            grep -Fq 'Offline FollowPath progress cleared recovery budget' "$run/container.log" || status=1
        fi
        printf '%s\n' "$status" > "$run/returncode"
        printf '%s %s: %s\n' "$tree" "$mode" "$status"
        if (( status != 0 )); then
            failed=1
        fi
    done
done
exit "$failed"
