#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 4 ]]; then
    printf 'Usage: bash %s CACHED_IMAGE INTERFACE_INSTALL RPP_EVIDENCE NEW_EVIDENCE_DIRECTORY\n' "$0" >&2
    exit 2
fi
root=$(git -C "$(dirname -- "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)
interfaces=$(realpath -- "$2")
rpp=$(realpath -- "$3")
(cd "$rpp" && awk '$2 == "rpp-results.jsonl" { print }' artifact-sha256.txt | sha256sum -c -)
mkdir -- "$4"
out=$(realpath -- "$4")
docker=(docker --host unix:///var/run/docker.sock)
image=$("${docker[@]}" image inspect --format '{{.Id}}' "$1")
printf '%s\n' "$image" > "$out/image-id.txt"
git -C "$root" rev-parse HEAD > "$out/source-head.txt"
printf '%s\n' "$interfaces" > "$out/interface-install.txt"
sha256sum "$rpp/"{base-commit.txt,image-id.txt,rpp-results.jsonl,artifact-sha256.txt} \
    "$root/docker/tests/recovery_handoff/"{integration_bounded_speed_wire.py,integration_generation_handoff.py,run-speed-wire.sh} \
    "$root/ros2_ws/src/patrolbot_bridge/patrolbot_bridge/bridge_node.py" \
    "$root/ros2_ws/src/patrolbot_bridge/test/test_fake_sbc_integration.py" \
    "$root/ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml" \
    "$root/ros2_ws/src/patrolbot-launch/param/defaults/"{mux,smoother}.yaml > "$out/inputs.sha256"
rc=0
"${docker[@]}" run --rm --pull=never --network=none --read-only --cap-drop=ALL \
    --security-opt=no-new-privileges --user "$(id -u):$(id -g)" \
    --shm-size=256m --tmpfs /tmp:rw,nosuid,nodev,size=256m -e HOME=/tmp \
    -e ROS_LOG_DIR=/out/ros -e ROS_DOMAIN_ID=98 -e ROS_LOCALHOST_ONLY=1 \
    -e PATROLBOT_ISOLATED_TEST=1 -e PATROLBOT_RUN_INTEGRATION=1 \
    -e PYTHONDONTWRITEBYTECODE=1 -e SPEED_WIRE_EVIDENCE=/out \
    --mount "type=bind,src=$root,dst=/validation,readonly" \
    --mount "type=bind,src=$interfaces,dst=/interfaces,readonly" \
    --mount "type=bind,src=$rpp,dst=/rpp,readonly" \
    --mount "type=bind,src=$out,dst=/out" --entrypoint /entrypoint.sh "$image" bash -ec '
    source /interfaces/local_setup.bash
    export PYTHONPATH=/validation/ros2_ws/src/patrolbot_bridge:$PYTHONPATH
    exec timeout --kill-after=5s 120s python3 -m pytest -p no:cacheprovider -v \
        /validation/docker/tests/recovery_handoff/integration_bounded_speed_wire.py \
        --junitxml=/out/junit.xml
' > "$out/container.log" 2>&1 || rc=$?
printf '%s\n' "$rc" > "$out/returncode"
cat "$out/container.log"
exit "$rc"
