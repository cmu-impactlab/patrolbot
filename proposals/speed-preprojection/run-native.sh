#!/usr/bin/env bash
# OFFLINE disposable overlay only. No network, hardware, production launch or service.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
stage=$(mktemp -d /tmp/patrolbot-preprojection.XXXXXX)
printf 'Evidence and disposable build: %s\n' "$stage"
docker --host unix:///var/run/docker.sock run --rm --pull=never --network=none --ipc=private \
  --user "$(id -u):$(id -g)" --cap-drop=ALL --security-opt=no-new-privileges --read-only \
  --pids-limit=160 --memory=5g --cpus=2 --tmpfs /tmp:rw,nosuid,nodev,mode=1777,size=256m \
  --env HOME=/tmp --env ROS_LOG_DIR=/tmp/ros-log --env ROS_DOMAIN_ID=197 \
  --env ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST --env ROS_STATIC_PEERS= \
  --mount "type=bind,src=$PWD,dst=/study,readonly" \
  --mount "type=bind,src=$stage,dst=/build" --workdir /build --entrypoint /bin/bash \
  sha256:9d0deb9d528b165724c802d8c78dd197916dde63d270bf3db615284b02c03e0b -ec '
    source /opt/ros/jazzy/setup.bash
    source /opt/scoped-native/install/setup.bash
    python3 -B /study/proposals/speed-preprojection/prepare_native.py
    MAKEFLAGS=-j2 timeout -k 10s 600s colcon build --base-paths src \
      --packages-select nav2_regulated_pure_pursuit_controller --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=OFF
    export LD_LIBRARY_PATH=/build/build/nav2_regulated_pure_pursuit_controller:$LD_LIBRARY_PATH
    sha256sum build/nav2_regulated_pure_pursuit_controller/libnav2_regulated_pure_pursuit_controller.so \
      build/nav2_regulated_pure_pursuit_controller/offline_preprojection_test
    ldd build/nav2_regulated_pure_pursuit_controller/offline_preprojection_test | grep -E "regulated_pure|costmap"
    timeout -k 5s 60s build/nav2_regulated_pure_pursuit_controller/offline_preprojection_test
    python3 -B -m pytest -p no:cacheprovider --basetemp=/build/pytest -q \
      /study/proposals/speed-preprojection/test_portable.py \
      /study/ros2_ws/src/patrolbot_navigation/test/test_autonomous_speed_policy.py \
      /study/ros2_ws/src/patrolbot_navigation/test/test_autonomous_speed_output.py \
      /study/ros2_ws/src/patrolbot_navigation/test/test_autonomous_speed_apply.py
  ' 2>&1 | tee "$stage/native.log"
