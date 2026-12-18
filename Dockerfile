# Headless demo image for EGO-Swarm (ICRA 2021, "EGO-Swarm: A Fully Autonomous and
# Decentralized Quadrotor Swarm System in Cluttered Environments").
#
# Ten simulated drones fly the repository's swarm.launch scenario (swap sides of a
# 36 x 20 m random forest) without rviz; docker/demo/swarm_monitor.py records each
# flight and docker/demo/run_demo.bash prints the quantities of the paper's Table II
# (d_fly, average velocity, d_safe, planner computation time) and "[demo] RESULT: PASS|FAIL".
# CPU only: local_sensing is built in its default CPU (point cloud) mode.
#
# Build (from the repository root):
#   docker build -t ego-planner-swarm:demo .
# Run the default trial (the repo's map, 200 cylinders + 200 rings, about 1-2 minutes):
#   docker run --rm ego-planner-swarm:demo
# Table II-style sweep over obstacle densities (cylinders per 720 m2 of forest):
#   docker run --rm -e DEMO_DENSITIES="d0.42:302:0 d0.28:202:0 d0.14:101:0 d0.00:0:0" \
#     -e DEMO_TRIALS=3 ego-planner-swarm:demo
# Other options: DEMO_MAX_VEL (default 2.0 m/s), DEMO_TIMEOUT (s), DEMO_OUT_DIR
# (per-trial JSON and launch logs; mount a volume there to keep them).
# Interactive use with rviz is unchanged: catkin workspace in /ws, see README.md.
FROM osrf/ros:noetic-desktop-full

ARG MAKE_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive
# The image's ROS apt source (snapshots.ros.org/noetic/final) answers 403; only Ubuntu
# packages are needed here, so that source is dropped before apt-get update.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list /etc/apt/sources.list.d/ros*.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
       libarmadillo-dev python3-scipy python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src /ws/src
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${MAKE_JOBS}" -l"${MAKE_JOBS}"

COPY docker/demo /ws/docker/demo
RUN useradd -m -u 1000 swarm && chmod +x /ws/docker/demo/run_demo.bash
USER swarm
ENV WS_DIR=/ws
CMD ["/ws/docker/demo/run_demo.bash"]
