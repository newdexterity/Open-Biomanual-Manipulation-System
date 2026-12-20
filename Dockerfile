# Headless replication image for the New Dexterity Open-Source Bimanual Manipulation
# Platform (OpenBMP / MOAH), ICRA 2024. ROS 1 Noetic, CPU only.
#
# The physical robot (ODrive/CAN arms, ESP32 hands, Polhemus Liberty, CaptoGlove) is not
# needed: the repo's own fake ros_control driver (moa_driver) stands in for the hardware.
# The demo replays the bundled Polhemus recording of the paper's "How are you" motion
# (Software/moah_src/moah_bags/moah_paper_how_r_u_2_actual.7z) through the
# functional-anthropomorphism controllers (ndx_controllers/FuncAntroController, NLopt
# COBYLA IK) for both arms and measures how well the robot wrists/elbows follow the
# operator's wrists/elbows.
#
# Build:  docker build --progress=plain -t osrr/newdexterity__open-biomanual-manipulation-system:demo .
# Run:    docker run --rm osrr/newdexterity__open-biomanual-manipulation-system:demo
# Output: per-arm tracking statistics and a final line "[demo] RESULT: PASS|FAIL".
#         Set DEMO_OUT=/some/dir (e.g. a mounted volume) to keep the CSV samples.
FROM osrf/ros:noetic-desktop-full

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# The image points apt at snapshots.ros.org, which now answers 403: use packages.ros.org
# (still serves Noetic) with the current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
         -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
         > /etc/apt/sources.list.d/ros1.list

# ros_control stack, NLopt (used by func_antro_controller and moa_servoing), MoveIt Servo
# (moa_servoing build dependency), libusb (polhemus_ros_driver), 7z for the bundled bag,
# python-is-python3 (the polhemus_glove scripts start with #!/usr/bin/env python).
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools \
        ros-noetic-ros-control \
        ros-noetic-ros-controllers \
        ros-noetic-moveit-servo \
        ros-noetic-joint-state-publisher \
        libnlopt-cxx-dev \
        libnlopt-dev \
        libusb-dev \
        libusb-1.0-0-dev \
        fxload \
        p7zip-full \
        python3-numpy \
        python-is-python3 \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash moah && mkdir -p /home/moah/catkin_ws && chown moah:moah /home/moah/catkin_ws
WORKDIR /home/moah/catkin_ws
COPY --chown=moah:moah Software/moah_src src/moah_src

USER moah
# The playback remapper script is tracked without the executable bit; roslaunch needs it.
# Build with at most 3 parallel jobs (-p1 package at a time, -j3 make jobs).
RUN chmod +x src/moah_src/polhemus_glove/script/*.py \
    && mkdir -p /home/moah/data \
    && 7z x -y -o/home/moah/data src/moah_src/moah_bags/moah_paper_how_r_u_2_actual.7z > /dev/null \
    && source /opt/ros/noetic/setup.bash \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -p1 -j3 --no-status --summarize

COPY --chown=moah:moah docker src/osrr_demo_files
ENV DEMO_BAG=/home/moah/data/moah_paper_how_r_u_2_actual.bag
CMD ["bash", "/home/moah/catkin_ws/src/osrr_demo_files/run_demo.bash"]
