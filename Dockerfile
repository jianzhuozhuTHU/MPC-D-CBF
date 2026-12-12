# MPC-D-CBF (ICRA 2023) -- ROS 1 Noetic + Gazebo 11 headless replication.
#
# Build:
#   docker build --progress=plain -t osrr/jianzhuozhuthu__mpc-d-cbf:demo .
#
# Run the headless demo (Jackal in Gazebo, 8 cylinders of which 4 move; the MPC-D-CBF
# local planner drives the robot from (-10,0) to (9,0); a monitor checks goal reach and
# clearance to every cylinder and prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_mpcdcbf -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=92 \
#       osrr/jianzhuozhuthu__mpc-d-cbf:demo
#   (optional env: DEMO_TIMEOUT=<sim seconds, default 150>)
#
# Original (GUI) workflow, X11 host:
#   xhost +local:docker
#   docker run --rm -it -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#       osrr/jianzhuozhuthu__mpc-d-cbf:demo bash -c \
#       "roslaunch scene dynamic.launch & sleep 15; roslaunch local_planner local_planner.launch"
#
# CPU only: Gazebo's HDL-32E plugin is used with gpu=false, so no GPU is needed.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1

# The ROS 1 apt signing key shipped in old images expired in 2025: refresh it.
RUN rm -f /etc/apt/sources.list.d/ros1-latest.list /usr/share/keyrings/ros1-latest-archive-keyring.gpg \
    && apt-get update -o Acquire::AllowInsecureRepositories=true || true \
    && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
         > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-velodyne-description ros-noetic-velodyne-gazebo-plugins \
        ros-noetic-hector-gazebo-plugins ros-noetic-gazebo-ros-control \
        ros-noetic-diff-drive-controller ros-noetic-joint-state-controller \
        ros-noetic-controller-manager ros-noetic-twist-mux \
        ros-noetic-interactive-marker-twist-server \
        ros-noetic-grid-map-core ros-noetic-grid-map-ros ros-noetic-grid-map-octomap \
        ros-noetic-grid-map-msgs ros-noetic-rviz-visual-tools ros-noetic-pcl-ros \
        ros-noetic-tf-conversions ros-noetic-octomap \
        ros-noetic-sick-tim ros-noetic-lms1xx ros-noetic-pointgrey-camera-description \
        ros-noetic-flir-camera-description ros-noetic-cpr-onav-description \
        libcgal-dev libgmp-dev libeigen3-dev python3-pip \
    && rm -rf /var/lib/apt/lists/*

# CasADi (with bundled IPOPT) for the MPC-D-CBF planner.
RUN pip3 install "casadi==3.6.3" "numpy<1.25"

COPY . /catkin_ws/src/MPC-D-CBF
WORKDIR /catkin_ws
# Fix an intermittent infinite loop in the obstacle tracker (see docker/patches/km_nan_guard.sh).
RUN bash src/MPC-D-CBF/docker/patches/km_nan_guard.sh src/MPC-D-CBF
RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" \
    && chmod +x src/MPC-D-CBF/local_planner/scripts/*.py src/MPC-D-CBF/jackal/jackal_description/scripts/env_run src/MPC-D-CBF/docker/*.sh src/MPC-D-CBF/docker/osrr_demo/scripts/*.py \
    && echo ". /catkin_ws/devel/setup.bash" >> /root/.bashrc

ENTRYPOINT ["/catkin_ws/src/MPC-D-CBF/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/MPC-D-CBF/docker/run_demo.sh"]
