# PERAL (ICRA 2026): FAST-LIO, bringup and the two acados MPC controllers of the
# spherical robot, ROS 2 Humble, CPU only, headless.
#
# Build (2 jobs; --build-arg JOBS=n for more):
#   docker build -t peral:demo .
# Default demo (tracking error of the bundled recordings, closed loop of both controllers):
#   docker run --rm peral:demo
# With the authors' figure-8 bags (docker/fetch_data.sh <data>), also FAST-LIO and the maps:
#   docker run --rm -v <data>:/data:ro peral:demo
FROM ros:humble-perception

ARG JOBS=2
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-venv python3-pip ros-humble-rosbag2-storage-mcap ros-humble-rosbag2 \
        ros-humble-tf-transformations ros-humble-pcl-ros ros-humble-laser-geometry \
        ros-humble-tf2-geometry-msgs libapr1-dev python3-numpy python3-scipy wget \
    && rm -rf /var/lib/apt/lists/*

# livox_ros_driver2 (message types needed by FAST-LIO) links against Livox-SDK2
RUN git clone --depth 1 -b v1.2.5 https://github.com/Livox-SDK/Livox-SDK2.git /tmp/sdk \
    && cmake -S /tmp/sdk -B /tmp/sdk/build && make -C /tmp/sdk/build -j${JOBS} install \
    && rm -rf /tmp/sdk && ldconfig

RUN useradd -m -s /bin/bash demo
USER demo
ENV HOME=/home/demo ACADOS_SOURCE_DIR=/home/demo/acados
WORKDIR /home/demo

# acados commit and renderer of setup_acados.sh
RUN git clone https://github.com/acados/acados.git \
    && cd acados && git checkout 00ca3a45b86f7f4ef5677d76fc912ed890962c4a \
    && git submodule update --init --recursive
RUN cd acados && mkdir -p build && cd build \
    && cmake .. -DACADOS_WITH_QPOASES=ON -DHPIPM_TARGET=GENERIC -DBLASFEO_TARGET=GENERIC \
    && make install -j${JOBS} \
    && wget -q -O ../bin/t_renderer https://github.com/acados/tera_renderer/releases/download/v0.0.34/t_renderer-v0.0.34-linux \
    && chmod +x ../bin/t_renderer
RUN python3 -m venv env && env/bin/pip install --no-cache-dir "numpy<2" \
    && env/bin/pip install --no-cache-dir -e acados/interfaces/acados_template
ENV LD_LIBRARY_PATH=/home/demo/acados/lib

# the 16 cm workspace, plus the controller of the 25 cm robot
COPY --chown=demo haloball_16cm/haloball haloball
COPY --chown=demo haloball_25cm/haloball/src/nmpc_acados haloball/src/nmpc_acados
RUN for p in mpc_controller nmpc_acados; do \
      (cd haloball/src/$p/scripts && /home/demo/env/bin/python create_solver.py) || exit 1; done
RUN . /opt/ros/humble/setup.sh && cd haloball && export MAKEFLAGS=-j${JOBS} \
    && colcon build --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY --chown=demo ["haloball_25cm/csv data collected", "recordings_25cm"]
COPY --chown=demo docker docker
CMD ["bash", "docker/run_demo.sh"]
