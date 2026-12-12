FROM ghcr.io/astral-sh/uv:0.12.17 AS uv

# Pure-Rust native IPOPT + MUMPS solver (ripopt + rmumps) built in an isolated stage so
# the runtime image only ships the ~1.1 MB shared library (matching Ubuntu 22.04 glibc).
FROM ros:humble-ros-base-jammy AS rust-builder
ENV DEBIAN_FRONTEND=noninteractive
ARG RUST_TARGET_CPU=native
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
      | sh -s -- -y --profile minimal --default-toolchain stable
ENV PATH=/root/.cargo/bin:$PATH
WORKDIR /build
COPY rust ./rust
RUN RUSTFLAGS="-C target-cpu=${RUST_TARGET_CPU}" \
    cargo build --release --manifest-path rust/uav3d-mpc/Cargo.toml

FROM ros:humble-ros-base-jammy AS router-builder
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates git meson ninja-build pkg-config \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /build
# mavlink-router v4, including its pinned MAVLink headers.
RUN git clone https://github.com/mavlink-router/mavlink-router.git . \
 && git checkout 42529d55b665e0a9a29e424e186f514c56c2e5b5 \
 && git submodule update --init --recursive \
 && meson setup build --buildtype=release -Dsystemdsystemunitdir=/lib/systemd/system \
 && ninja -C build src/mavlink-routerd

FROM ros:humble-ros-base-jammy
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      git python3-serial python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Third-party drivers live in ext/ (not src/) so the src/ bind mount does not hide them.
# LD19 driver pinned to a known commit. Upstream leaves the pthread include commented out,
# which breaks the build on Ubuntu 22.04 -> uncomment it.
ARG LDLIDAR_COMMIT=bf668a89baf722a787dadc442860dcbf33a82f5a
RUN git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git ext/ldlidar_stl_ros2 \
 && cd ext/ldlidar_stl_ros2 && git checkout ${LDLIDAR_COMMIT} \
 && sed -i 's|//#include <pthread.h>|#include <pthread.h>|' ldlidar_driver/include/logger/log_module.h

# Build the C++ driver in its own layer so editing src/ does not recompile it from scratch
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install --base-paths ext

# Camera + AprilTag: UVC driver, rectification, detector, compressed image transport
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-v4l2-camera ros-humble-image-proc ros-humble-apriltag-ros \
      ros-humble-image-transport-plugins ros-humble-rclcpp-components \
    && rm -rf /var/lib/apt/lists/*

# MPC (solo_mpc_hardware): numerical stack from the hash-pinned Python 3.10 / ARM64 lock,
# kept in this layer so editing src/ does not reinstall it. pycddlib needs GMP, pydecomp needs
# Eigen and Boost.Geometry (headers only); both compile from source (several minutes on a
# Pi 4). The venv sees the system packages (rclpy); its numpy 1.26 stays ABI-compatible.
# mavros_msgs provides the message definitions only, MAVROS is not installed. The lock is
# copied here from the simulation repo by scripts/export_hardware.py.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config python3-dev python3-venv libgmp-dev libeigen3-dev libboost-dev \
      ros-humble-mavros-msgs ros-humble-visualization-msgs ros-humble-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*
COPY --from=uv /uv /usr/local/bin/uv
COPY docker/mpc-py310-aarch64.lock /opt/mpc/mpc.lock
RUN python3 -m venv --system-site-packages /opt/venvs/mpc \
 && uv pip install --python /opt/venvs/mpc/bin/python --require-hashes -r /opt/mpc/mpc.lock
ENV PYTHONPATH=/opt/venvs/mpc/lib/python3.10/site-packages \
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 \
    NUMBA_CACHE_DIR=/var/cache/numba
RUN mkdir -p /var/cache/numba \
 && python3 -c "import casadi, numba, cdd, _pydecomp, numpy; print('MPC numerical imports OK', numpy.__version__)"

COPY --from=rust-builder /build/rust/uav3d-mpc/target/release/libuav3d_mpc.so /opt/mpc/libuav3d_mpc.so
ENV SOLO_MPC_RS_LIB=/opt/mpc/libuav3d_mpc.so

COPY --from=router-builder /build/build/src/mavlink-routerd /usr/local/bin/mavlink-routerd
RUN uv pip install --python /opt/venvs/mpc/bin/python pymavlink==2.4.50 \
 && mavlink-routerd --help >/dev/null \
 && python3 -c "from pymavlink import mavutil"

COPY ros2_ws/src ./src
RUN . /opt/ros/humble/setup.sh && colcon build --symlink-install --base-paths src ext \
 && . /ros2_ws/install/setup.sh \
 && python3 -c "from solo_mpc_hardware.core.mpc_rust import load_library; load_library(); print('Rust native MPC solver OK')"

RUN echo 'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash' >> /root/.bashrc
COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/fastdds_profile.sh /usr/local/bin/fastdds_profile.sh
COPY docker/autostart.sh /autostart.sh
RUN chmod +x /entrypoint.sh /usr/local/bin/fastdds_profile.sh /autostart.sh
ENTRYPOINT ["/entrypoint.sh"]
# Idle by default: start each node yourself with `docker exec -it solo bash`
CMD ["sleep", "infinity"]
