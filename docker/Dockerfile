# ============================================================
#  Feikong Drone Simulation — Multi-stage Dockerfile
#
#  两种构建目标:
#    headless (默认)  — SITL + ROS2, macOS/Linux 通用
#    gazebo           — SITL + ROS2 + Gazebo, 需要 Linux + NVIDIA GPU
#
#  用法:
#    docker-compose build                    # headless (默认)
#    docker-compose --profile gpu build      # Gazebo + GPU
# ============================================================

# ── Stage 1: base (共享基础层) ─────────────────────────────
FROM ubuntu:22.04 AS base

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Asia/Shanghai
ENV ROS_DISTRO=humble

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    curl wget git sudo lsb-release gnupg2 software-properties-common \
    build-essential cmake pkg-config python3 python3-pip python3-venv \
    locales tzdata ca-certificates \
    && locale-gen en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

ENV LANG=en_US.UTF-8

# ROS 2 Humble 仓库
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
    http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
    > /etc/apt/sources.list.d/ros2.list

# ArduPilot SITL 依赖
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-dev python3-opencv \
    python3-matplotlib python3-lxml python3-yaml \
    libxml2-dev libxslt1-dev \
    && rm -rf /var/lib/apt/lists/*

# ArduPilot 源码 (非 root 用户, install-prereqs 要求)
RUN useradd -m -s /bin/bash ardupilot \
    && echo "ardupilot ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

RUN git clone --recurse-submodules --depth 1 \
    https://github.com/ArduPilot/ardupilot.git /opt/ardupilot \
    && chown -R ardupilot:ardupilot /opt/ardupilot

USER ardupilot
ENV USER=ardupilot
RUN cd /opt/ardupilot \
    && Tools/environment_install/install-prereqs-ubuntu.sh -y

USER root
RUN git config --global --add safe.directory /opt/ardupilot
RUN pip3 install --no-cache-dir MAVProxy pymavlink

ENV PATH="/opt/ardupilot/Tools/autotest:${PATH}"

# 预编译 SITL 二进制 (不 wipe EEPROM)
RUN cd /opt/ardupilot \
    && python3 Tools/autotest/sim_vehicle.py -v ArduCopter -f quad \
       --no-mavproxy --speedup 1 \
       2>&1 | head -200; \
    pkill -f arducopter || true; \
    pkill -f sim_vehicle || true; \
    sleep 2; true


# ── Stage 2a: headless (默认, 无 Gazebo) ──────────────────
FROM base AS headless

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-base \
    ros-humble-mavros ros-humble-mavros-extras \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /feikong
COPY . /feikong

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

CMD ["/bin/bash"]


# ── Stage 2b: gazebo (Linux + NVIDIA GPU) ─────────────────
FROM base AS gazebo

# Gazebo Classic 11 + ROS 桥接 (仅 amd64 有预编译包)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-base \
    ros-humble-mavros ros-humble-mavros-extras \
    python3-colcon-common-extensions \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    gazebo \
    libgazebo-dev \
    && rm -rf /var/lib/apt/lists/*

# ardupilot_gazebo 插件 (Gazebo Classic 11 版)
RUN git clone --depth 1 -b main \
    https://github.com/ArduPilot/ardupilot_gazebo.git /opt/ardupilot_gazebo \
    && cd /opt/ardupilot_gazebo \
    && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release \
    && make -j$(nproc) \
    && make install \
    || echo "WARN: ardupilot_gazebo build skipped (check Gazebo version compatibility)"

ENV GAZEBO_MODEL_PATH=/feikong/simulation/models:/opt/ardupilot_gazebo/models
ENV GAZEBO_PLUGIN_PATH=/opt/ardupilot_gazebo/build:/feikong/simulation/plugins

# GPU 渲染所需的 Mesa/Vulkan 库
RUN apt-get update && apt-get install -y --no-install-recommends \
    libgl1-mesa-dri libgl1-mesa-glx libvulkan1 mesa-vulkan-drivers \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /feikong
COPY . /feikong

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

CMD ["/bin/bash"]
