# =============================================================================
#  PolarBear Sentry RMCS — NUC 侧运行环境
#
#  设计目标：
#    1. 自包含：NUC 上只需要有 Docker，不需要装 ROS2 / 编译工具链
#    2. 不干扰原环境：独立镜像名、独立 compose project、不写 host 配置
#    3. 可离线搬运：docker save 成 tar.gz，拷贝到 NUC 后 load 即可
#
#  构建（开发机）：
#    docker build --build-arg ROS_DISTRO=jazzy -t polarbear/sentry-rmcs:dev .
#
#  交叉构建 arm64（若 NUC 是 ARM）：
#    docker buildx build --platform linux/arm64 \
#        --build-arg ROS_DISTRO=jazzy -t polarbear/sentry-rmcs:dev-arm64 --load .
# =============================================================================

ARG ROS_DISTRO=jazzy

# -----------------------------------------------------------------------------
# Stage 1: 构建 librmcs SDK（上位机与 C 板通信的核心库）
# -----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO} AS librmcs-builder

ARG LIBRMCS_TAG=v3.3.0b1
ARG LIBRMCS_VERSION=3.3.0-beta.1
SHELL ["/bin/bash", "-c"]

# librmcs 用了 C++23 的 <print>，需要 GCC 14+（Ubuntu 24.04 默认是 GCC 13）
RUN apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential pkg-config libusb-1.0-0-dev \
        gcc-14 g++-14 \
    && rm -rf /var/lib/apt/lists/*

ENV CC=gcc-14 \
    CXX=g++-14

WORKDIR /src

# librmcs 的 CMakeLists.txt 位于 host/ 子目录，需要一个父级工程把它 add_subdirectory 进来。
# 同时显式给出 LIBRMCS_PROJECT_VERSION / LIBRMCS_DEBIAN_VERSION，
# 避免调用 .scripts/generate_version（浅克隆没有完整 git 历史）。
RUN git clone --depth 1 --branch "${LIBRMCS_TAG}" \
        https://github.com/Alliance-Algorithm/librmcs.git librmcs \
    && printf '%s\n' \
        'cmake_minimum_required(VERSION 3.28)' \
        'project(librmcs_wrapper VERSION 3 LANGUAGES C CXX)' \
        "set(LIBRMCS_PROJECT_VERSION \"${LIBRMCS_VERSION}\")" \
        "set(LIBRMCS_DEBIAN_VERSION \"${LIBRMCS_VERSION}\")" \
        'set(LIBRMCS_DEBUG_ASSERTS 0)' \
        'add_subdirectory(host)' \
        > /src/librmcs/CMakeLists.txt

RUN cmake -S /src/librmcs -B /src/librmcs/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/librmcs \
        -DBUILD_STATIC_LIBRMCS=OFF \
    && cmake --build /src/librmcs/build -j"$(nproc)" \
    && cmake --install /src/librmcs/build \
    && find /opt/librmcs -type f | sort

# -----------------------------------------------------------------------------
# Stage 2: 编译 ROS2 工作区
# -----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO} AS ws-builder

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git pkg-config \
        gcc-14 g++-14 \
        libusb-1.0-0-dev \
        libeigen3-dev \
        python3-colcon-common-extensions \
        python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# 我们的节点会 include librmcs 头文件，所以同样要 GCC 14
ENV CC=gcc-14 \
    CXX=g++-14

# 让 ROS2 包能找到 librmcs
COPY --from=librmcs-builder /opt/librmcs /opt/librmcs
ENV CMAKE_PREFIX_PATH=/opt/librmcs:${CMAKE_PREFIX_PATH}

COPY ros2_ws /ws

WORKDIR /ws
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && colcon build \
         --merge-install \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
    && echo "--- build result ---" \
    && ls -la /ws/install

# -----------------------------------------------------------------------------
# Stage 3: 运行时镜像
# -----------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}

ARG ROS_DISTRO=jazzy
ARG LIBRMCS_TAG=v3.3.0b1
ARG LIBRMCS_VERSION=3.3.0-beta.1
SHELL ["/bin/bash", "-c"]

LABEL org.opencontainers.image.title="polarbear-sentry-rmcs" \
      org.opencontainers.image.description="PolarBear RoboMaster sentry upper-computer runtime (RMCS-style)" \
      org.opencontainers.image.licenses="GPL-3.0" \
      org.opencontainers.image.version="${LIBRMCS_VERSION}"

ENV TZ=Asia/Shanghai \
    DEBIAN_FRONTEND=noninteractive \
    ROS_DOMAIN_ID=42 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    RCUTILS_COLORIZED_OUTPUT=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        libusb-1.0-0 \
        libeigen3-dev \
        usbutils \
        dfu-util \
        openssh-client \
        screen tmux vim less \
        iputils-ping net-tools \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# librmcs 运行库 + 头文件（头文件留着头文件方便在容器里写/调代码）
COPY --from=librmcs-builder /opt/librmcs /opt/librmcs
RUN echo /opt/librmcs/lib > /etc/ld.so.conf.d/librmcs.conf && ldconfig

# 已编译好的 ROS2 工作区
COPY --from=ws-builder /ws/install /opt/sentry_ws/install

# C 板固件（打包进镜像，这样 sentry-flash 开箱可用，不用额外拷文件）
COPY firmware/c_board /opt/sentry/firmware

# 脚本
COPY docker/entrypoint.sh /opt/sentry/entrypoint.sh
COPY firmware/tools/flash-dfu.sh /opt/sentry/flash-dfu.sh
COPY firmware/tools/sentry-flash.sh /opt/sentry/sentry-flash.sh
RUN chmod +x /opt/sentry/entrypoint.sh /opt/sentry/flash-dfu.sh /opt/sentry/sentry-flash.sh \
    && ln -sf /opt/sentry/sentry-flash.sh /usr/local/bin/sentry-flash \
    && ln -sf /opt/sentry/flash-dfu.sh    /usr/local/bin/sentry-flash-raw

WORKDIR /root
ENTRYPOINT ["/opt/sentry/entrypoint.sh"]
CMD ["ros2", "launch", "sentry_bringup", "sentry.launch.py"]