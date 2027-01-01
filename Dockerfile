FROM python:3.11-slim

# 允许从带有非 root 默认用户的本地缓存基础镜像复用构建层；正式镜像最后
# 仍通过 USER admin 运行开发容器。
USER root

ARG INSTALL_CUDA_JAX=false
ARG ESP_IDF_VERSION=v5.5.4
ARG ESP_IDF_TARGETS=esp32,esp32c3

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    INSTALL_CUDA_JAX=${INSTALL_CUDA_JAX} \
    JAX_PLATFORM_NAME=cuda \
    JAX_PLATFORMS=cuda,cpu \
    XLA_PYTHON_CLIENT_PREALLOCATE=false \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility \
    CARGO_HOME=/usr/local/cargo \
    RUSTUP_HOME=/usr/local/rustup \
    VIRTUAL_ENV=/opt/venv \
    IDF_PATH=/opt/esp-idf \
    IDF_TOOLS_PATH=/opt/esp \
    PATH=/opt/venv/bin:/usr/local/cargo/bin:${PATH}

WORKDIR /app

# 仅复制依赖声明文件用于安装；源码、configs、tests 通过 bind mount 在运行期挂入
COPY src/fan_robot_rl/pyproject.toml ./src/fan_robot_rl/pyproject.toml
COPY src/fan_robot_rl/LICENSE ./src/fan_robot_rl/LICENSE
COPY README.md ./

# 创建包占位目录，让 `pip install -e` 能解析包路径；运行期会被宿主目录覆盖
RUN mkdir -p src/fan_robot_rl/fan_robot_rl_train src/fan_robot_rl/fan_robot_rl_eval \
    && touch src/fan_robot_rl/fan_robot_rl_train/__init__.py \
        src/fan_robot_rl/fan_robot_rl_eval/__init__.py

RUN python -m venv "${VIRTUAL_ENV}" \
    && "${VIRTUAL_ENV}/bin/python" -m pip install --upgrade pip \
    && if [ "${INSTALL_CUDA_JAX}" = "true" ]; then \
        "${VIRTUAL_ENV}/bin/python" -m pip install -e "./src/fan_robot_rl[dev,cuda12]"; \
    else \
        "${VIRTUAL_ENV}/bin/python" -m pip install -e "./src/fan_robot_rl[dev]"; \
    fi

# 安装 ament/colcon、IDL Rust 工具链及 perception 编译依赖，不安装完整 ROS 2。
# 使用清华 HTTPS 镜像，避免默认 deb.debian.org HTTP 链路下载缓慢。
# libcpp-httplib-dev 和 pkgconf 将 cpp-httplib 安装到系统目录并提供 CMake/pkg-config
# 元数据，工作区构建时优先复用该系统依赖，不重复通过 FetchContent 下载。
RUN sed -i \
        -e 's|https\?://deb.debian.org/debian-security|https://mirrors.tuna.tsinghua.edu.cn/debian-security|g' \
        -e 's|https\?://deb.debian.org/debian|https://mirrors.tuna.tsinghua.edu.cn/debian|g' \
        /etc/apt/sources.list.d/debian.sources \
    && apt-get update && apt-get install -y --no-install-recommends \
    ament-cmake \
    build-essential \
    ca-certificates \
    ccache \
    cmake \
    curl \
    dfu-util \
    flex \
    gperf \
    git \
    libament-index-cpp-dev \
    libcpp-httplib-dev \
    libffi-dev \
    libopencv-dev \
    libssl-dev \
    libusb-1.0-0 \
    libtomlplusplus-dev \
    nlohmann-json3-dev \
    ninja-build \
    pkgconf \
    python3-colcon-cmake \
    python3-colcon-core \
    python3-colcon-output \
    python3-colcon-package-selection \
    python3-colcon-ros \
    python3-colcon-test-result \
    unzip \
    wget \
    xz-utils \
    && pkg-config --print-errors --exists cpp-httplib \
    && rm -rf /var/lib/apt/lists/*

# ESP-IDF 固件构建工具链。固定 5.5 的最新补丁版本，并安装 ESP32
# (Xtensa) 与 ESP32-C3 (RISC-V) 两个目标；运行期通过 idf.py 包装入口
# 自动加载 export.sh，不依赖宿主机的 IDF_PATH 或编译器。
RUN git clone --depth 1 --branch "${ESP_IDF_VERSION}" \
        --recurse-submodules \
        https://github.com/espressif/esp-idf.git "${IDF_PATH}" \
    && git -C "${IDF_PATH}" config --system --add safe.directory "${IDF_PATH}" \
    && env -u VIRTUAL_ENV \
        PATH=/usr/local/bin:/usr/local/sbin:/usr/sbin:/usr/bin:/sbin:/bin \
        "${IDF_PATH}/install.sh" "${ESP_IDF_TARGETS}" \
    && printf '%s\n' \
        '#!/usr/bin/env bash' \
        'set -e' \
        '' \
        'source "${IDF_PATH}/export.sh" >/dev/null' \
        'exec python "${IDF_PATH}/tools/idf.py" "$@"' \
        > /usr/local/bin/idf.py \
    && chmod 0755 /usr/local/bin/idf.py \
    && chmod -R a+rX "${IDF_PATH}" "${IDF_TOOLS_PATH}"

# 确保旧缓存层或浅克隆场景下，ESP-IDF 的必需子模块（包括 esp-mqtt）已就位。
RUN git config --global --add safe.directory "${IDF_PATH}" \
    && git -C "${IDF_PATH}" submodule update --init --recursive

ARG RUST_VERSION=1.93.0
RUN curl --proto '=https' --tlsv1.2 -fsSL https://sh.rustup.rs \
        -o /tmp/rustup-init.sh \
    && sh /tmp/rustup-init.sh -y --profile minimal --default-toolchain none \
    && rm /tmp/rustup-init.sh \
    && attempts=0 \
    && until rustup toolchain install "${RUST_VERSION}" --profile minimal; do \
        attempts=$((attempts + 1)); \
        if [ "${attempts}" -ge 5 ]; then exit 1; fi; \
        sleep 5; \
    done \
    && rustup default "${RUST_VERSION}" \
    && rustc --version \
    && cargo --version

# 直接安装 Zenoh 官方 Debian 预编译包，供工作区内的 CMake find_package 使用。
# 不在镜像构建期从 zenoh-c/zenoh-cpp 源码编译，缩短构建时间并固定包版本。
ARG ZENOH_VERSION=1.8.0
ARG ZENOH_ARCH=x86_64-unknown-linux-gnu
RUN mkdir -p /tmp/zenoh-debs \
    && curl --proto '=https' --tlsv1.2 -fsSL --retry 3 \
        "https://github.com/eclipse-zenoh/zenoh-c/releases/download/${ZENOH_VERSION}/libzenohc-${ZENOH_VERSION}-${ZENOH_ARCH}-debian.zip" \
        -o /tmp/libzenohc.zip \
    && curl --proto '=https' --tlsv1.2 -fsSL --retry 3 \
        "https://github.com/eclipse-zenoh/zenoh-cpp/releases/download/${ZENOH_VERSION}/zenohcpp-${ZENOH_VERSION}-debian.zip" \
        -o /tmp/zenohcpp.zip \
    && unzip -q /tmp/libzenohc.zip -d /tmp/zenoh-debs \
    && unzip -q /tmp/zenohcpp.zip -d /tmp/zenoh-debs \
    && dpkg -i /tmp/zenoh-debs/libzenohc_*.deb \
        /tmp/zenoh-debs/libzenohc-dev_*.deb \
        /tmp/zenoh-debs/libzenohcpp-dev_*.deb \
    && ldconfig \
    && rm -rf /tmp/libzenohc.zip /tmp/zenohcpp.zip /tmp/zenoh-debs

# Compose 会覆盖 PATH；保留标准路径入口，确保 IDL 构建仍能找到 Rust 工具链。
RUN ln -sf /usr/local/cargo/bin/cargo /usr/local/bin/cargo \
    && ln -sf /usr/local/cargo/bin/rustc /usr/local/bin/rustc \
    && ln -sf /usr/local/cargo/bin/rustup /usr/local/bin/rustup

COPY docker/colcon /usr/local/bin/colcon
RUN chmod 0755 /usr/local/bin/colcon

# 创建非 root 用户 admin，UID/GID 与宿主 pan 用户一致（默认 1000），
# 避免 bind mount 写入产物的属主回到宿主时变成 root
ARG UID=1000
ARG GID=1000
RUN getent group admin >/dev/null || groupadd --gid "${GID}" admin \
    && id -u admin >/dev/null 2>&1 || useradd --uid "${UID}" --gid admin --create-home --shell /bin/bash admin \
    && chown -R admin:admin /app

USER admin

ENV CARGO_HOME=/home/admin/.cargo

CMD ["/bin/bash"]
