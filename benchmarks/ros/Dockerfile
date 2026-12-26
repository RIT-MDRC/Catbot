FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential curl git libclang-dev python3-pip python3-colcon-common-extensions \
    ros-humble-rosidl-runtime-py && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir colcon-cargo colcon-ros-cargo
ENV PATH="/root/.cargo/bin:${PATH}"
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal \
    && cargo install cargo-ament-build --locked
WORKDIR /work/benchmarks/ros
COPY external/catbot-common/src/catbot_interfaces /work/src/catbot_interfaces
COPY rust/Cargo.toml /work/rust/Cargo.toml
COPY rust/supervisor /work/rust/supervisor
COPY benchmarks/ros/ .
ARG COMMON_REV
RUN --mount=type=cache,target=/root/.cargo/registry \
    test "$(uname -m)" = aarch64 && bash run.sh --build-only && cp results/environment.txt .
ENTRYPOINT ["bash", "-ec", "source install/setup.bash; cp environment.txt results/; exec python3 run.py \"$@\"", "probe"]
