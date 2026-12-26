FROM catbot-supervisor-shadow:local
SHELL ["/bin/bash","-eo","pipefail","-c"]
COPY rust/Cargo.toml /work/rust/Cargo.toml
COPY rust/supervisor /work/rust/supervisor
COPY rust/ros /work/rust/ros
RUN --mount=type=cache,target=/root/.cargo/registry \
    --mount=type=cache,target=/work/benchmarks/ros/build/catbot_supervisor_rs \
    source install/setup.bash && colcon build --base-paths /work/rust/ros --cargo-args " --release" " --locked"
