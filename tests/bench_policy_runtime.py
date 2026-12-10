"""PolicyRuntime CPU inference benchmarks.

Builds policy bundles with scripted actors exactly the way the
repo's own runtime tests do (src/catbot_policy/test/test_runtime.py):
a trivial constant actor (the runtime overhead floor) and an MLP
with the production actor shape [256, 128, 64] ELU, under both the
90-dim v3 contract and the 124-dim v6 hardware-conditioned contract.
No trained checkpoint ships in this repository, so these numbers
measure the runtime path and a production-shaped network, not a
specific trained policy.

Run with the tests project interpreter (torch lives there):
    tests/.venv/bin/python tests/bench_policy_runtime.py [source-root]

Reports per-step latency distributions in milliseconds for the raw
actor forward, PolicyRuntime.step, and the worker's full per-step
composition (update_feedback + step).
"""

import hashlib
import json
import math
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / "src" / "catbot_policy"))
sys.path.insert(0, str(ROOT / "src" / "catbot_policy" / "test"))
sys.path.insert(0, str(ROOT / "src" / "catbot_description"))

import torch
from mapping_fixture import write_mapping

from catbot_policy.protocol import validate_feedback
from catbot_policy.runtime import (
    ACTION_NAMES,
    FEEDBACK_FIELDS,
    OBSERVATION_FIELDS,
    PolicyRuntime,
)

SAMPLES = 2000
WARMUP = 200


class ConstantActor(torch.nn.Module):
    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return torch.ones_like(obs[:, :12]) * 2


class MlpActor(torch.nn.Module):
    """Production actor shape: obs -> 256 -> 128 -> 64 -> 12, ELU."""

    def __init__(self, observation_dimension: int):
        super().__init__()
        self.net = torch.nn.Sequential(
            torch.nn.Linear(observation_dimension, 256),
            torch.nn.ELU(),
            torch.nn.Linear(256, 128),
            torch.nn.ELU(),
            torch.nn.Linear(128, 64),
            torch.nn.ELU(),
            torch.nn.Linear(64, 12),
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.net(obs)


def make_bundle(root: Path, actor: torch.nn.Module, version: int) -> Path:
    torch.jit.script(actor).save(str(root / "policy.pt"))
    observations = [{"name": n, "size": s} for n, s in OBSERVATION_FIELDS]
    dimension = 90
    if version == 6:
        observations.append({"name": "hardware", "size": 34})
        dimension = 124
    metadata = {
        "schema_version": 1,
        "torch_version": torch.__version__.split("+")[0],
        "policy_sha256": hashlib.sha256((root / "policy.pt").read_bytes()).hexdigest(),
        "model_sha256": "0" * 64,
        "policy_contract": {
            "version": version,
            "observations": observations,
            "observation_dimension": dimension,
            "actions": ACTION_NAMES,
            "joint_order": ["base_free", *ACTION_NAMES],
            "nq": 19,
            "nv": 18,
            "commands": ["forward_mps", "left_mps", "yaw_radps"],
            "control_ranges": [[-0.7, 0.7], [-0.7, 0.7], [-math.pi, 0]] * 4,
            "locked_channels": [],
            "control_timestep": 0.02,
        },
        "settings": {
            "action_smoothing": 0.8,
            "trot_speed": 0.35,
            "bound_speed": 0.6,
            "gait_transition_seconds": 0.5,
            "air_time_limit": 0.5,
        },
    }
    (root / "policy.json").write_text(json.dumps(metadata))
    return root


def feedback_values(version: int) -> dict:
    values: dict = {name: [0.0] * size for name, size in FEEDBACK_FIELDS}
    values["base_height_quaternion"] = [0.4, 1.0, 0.0, 0.0, 0.0]
    values["motion_progress"] = 0.0
    if version == 6:
        values["hardware"] = [i / 33 for i in range(34)]
        return validate_feedback(values)
    return values


def percentile(sorted_values, q):
    index = min(len(sorted_values) - 1, max(0, math.ceil(q / 100 * len(sorted_values)) - 1))
    return sorted_values[index]


def describe(name, values_ms):
    values = sorted(values_ms)
    mean = sum(values) / len(values)
    print(
        f"{name:44s} n={len(values):6d} mean={mean:8.3f} "
        f"p50={percentile(values, 50):8.3f} p95={percentile(values, 95):8.3f} "
        f"p99={percentile(values, 99):8.3f} max={values[-1]:8.3f} ms"
    )


def bench_runtime(label: str, actor: torch.nn.Module, version: int):
    with tempfile.TemporaryDirectory() as temporary:
        root = make_bundle(Path(temporary), actor, version)
        runtime = PolicyRuntime(root, mapping=write_mapping(Path(temporary)))
        feedback = feedback_values(version)
        runtime.set_command([0.1, 0.0, 0.0])
        published = []
        now = {"t": 0.0}

        def publish(names, targets):
            published.append(targets)

        def refresh():
            now["t"] += 0.02
            runtime.update_feedback(feedback, now["t"])

        def full_step_once():
            refresh()
            runtime.step(now["t"], publish)

        for _ in range(WARMUP):
            full_step_once()
        if not published:
            raise RuntimeError(f"{label}: runtime.step never published during warmup")
        observation = runtime.observation()

        samples = []
        for _ in range(SAMPLES):
            start = time.perf_counter_ns()
            runtime.actor(observation)
            samples.append((time.perf_counter_ns() - start) / 1e6)
        describe(f"{label} actor forward", samples)

        # Feedback is refreshed outside the timed region: step()
        # refuses stale feedback, so timing it without the refresh
        # would measure the refusal, not the step.
        samples = []
        for _ in range(SAMPLES):
            refresh()
            start = time.perf_counter_ns()
            runtime.step(now["t"], publish)
            samples.append((time.perf_counter_ns() - start) / 1e6)
        describe(f"{label} runtime.step (fresh feedback)", samples)

        samples = []
        for _ in range(SAMPLES):
            start = time.perf_counter_ns()
            full_step_once()
            samples.append((time.perf_counter_ns() - start) / 1e6)
        describe(f"{label} update_feedback+step", samples)


def main():
    print(f"source root: {ROOT}")
    print(
        f"torch {torch.__version__}, threads={torch.get_num_threads()}, "
        f"device=cpu"
    )
    bench_runtime("v3 90-dim constant actor", ConstantActor(), 3)
    bench_runtime("v3 90-dim MLP [256,128,64]", MlpActor(90), 3)
    bench_runtime("v6 124-dim MLP [256,128,64]", MlpActor(124), 6)


if __name__ == "__main__":
    main()
