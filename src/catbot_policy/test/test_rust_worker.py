"""Protocol parity between the Python and Rust policy workers.

Skipped unless the Rust worker binary exists (build it with
`cargo build --release` in ../rust_worker). The Rust worker also needs
an ONNX Runtime shared library at runtime: set CATBOT_ONNXRUNTIME_LIB
to its path, or have it on the loader path.

The parity contract: for any bundle the Python worker accepts, the
Rust worker must produce the same published flags and the same target
degrees for the same feedback/command/ack script — including the
startup-blend window — and for bundles outside the current contract
(the shape of the in-training h-concat policies) both must refuse.
"""

import json
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import pytest
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from catbot_policy.deployment import _export_onnx, export_checkpoint
from catbot_policy.files import sha256_file
from catbot_policy.protocol import VERSION
from catbot_policy.runtime import PolicyRuntime
from catbot_policy.worker_client import WorkerClient
from test_runtime import feedback_values, make_bundle

PACKAGE = Path(__file__).resolve().parents[1]
BINARY = Path(
    os.environ.get(
        "CATBOT_RUST_WORKER",
        PACKAGE / "rust_worker" / "target" / "release" / "catbot-policy-worker",
    )
)
pytestmark = pytest.mark.skipif(
    not BINARY.is_file(), reason="Rust policy worker not built"
)


class LinearActor(torch.nn.Module):
    """Input-dependent stand-in for a trained actor.

    test_runtime's ConstantActor cannot be used here: its output does not
    depend on the observation, so the ONNX exporter constant-folds the
    graph to a zero-input Constant node. A real policy's graph always
    keeps its observation input, and so does this one's.
    """

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return obs[:, :12] * 0.5 + 0.25


def onnx_bundle(root: Path, settings: dict | None = None) -> Path:
    root.mkdir(parents=True)
    bundle = make_bundle(root, settings)
    torch.jit.script(LinearActor()).save(str(bundle / "policy.pt"))
    _export_onnx(bundle / "policy.pt", bundle / "policy.onnx")
    metadata = json.loads((bundle / "policy.json").read_text())
    metadata["policy_sha256"] = sha256_file(bundle / "policy.pt")
    metadata["policy_onnx_sha256"] = sha256_file(bundle / "policy.onnx")
    (bundle / "policy.json").write_text(json.dumps(metadata))
    return bundle


def scripted_steps(count: int = 60):
    rng = random.Random(7)
    steps = []
    for index in range(count):
        feedback = feedback_values()
        feedback["joint_positions"] = [
            rng.uniform(-2.5, -0.2) if i % 3 == 2 else rng.uniform(-0.5, 0.5)
            for i in range(12)
        ]
        feedback["joint_velocities"] = [rng.uniform(-1, 1) for _ in range(12)]
        feedback["base_height_quaternion"] = [0.45, 1.0, 0.0, 0.0, 0.0]
        feedback["heading_linear_velocity"] = [rng.uniform(-0.5, 0.5) for _ in range(3)]
        feedback["base_angular_velocity"] = [rng.uniform(-0.5, 0.5) for _ in range(3)]
        feedback["normalized_air_time"] = [rng.random() for _ in range(4)]
        feedback["previous_contact"] = [bool(rng.getrandbits(1)) for _ in range(4)]
        feedback["has_stance"] = [True, True, True, True]
        feedback["motion_travel"] = [rng.uniform(0, 0.1) for _ in range(12)]
        feedback["motion_progress"] = rng.random()
        command = [[0, 0, 0], [0.5, 0, 0.8], [-0.3, 0.2, 0], [1.3, 0, 0]][index % 4]
        steps.append((feedback, command, index % 7 != 3))
    return steps


class Driver:
    """Minimal client for either worker's JSON-lines protocol."""

    def __init__(self, command, env=None):
        self.process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
            env=env,
        )
        self.ready = self.read()

    def read(self):
        line = self.process.stdout.readline()
        assert line, f"worker exited early (code {self.process.poll()})"
        value = json.loads(line)
        assert value["version"] == VERSION
        return value

    def send(self, **message):
        self.process.stdin.write(json.dumps({"version": VERSION, **message}) + "\n")
        self.process.stdin.flush()

    def step(self, identity, feedback, command, publish):
        self.send(
            type="step",
            id=identity,
            feedback_received=time.monotonic(),
            feedback=feedback,
            command=command,
        )
        message = self.read()
        if message["type"] == "done":
            return None, message
        assert message["type"] == "action" and message["id"] == identity
        self.send(type="ack", id=identity, published=publish)
        return message, self.read()

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=10)


def python_worker_command(bundle: Path):
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(PACKAGE)
    return (
        [
            sys.executable,
            "-m",
            "catbot_policy.worker",
            "--bundle",
            str(bundle),
            "--feedback-timeout",
            "5",
            "--ack-timeout",
            "5",
        ],
        environment,
    )


def rust_worker_command(bundle: Path):
    return (
        [
            str(BINARY),
            "--bundle",
            str(bundle),
            "--feedback-timeout",
            "5",
            "--ack-timeout",
            "5",
        ],
        dict(os.environ),
    )


def run_sequence(command, env, steps):
    driver = Driver(command, env)
    assert driver.ready["type"] == "ready"
    results = []
    for identity, (feedback, command_values, publish) in enumerate(steps):
        action, done = driver.step(identity, feedback, command_values, publish)
        results.append(
            (None if action is None else action["positions_degrees"], done["published"])
        )
    driver.close()
    return driver.ready, results


def assert_sequences_match(expected, actual, tolerance):
    assert len(expected) == len(actual)
    for (want_positions, want_published), (got_positions, got_published) in zip(
        expected, actual
    ):
        assert want_published == got_published
        if want_positions is None:
            assert got_positions is None
        else:
            assert got_positions is not None
            assert len(got_positions) == 12
            for want, got in zip(want_positions, got_positions):
                assert abs(want - got) <= tolerance, (want, got)


def test_rust_worker_matches_python_worker(tmp_path):
    bundle = onnx_bundle(tmp_path / "bundle")
    steps = scripted_steps()
    python_ready, python_results = run_sequence(*python_worker_command(bundle), steps)
    rust_ready, rust_results = run_sequence(*rust_worker_command(bundle), steps)
    assert rust_ready["bundle_id"] == python_ready["bundle_id"]
    assert rust_ready["dt"] == python_ready["dt"]
    assert rust_ready["metadata"] == python_ready["metadata"]
    assert rust_ready["mapping"] == python_ready["mapping"]
    assert_sequences_match(python_results, rust_results, tolerance=1e-4)


def test_rust_worker_startup_blend_matches_python_worker(tmp_path):
    bundle = onnx_bundle(tmp_path / "bundle", {"startup_blend_steps": 25})
    steps = scripted_steps(30)
    _, python_results = run_sequence(*python_worker_command(bundle), steps)
    _, rust_results = run_sequence(*rust_worker_command(bundle), steps)
    assert_sequences_match(python_results, rust_results, tolerance=1e-4)
    # The first published targets reproduce the held pose in both workers:
    # they are the mapping conversion of the first feedback's joints.
    runtime = PolicyRuntime(bundle)
    runtime.update_feedback(steps[0][0], time.monotonic())
    expected = runtime.mapping.convert(
        torch.tensor(steps[0][0]["joint_positions"], dtype=torch.float32)
    )
    assert rust_results[0][0] == pytest.approx(expected, abs=1e-4)


def test_rust_worker_rejects_the_next_contract(tmp_path):
    """An h-concat-shaped bundle (contract v5, wider observations) is
    refused by both workers: it needs the coordinated v5 runtime, and
    neither worker may silently run it."""
    bundle = onnx_bundle(tmp_path / "bundle")
    metadata = json.loads((bundle / "policy.json").read_text())
    metadata["policy_contract"]["version"] = 5
    metadata["policy_contract"]["observations"].append({"name": "hardware", "size": 12})
    metadata["policy_contract"]["observation_dimension"] = 102
    (bundle / "policy.json").write_text(json.dumps(metadata))
    with pytest.raises(ValueError):
        PolicyRuntime(bundle)
    result = subprocess.run(
        [str(BINARY), "--bundle", str(bundle)],
        capture_output=True,
        check=False,
        text=True,
        timeout=30,
        env=dict(os.environ),
    )
    assert result.returncode != 0
    assert '"ready"' not in result.stdout


def test_rust_worker_requires_an_onnx_bundle(tmp_path):
    (tmp_path / "bundle").mkdir()
    bundle = make_bundle(tmp_path / "bundle")
    PolicyRuntime(bundle)  # The Python runtime loads legacy bundles fine.
    result = subprocess.run(
        [str(BINARY), "--bundle", str(bundle)],
        capture_output=True,
        check=False,
        text=True,
        timeout=30,
        env=dict(os.environ),
    )
    assert result.returncode != 0
    assert "ONNX" in result.stderr
    with pytest.raises(ValueError, match="policy.onnx"):
        WorkerClient(
            "unused",
            "",
            "unused",
            str(bundle),
            "",
            0.25,
            1,
            0.3,
            backend="rust",
            rust_binary=str(BINARY),
        )


def test_worker_client_rust_round_trip(tmp_path):
    bundle = onnx_bundle(tmp_path / "bundle")
    client = WorkerClient(
        "unused",
        "",
        "unused",
        str(bundle),
        "",
        5.0,
        5.0,
        30.0,
        backend="rust",
        rust_binary=str(BINARY),
    )
    try:
        assert client.ready["type"] == "ready"
        assert client.ready["worker_version"].startswith("rust")
        feedback, command, _ = scripted_steps(1)[0]
        client.send(
            {
                "type": "step",
                "id": 0,
                "feedback_received": time.monotonic(),
                "feedback": feedback,
                "command": command,
            }
        )
        action = client.events.get(timeout=10)
        assert action["type"] == "action"
        client.send({"type": "ack", "id": 0, "published": True})
        done = client.events.get(timeout=10)
        assert done["type"] == "done" and done["published"] is True
    finally:
        client.close()


REAL_RUN = os.environ.get("CATBOT_REAL_RUN_DIR")


@pytest.mark.skipif(not REAL_RUN, reason="CATBOT_REAL_RUN_DIR not set")
def test_real_policy_parity(tmp_path):
    """The currently deployed policy, exported through deployment.py:
    the Rust worker must track the Python worker on the real actor."""
    run = Path(REAL_RUN)
    checkpoint = max(run.glob("model_*.pt"))
    bundle = export_checkpoint(checkpoint, tmp_path / "bundle")
    steps = scripted_steps()
    _, python_results = run_sequence(*python_worker_command(bundle), steps)
    _, rust_results = run_sequence(*rust_worker_command(bundle), steps)
    assert_sequences_match(python_results, rust_results, tolerance=2e-3)
