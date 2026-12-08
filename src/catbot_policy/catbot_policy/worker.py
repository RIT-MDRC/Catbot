"""ROS-free policy runtime; one inference and acknowledgement at a time."""

import argparse
import contextlib
import json
import math
import os
import resource
import select
import sys
import time
from pathlib import Path

from catbot_policy.protocol import MAX_LINE_BYTES, VERSION, validate_feedback


class Discarded(Exception):
    """The host did not publish this result; leave action history unchanged."""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path)
    parser.add_argument("--preflight", action="store_true")
    parser.add_argument("--mapping", type=Path)
    parser.add_argument("--mapping-json", default="")
    parser.add_argument("--device", default="cpu")
    parser.add_argument(
        "--torch-compatibility", choices=["auto", "exact", "load"], default="auto"
    )
    parser.add_argument("--feedback-timeout", type=float, default=0.25)
    parser.add_argument("--ack-timeout", type=float, default=2.0)
    args = parser.parse_args()
    if args.mapping and args.mapping_json:
        parser.error("Use --mapping or --mapping-json, not both")
    if not math.isfinite(args.ack_timeout) or args.ack_timeout <= 0:
        parser.error("--ack-timeout must be finite and positive")
    output = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    def send(message):
        line = json.dumps({"version": VERSION, **message}, allow_nan=False) + "\n"
        if len(line.encode()) > MAX_LINE_BYTES:
            raise ValueError("Policy response exceeds protocol limit")
        output.write(line)
        output.flush()

    def read():
        line = sys.stdin.buffer.readline(MAX_LINE_BYTES + 1)
        if not line:
            raise EOFError("ROS host disconnected")
        if len(line) > MAX_LINE_BYTES or not line.endswith(b"\n"):
            raise ValueError("Invalid or oversized policy request")
        value = json.loads(line)
        if not isinstance(value, dict) or value.get("version") != VERSION:
            raise ValueError("Unsupported policy protocol")
        return value

    with contextlib.redirect_stdout(sys.stderr):
        # Import PyTorch only after diagnostics are isolated from protocol stdout.
        from catbot_policy.runtime import PolicyRuntime

        if args.preflight:
            import torch

            device = torch.device(args.device)
            if device.type not in ("cpu", "cuda"):
                raise ValueError("policy_device must be cpu or cuda[:index]")
            tensor = torch.zeros(1, device=device)
            if not torch.isfinite(tensor).all().item():
                raise ValueError("compute allocation was non-finite")
            send({"type": "preflight", "available": True, "device": args.device})
            return
        if args.bundle is None:
            parser.error("--bundle is required unless --preflight is selected")
        runtime = PolicyRuntime(
            args.bundle.expanduser(),
            json.loads(args.mapping_json)
            if args.mapping_json
            else (args.mapping.expanduser() if args.mapping else None),
            args.feedback_timeout,
            device=args.device,
            torch_compatibility=("load" if args.device.startswith("cuda") else "exact")
            if args.torch_compatibility == "auto"
            else args.torch_compatibility,
        )
        send(
            {
                "type": "ready",
                "hardware_startup_version": 2,
                "verified": True,
                "bundle_id": runtime.metadata["policy_sha256"],
                "dt": runtime.dt,
                "device": str(runtime.device),
                "metadata": runtime.metadata,
                "mapping": runtime.mapping.metadata,
                "python_version": sys.version.split()[0],
            }
        )
        while True:
            try:
                request = read()
            except EOFError:
                return
            if request.get("type") != "step":
                raise ValueError("Expected a step request")
            identity = request["id"]
            received = float(request["feedback_received"])
            now = time.monotonic()
            if (
                not math.isfinite(received)
                or not 0 <= now - received <= runtime.feedback_timeout
            ):
                send({"type": "done", "id": identity, "published": False})
                continue
            runtime.update_feedback(validate_feedback(request["feedback"]), received)
            if runtime.startup_limiter is None and request.get("startup_hold"):
                try:
                    runtime.prepare_activation(request.get("startup_activation_rate"))
                except (ValueError, RuntimeError) as error:
                    send({"type": "error", "error": str(error)})
                    return
            runtime.startup_hold = request.get("startup_hold", False)
            runtime.set_command(request["command"])
            started = time.monotonic()

            def propose(names, targets, identity=identity):
                send(
                    {
                        "type": "action",
                        "id": identity,
                        "actuator_names": names,
                        "positions_degrees": targets,
                        "inference_seconds": runtime.last_inference_seconds,
                    }
                )
                readable, _, _ = select.select(
                    [sys.stdin.buffer], [], [], args.ack_timeout
                )
                if not readable:
                    raise TimeoutError("ROS publication acknowledgement timed out")
                acknowledgement = read()
                if (
                    acknowledgement.get("type") != "ack"
                    or acknowledgement.get("id") != identity
                ):
                    raise ValueError("Invalid publication acknowledgement")
                if acknowledgement.get("published") is not True:
                    raise Discarded()

            try:
                published = runtime.step(time.monotonic(), propose)
            except Discarded:
                published = False
            except (ValueError, RuntimeError) as error:
                send({"type": "error", "error": str(error)})
                return
            send(
                {
                    "type": "done",
                    "id": identity,
                    "published": published,
                    "worker_seconds": time.monotonic() - started,
                    "cpu_seconds": time.process_time(),
                    "peak_rss_kib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                }
            )


if __name__ == "__main__":
    main()
