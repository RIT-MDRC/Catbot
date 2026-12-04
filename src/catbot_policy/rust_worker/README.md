# Rust policy worker

A native drop-in replacement for the Python inference worker
(`catbot_policy.worker`). It speaks the same JSON-lines protocol
(version 1), loads the same policy bundles, and mirrors
`PolicyRuntime`'s step semantics exactly — observation assembly, action
smoothing, startup blend, gait state, and acknowledgement-gated
history commit — but runs the actor through ONNX Runtime from the
bundle's `policy.onnx` instead of TorchScript, with no Python
interpreter or PyTorch in the inference path.

Measured on a desktop CPU against the Python worker (same bundle, same
protocol round trip): ~0.13 ms mean / 0.15 ms p95 per step, versus
~0.69 ms / 0.99 ms — the gain is mostly tail latency.

## Bundles

The bundle must be exported by the current `deployment.py`, which
writes `policy.onnx` next to `policy.pt` and records
`policy_onnx_sha256` in `policy.json`. The worker verifies both policy
hashes at startup. Older bundles without an ONNX policy are refused;
re-export them or keep using the Python worker.

Bundles outside the current contract (version 3, 90 observations) —
including h-concat bundles — are rejected, exactly as the Python
runtime rejects them.

## Build

```sh
cargo build --release
# binary: target/release/catbot-policy-worker
```

ONNX Runtime is linked dynamically (`ort` load-dynamic), so the build
needs no downloaded binaries. At runtime the worker loads
`libonnxruntime` from `CATBOT_ONNXRUNTIME_LIB` when that environment
variable names a library file, and otherwise from the loader's usual
search path (a system install, or `LD_LIBRARY_PATH`). In development,
the `onnxruntime` pip wheel's `capi/libonnxruntime.so.<version>` works.

## Use

The worker is opt-in; the Python worker stays the default. Launch the
policy node with:

```
policy_worker_backend:=rust
policy_worker_rust_binary:=/path/to/catbot-policy-worker
```

`WorkerClient` checks the binary exists and the bundle carries an ONNX
policy before spawning anything, so a misconfiguration fails at node
startup with the reason, not mid-run.

## Limitations

- CPU only. A CUDA device request fails at startup with an explicit
  message; CUDA bundles keep using the Python worker for now.
- `--preflight` is accepted for CLI parity, but the supervisor's
  compute probe stays on the Python path (it verifies the PyTorch
  CUDA environment, which this worker does not use).
