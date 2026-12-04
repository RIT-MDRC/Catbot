"""Standalone ONNX export of a scripted policy actor.

deployment.export_checkpoint runs this module in a clean interpreter:
the ONNX exporter stack (protobuf registration, dynamo caches, module
state left by test doubles) is sensitive to host-process state, and a
bundle export must not depend on what the calling process did earlier.
"""

import sys
from pathlib import Path

import torch

from catbot_policy.protocol import OBSERVATION_DIMENSION


def main(argv=None) -> None:
    scripted, output = (Path(argument) for argument in (argv or sys.argv[1:3]))
    module = torch.jit.load(str(scripted), map_location="cpu").eval()
    torch.onnx.export(
        module,
        torch.zeros(1, OBSERVATION_DIMENSION),
        str(output),
        input_names=["observation"],
        output_names=["action"],
        opset_version=17,
        dynamo=False,
    )


if __name__ == "__main__":
    main()
