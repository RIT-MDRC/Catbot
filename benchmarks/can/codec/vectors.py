"""Generate reference bytes and physical values with the deployed Python codec."""

import json
import sys
from collections.abc import Iterator

import cantools


def vectors(path: str) -> Iterator[str]:
    database = cantools.database.load_file(path)
    if not isinstance(database, cantools.database.can.Database):
        raise TypeError("expected CAN database")
    for message in database.messages:
        for pattern in ("0000000000000000", "0000a0bf18fcfa00", "0501000008010180"):
            payload = bytes.fromhex(pattern)[: message.length]
            values = message.decode_simple(payload, decode_choices=False)
            # Canonicalize unused padding bits before comparing encoders.
            encoded = message.encode(values, strict=False)
            yield json.dumps((message.frame_id, list(encoded), values), allow_nan=False)


if __name__ == "__main__":
    for vector in vectors(sys.argv[1]):
        sys.stdout.write(vector + "\n")
