"""Provider identity checks for saved and profile-configured simulation models."""

import copy
import json
import subprocess
import sys
from pathlib import Path

import pytest
from catbot_policy.protocol import validate_provider_contract
from mapping_fixture import profile_values

from catbot_description import load_profile, profile_hash


@pytest.fixture
def provider():
    fixture = json.loads(
        (Path(__file__).parents[3] / "tests/fixtures/contract.json").read_text()
    )
    metadata = fixture["metadata"]
    mapping = fixture["mapping"]
    description = load_profile(profile_values(mapping))
    contract = copy.deepcopy(fixture["rollout"]["contract"])
    contract.update(mapping=mapping, robot_profile_sha256=profile_hash(description))
    return contract, metadata, mapping, description


def test_saved_model_with_or_without_profile(provider):
    value, metadata, mapping, description = provider
    validate_provider_contract(value, metadata, mapping)
    validate_provider_contract(value, metadata, mapping, description)


@pytest.fixture
def configured(provider):
    value, metadata, mapping, description = provider
    description.update(
        schema_version=2,
        geometry={"upper_length_m": 0.2, "lower_length_m": 0.3},
    )
    description = load_profile(description)
    value.update(
        version=2,
        source_model_sha256=metadata["model_sha256"],
        model_sha256="f" * 64,
        geometry=description["geometry"],
        robot_profile_sha256=profile_hash(description),
    )
    return value, metadata, mapping, description


def test_configured_model_preserves_checkpoint_provenance(configured):
    validate_provider_contract(*configured)


@pytest.mark.parametrize(
    "change",
    [
        {"version": 3},
        {"version": True},
        {"version": 1},
        {"source_model_sha256": "wrong"},
        {"model_sha256": "invalid"},
        {"robot_profile_sha256": "wrong"},
        {"mapping": {}},
        {"geometry": {}},
        {"model": {"unexpected": 1}},
        {"world": {"unexpected": 1}},
        {"policy_contract": {}},
        {"settings": {}},
    ],
)
def test_configured_provider_mismatches_are_rejected(configured, change):
    value, metadata, mapping, description = configured
    value.update(change)
    with pytest.raises(ValueError, match="Provider model"):
        validate_provider_contract(value, metadata, mapping, description)


def test_configured_model_requires_explicit_description(configured):
    value, metadata, mapping, _ = configured
    with pytest.raises(ValueError, match="Provider model"):
        validate_provider_contract(value, metadata, mapping)


@pytest.mark.parametrize("configured", [False, True])
def test_fake_rollout_reports_supplied_profile(provider, configured):
    _, metadata, mapping, description = provider
    if configured:
        description.update(
            schema_version=2,
            geometry={"upper_length_m": 0.2, "lower_length_m": 0.3},
        )
        description = load_profile(description)
    worker = Path(__file__).parents[3] / "tests/fixtures/fake_worker.py"
    result = subprocess.run(
        [
            sys.executable,
            str(worker),
            "-m",
            "catbot_rollout.worker",
            "--robot-description",
            json.dumps(description),
        ],
        input="",
        text=True,
        capture_output=True,
        timeout=10,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    value = json.loads(result.stdout)["contract"]
    validate_provider_contract(value, metadata, mapping, description)
    assert value["robot_profile_sha256"] == profile_hash(description)


@pytest.mark.parametrize(
    "hardware", [None, [], [0.0] * 33, [1.1] * 34, [float("nan")] * 34]
)
def test_conditioned_provider_requires_valid_hardware(provider, hardware):
    value, metadata, mapping, description = provider
    metadata["policy_contract"]["version"] = 6
    value["policy_contract"] = copy.deepcopy(metadata["policy_contract"])
    value["hardware"] = hardware
    with pytest.raises(ValueError, match="hardware|Hardware"):
        validate_provider_contract(value, metadata, mapping, description)


def test_conditioned_provider_hardware_survives_feedback_validation(provider):
    from catbot_policy.protocol import validate_feedback

    value, metadata, mapping, description = provider
    metadata["policy_contract"]["version"] = 6
    value["policy_contract"] = copy.deepcopy(metadata["policy_contract"])
    value["hardware"] = [i / 34 for i in range(34)]
    validate_provider_contract(value, metadata, mapping, description)
    fixture = json.loads(
        (Path(__file__).parents[3] / "tests/fixtures/contract.json").read_text()
    )
    feedback = {**fixture["feedback"], "hardware": value["hardware"]}
    assert validate_feedback(feedback)["hardware"] == value["hardware"]
