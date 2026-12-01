"""Configured geometry must preserve checkpoint lineage; no hash bypass."""

import pytest
from catbot_policy.configuration import provider_model_matches


def test_legacy_model_requires_exact_original_hash():
    assert provider_model_matches(
        {"version": 1, "model_sha256": "original"}, "original"
    )
    assert not provider_model_matches(
        {"version": 1, "model_sha256": "changed"}, "original"
    )


@pytest.mark.parametrize(
    "change",
    [
        {},
        {"version": 1},
        {"source_model_sha256": "wrong"},
        {"geometry": {"upper_length_m": 0.1, "lower_length_m": 0.2}},
        {"model_sha256": "invalid"},
        {"version": True},
    ],
)
def test_configured_model_requires_source_geometry_and_effective_hash(change):
    geometry = {"upper_length_m": 0.31, "lower_length_m": 0.24}
    value = {
        "version": 2,
        "source_model_sha256": "original",
        "model_sha256": "a" * 64,
        "geometry": geometry,
    }
    value.update(change)
    assert provider_model_matches(value, "original", geometry) == (not change)
    assert not provider_model_matches(value, "original")
