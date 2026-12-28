import json
import logging
import os
from collections.abc import Mapping
from pathlib import Path
from typing import TYPE_CHECKING, cast

if TYPE_CHECKING:
    from .._device import JsonValue

from dotenv import load_dotenv

logger = logging.getLogger(__name__)


def is_dev() -> bool:
    """Check if the environment is set to development.

    :return: True if the environment is set to development, False otherwise
    """
    res = load_dotenv(".env")
    config_data = os.environ
    if config_data is None and res is False:
        raise ValueError("No config file found. Create a .env file in src/raspi")
    return config_data.get("ENV") == "dev"


def create_dataclass(
    dataclass: dict[str, str], data: Mapping[str, object]
) -> dict[str, str]:
    for key in data:
        k = key.split("_")[-1]
        dataclass[k] = key
    return dataclass


def get_pinconfig(
    filepath: str = "src/raspi/pinconfig.json",
) -> dict[str, "JsonValue"]:
    """Get the pin configuration from a JSON file.

    :param filepath: the path to the JSON file
    :return: the pin configuration
    """
    with Path(filepath).open(encoding="utf-8") as file:
        return cast("dict[str, JsonValue]", json.load(file))
