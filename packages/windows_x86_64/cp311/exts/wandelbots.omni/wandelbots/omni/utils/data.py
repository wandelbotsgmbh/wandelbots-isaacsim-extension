from functools import singledispatch
from typing import Any

from pydantic import BaseModel


@singledispatch
def format_object_for_export(_object: Any, keys_to_remove: set[str]) -> Any:
    """
    Recursively remove keys from dictionaries on a nested object of pydantic models, dicts, and lists.
    Pydantic models are converted to dictionaries before processing.

    Args:
        _object: Pydantic model or dict
        keys_to_remove: set of keys to remove from the object

    Returns:
        cleaned_object
    """
    return _object


@format_object_for_export.register
def _(_object: dict, keys_to_remove: set[str]) -> dict:
    return {
        k: format_object_for_export(v, keys_to_remove)
        for k, v in _object.items()
        if k not in keys_to_remove
    }


@format_object_for_export.register
def _(_object: BaseModel, keys_to_remove: set[str]) -> dict:
    exported: dict = format_object_for_export(_object.dict(), keys_to_remove)
    return exported


@format_object_for_export.register
def _(_object: list, keys_to_remove: set[str]) -> list:
    return [format_object_for_export(item, keys_to_remove) for item in _object]
