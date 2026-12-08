"""Python values as nested USD dictionaries for customData, and back.

A USD dictionary holds scalars, typed arrays and dictionaries, but no list of
dictionaries and no None. A list that is no typed array becomes a dictionary of
items with its length, and None becomes a dictionary with a marker key, so every
value comes back as it went in.
"""

from __future__ import annotations

from typing import Any

from pxr import Vt

LIST_LENGTH_KEY = "listLength"
ITEM_KEY_PREFIX = "item"
NONE_KEY = "isNone"
_ARRAY_TYPES = (
    Vt.BoolArray,
    Vt.IntArray,
    Vt.Int64Array,
    Vt.DoubleArray,
    Vt.FloatArray,
    Vt.StringArray,
    Vt.TokenArray,
)


def _item_key(index: int) -> str:
    return f"{ITEM_KEY_PREFIX}{index:04d}"


def _typed_array(items: list) -> Any:
    """A typed array for a list of one scalar type, or None."""
    if not items:
        return None
    if all(isinstance(item, bool) for item in items):
        return Vt.BoolArray(items)
    if all(isinstance(item, int) and not isinstance(item, bool) for item in items):
        return Vt.Int64Array(items)
    if all(isinstance(item, float) for item in items):
        return Vt.DoubleArray(items)
    if all(isinstance(item, str) for item in items):
        return Vt.StringArray(items)
    return None


def to_custom_data(value: object) -> object:
    """*value* in a form customData can hold. Raises TypeError for other types."""
    if value is None:
        return {NONE_KEY: True}
    if isinstance(value, dict):
        return {str(key): to_custom_data(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        array = _typed_array(list(value))
        if array is not None:
            return array
        items = {
            _item_key(index): to_custom_data(item) for index, item in enumerate(value)
        }
        return {LIST_LENGTH_KEY: len(value), **items}
    if isinstance(value, (bool, int, float, str)):
        return value
    raise TypeError(f"{type(value).__name__} cannot be stored in customData.")


def from_custom_data(value: object) -> object:
    """The Python value to_custom_data() turned into *value*."""
    if isinstance(value, _ARRAY_TYPES):
        return list(value)
    if not isinstance(value, dict):
        return value
    if value.get(NONE_KEY) is True and len(value) == 1:
        return None
    if LIST_LENGTH_KEY in value:
        length = int(value[LIST_LENGTH_KEY])
        return [
            from_custom_data(value.get(_item_key(index))) for index in range(length)
        ]
    return {key: from_custom_data(item) for key, item in value.items()}
