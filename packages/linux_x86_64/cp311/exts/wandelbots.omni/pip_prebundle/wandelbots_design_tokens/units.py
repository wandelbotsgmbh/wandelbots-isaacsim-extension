"""Helpers for consuming token values that carry a CSS unit."""

_PX_SUFFIX = "px"


def px(value: str) -> float:
    """Strip the ``px`` suffix off a dimension token, e.g. ``"8px"`` -> ``8.0``."""
    if not value.endswith(_PX_SUFFIX):
        raise ValueError(f"not a px dimension: {value!r}")
    return float(value[: -len(_PX_SUFFIX)])
