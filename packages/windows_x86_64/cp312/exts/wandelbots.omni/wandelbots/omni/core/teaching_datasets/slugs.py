"""Turn stage names into the slug identifiers the dataset API requires.

A pose's identifier is its prim name with "_" written as "-", and the import names the
prim from the identifier the other way round. Identifiers never contain "_", so the two
map onto each other and renaming a prim gives the pose a new identifier.
"""

from __future__ import annotations

import re
import unicodedata

__all__ = [
    "SLUG_PATTERN",
    "DATASET_PREFIX",
    "POSE_PREFIX",
    "ROUTINE_PREFIX",
    "is_slug",
    "pose_id_from_prim_name",
    "prim_name_from_pose_id",
    "slugify",
    "SlugAllocator",
]

#: The pattern the server enforces. Kept here so the UI can validate before sending.
SLUG_PATTERN = re.compile(r"^[A-Za-z][A-Za-z0-9-]*$")

DATASET_PREFIX = "d"
POSE_PREFIX = "p"
ROUTINE_PREFIX = "r"

_NOT_ALLOWED = re.compile(r"[^a-z0-9]+")
_DASHES = re.compile(r"-{2,}")


def is_slug(value: str) -> bool:
    """Whether *value* is accepted by the server as an identifier."""
    return bool(SLUG_PATTERN.match(value))


def slugify(name: str, *, prefix: str) -> str:
    """A valid slug derived from *name*.

    *prefix* stands in for an empty name and goes in front of a leading digit, so
    ``1_home`` and ``2_home`` stay distinct. Accents fold to their base letter.
    """
    decomposed = unicodedata.normalize("NFKD", name.strip().lower())
    # Drop the combining marks NFKD split off rather than letting the filter turn them
    # into separators, which would make "ubergabe" out of "u-bergabe".
    folded = "".join(c for c in decomposed if not unicodedata.combining(c))
    slug = _DASHES.sub("-", _NOT_ALLOWED.sub("-", folded)).strip("-")
    if not slug:
        return prefix
    if not slug[0].isalpha():
        return f"{prefix}-{slug}"
    return slug


def pose_id_from_prim_name(prim_name: str) -> str:
    """The pose identifier for a prim, e.g. ``up1-p3`` for ``up1_p3``.

    A prim name that does not give a valid identifier that way, such as one starting
    with "_", is slugified instead.
    """
    candidate = prim_name.replace("_", "-")
    if is_slug(candidate):
        return candidate
    return slugify(prim_name, prefix=POSE_PREFIX)


def prim_name_from_pose_id(pose_id: str) -> str:
    """The prim name an imported pose gets, e.g. ``up1_p3`` for ``up1-p3``."""
    return pose_id.replace("-", "_")


class SlugAllocator:
    """Hands out slugs that are unique within one dataset.

    Collisions get a ``-2``, ``-3`` suffix in the order names are allocated.
    """

    def __init__(self) -> None:
        self._taken: set[str] = set()

    def allocate(self, name: str, *, prefix: str) -> str:
        return self.allocate_slug(slugify(name, prefix=prefix))

    def allocate_slug(self, base: str) -> str:
        """*base* itself if it is free, otherwise *base* with a numeric suffix."""
        candidate = base
        counter = 2
        while candidate in self._taken:
            candidate = f"{base}-{counter}"
            counter += 1
        self._taken.add(candidate)
        return candidate

    def reserve(self, slug: str) -> None:
        """Mark *slug* as taken, e.g. a routine carried over from an earlier revision."""
        self._taken.add(slug)

    def try_reserve(self, slug: str) -> bool:
        """Take *slug* as it is if it is free. False if it is taken or not a slug."""
        if slug in self._taken or not is_slug(slug):
            return False
        self._taken.add(slug)
        return True
