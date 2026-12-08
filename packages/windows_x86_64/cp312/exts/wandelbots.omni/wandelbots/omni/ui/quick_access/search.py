"""Ranking quick-access entries against the text the user typed."""

from __future__ import annotations

import re
from dataclasses import dataclass

_NON_ALPHANUMERIC = re.compile(r"[^a-z0-9]+")


def normalize(text: str) -> str:
    """Lower-case words only, so "Save As..." and "save as" compare equal."""
    return " ".join(_NON_ALPHANUMERIC.sub(" ", text.lower()).split())


def compact(text: str) -> str:
    return text.replace(" ", "")


@dataclass(frozen=True)
class SearchText:
    name: str
    path: str
    name_compact: str
    path_compact: str

    @classmethod
    def build(cls, name: str, path: str) -> SearchText:
        normalized_name = normalize(name)
        normalized_path = normalize(path)
        return cls(
            normalized_name,
            normalized_path,
            compact(normalized_name),
            compact(normalized_path),
        )


def score(search_text: SearchText, query: str) -> int:
    """Higher is a better match, zero is no match.

    A substring of the name wins over one of the menu path, and both win
    over typed initials ("ctn" for "Connect to NOVA"); earlier positions
    and fewer skipped letters rank higher within each kind.
    """
    best = 0
    position = search_text.name.find(query)
    if position >= 0:
        best = max(best, 1000 - position * 6)
    position = search_text.path.find(query)
    if position >= 0:
        best = max(best, 600 - position * 3)
    terms = query.split()
    if terms and all(term in search_text.path for term in terms):
        best = max(best, 420)
    query_compact = compact(query)
    best = max(best, _subsequence_bonus(query_compact, search_text.name_compact, 500))
    best = max(best, _subsequence_bonus(query_compact, search_text.path_compact, 320))
    return best


def _subsequence_bonus(query: str, candidate: str, base: int) -> int:
    subsequence = subsequence_score(query, candidate)
    if subsequence == 0:
        return 0
    return base + subsequence


def subsequence_score(query: str, candidate: str) -> int:
    """Positive when every query letter appears in order in the candidate."""
    if not query or len(query) > len(candidate):
        return 0
    query_index = 0
    last_index = -1
    gaps = 0
    for index, character in enumerate(candidate):
        if character != query[query_index]:
            continue
        if last_index >= 0:
            gaps += index - last_index - 1
        last_index = index
        query_index += 1
        if query_index == len(query):
            break
    if query_index != len(query):
        return 0
    return max(1, 220 - gaps * 5 - (len(candidate) - len(query)))
