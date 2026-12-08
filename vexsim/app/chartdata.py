"""Series for the browser's charts: thinned to a size worth sending, and rounded."""

from __future__ import annotations

import numpy as np


def every(count: int, limit: int) -> np.ndarray:
    """Which of ``count`` samples to send: all of them, or ``limit`` spread evenly (the
    first and the last among them)."""
    if count <= limit:
        return np.arange(count)
    return np.unique(np.linspace(0, count - 1, limit).round().astype(int))


def rounded(values, digits: int) -> list:
    """Numbers (or arrays of them) as lists, each rounded as f"{value:.{digits}f}" rounds it,
    as the commands' CSVs have them; NaN stays NaN. (np.round scales by 10**digits first: a
    number a hair off a half can scale to the half exactly, which then rounds to even, as
    2.28394999 did to 2.2840.)"""

    def each(value):
        return [each(v) for v in value] if isinstance(value, list) else round(value, digits)

    return each(np.asarray(values, dtype=float).tolist())
