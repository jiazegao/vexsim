"""The statistics ``vexsim bench compare`` rests on: Student's t, a success rate's Wilson interval,
McNemar's exact test, and how sure the mean of a grid's trials is.

A list of seeds is as many independent trials. A grid of robots by runs isn't: its trials share a
robot along one side, and a run (where the robot was put down, its battery) along the other. A
hundred trials whose errors all come from ten starts say no more than ten would, and taken for a
hundred they give an interval a third as wide as it should be. So a grid's interval is reckoned
from the spread between its robots, from the spread between its runs and from both at once, and
the widest is taken (``spreads``). On made-up grids of 2 x 3 to 20 x 5, whose trials vary with the
robot, the run, both or neither, 95% intervals made so held the truth 94 to 99% of the time. Taken
for independent trials, as little as 27% (tests/test_bench_compare.py has a small simulation).
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

Z95 = 1.959963984540054  # the normal distribution's 97.5th percentile
NONE = 1e-12  # a variance under this is rounding: there is no spread
# A grid's trials: the robot seed of each, and its run seed. None: a list of seeds
Grid = tuple[Sequence[int], Sequence[int]] | None


def _beta_fraction(a: float, b: float, x: float) -> float:
    """The incomplete beta function's continued fraction (modified Lentz)."""
    tiny = 1e-300
    c, d = 1.0, 1.0 - (a + b) * x / (a + 1.0)
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 400):
        for numerator in (
            m * (b - m) * x / ((a + 2 * m - 1.0) * (a + 2 * m)),
            -(a + m) * (a + b + m) * x / ((a + 2 * m) * (a + 2 * m + 1.0)),
        ):
            d = 1.0 + numerator * d
            d = 1.0 / (d if abs(d) > tiny else tiny)
            c = 1.0 + numerator / c
            c = c if abs(c) > tiny else tiny
            h *= c * d
        if abs(c * d - 1.0) < 1e-15:
            break
    return h


def _beta(a: float, b: float, x: float) -> float:
    """The regularized incomplete beta function, I_x(a, b)."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    log_front = (
        math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log1p(-x)
    )
    front = math.exp(log_front)
    if x < (a + 1.0) / (a + b + 2.0):
        return front * _beta_fraction(a, b, x) / a
    return 1.0 - front * _beta_fraction(b, a, 1.0 - x) / b


def t_cdf(t: float, dof: float) -> float:
    """Student's t distribution with ``dof`` degrees of freedom: P(T <= t)."""
    tail = 0.5 * _beta(dof / 2.0, 0.5, dof / (dof + t * t))
    return 1.0 - tail if t > 0 else tail


def t_quantile(p: float, dof: float) -> float:
    """The t with P(T <= t) = ``p``, by bisection: to 1e-12."""
    if not 0.0 < p < 1.0:
        raise ValueError(f"p must be in (0, 1), got {p}")
    if p < 0.5:
        return -t_quantile(1.0 - p, dof)
    low, high = 0.0, 1.0
    while t_cdf(high, dof) < p:
        low, high = high, high * 2.0
    while high - low > 1e-12 * max(1.0, high):
        middle = 0.5 * (low + high)
        low, high = (middle, high) if t_cdf(middle, dof) < p else (low, middle)
    return 0.5 * (low + high)


def wilson(successes: float, n: float, z: float = Z95) -> tuple[float, float]:
    """The Wilson score interval of a success rate (95% by default)."""
    if n == 0:
        return (math.nan, math.nan)
    rate = successes / n
    scale = 1.0 + z * z / n
    center = (rate + z * z / (2 * n)) / scale
    half = z * math.sqrt(rate * (1.0 - rate) / n + z * z / (4 * n * n)) / scale
    return (max(0.0, center - half), min(1.0, center + half))


def mcnemar(gained: int, lost: int) -> float:
    """McNemar's exact two-sided p for paired successes: of the pairs that differ, ``gained``
    went one way and ``lost`` the other; under no change each way is a coin's toss."""
    n = gained + lost
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, k) for k in range(min(gained, lost) + 1))
    return min(1.0, 2 * tail / 2**n)


def half_width(d: np.ndarray, grid: Grid = None) -> float:
    """Half the 95% interval of the mean of ``d`` (Student's t); a grid's is its widest."""
    if grid is None:
        n = len(d)
        return t_quantile(0.975, n - 1) * float(d.std(ddof=1)) / math.sqrt(n)
    return max(t_quantile(0.975, dof) * math.sqrt(variance) for variance, dof in spreads(d, grid))


def rate_interval(won: np.ndarray, grid: Grid = None) -> tuple[float, float]:
    """A success rate's Wilson 95% interval; ``won`` is 1 for each success and 0 for the rest. A
    grid's is for as many independent trials as the spread between its robots and its runs says
    it's worth, and no fewer than ``fewest``: it can't be worth less. That's what it is for where
    there's no spread to go by (every trial succeeded, say)."""
    n, rate = len(won), float(won.mean())
    if grid is None:
        return wilson(int(won.sum()), n)
    half = half_width(won, grid)
    worth = Z95**2 * rate * (1.0 - rate) / half**2 if half**2 > NONE else 0.0
    worth = min(max(worth, fewest(grid)), n)
    return wilson(rate * worth, worth)


def change_p(d: np.ndarray, grid: Grid = None) -> float:
    """McNemar's exact p for paired successes; ``d`` is 1 where one was gained, -1 where one was
    lost and 0 for the rest. A grid's is no less than the spread of ``d`` between its robots and
    its runs gives, or if every trial changed alike, than ``fewest`` trials would."""
    gained, lost = int((d > 0).sum()), int((d < 0).sum())
    p = mcnemar(gained, lost)
    if grid is None or gained == lost:
        return p
    ways = [(variance, dof) for variance, dof in spreads(d, grid) if variance > NONE]
    if not ways:
        return max(p, mcnemar(fewest(grid), 0))
    return max(p, *(2 * t_cdf(-abs(d.mean()) / math.sqrt(variance), dof) for variance, dof in ways))


# --- a grid of robots by runs --------------------------------------------------------------------


def fewest(grid: Grid) -> int:
    """How many robots a grid has, or how many runs, if that's fewer."""
    return min(len(set(seeds)) for seeds in grid)


def spreads(d: np.ndarray, grid: Grid) -> list[tuple[float, float]]:
    """How far off the mean of a grid's numbers may be: a variance and its degrees of freedom, as
    the spread between the robots has it, as the spread between the runs does, and as both do at
    once (the two added, less what neither explains, which both counted; Satterthwaite's degrees
    of freedom). Trials may be missing from the grid, but not all of one robot's or one run's."""
    n, off = len(d), d - d.mean()
    ways, sides = [], []
    for seeds in grid:
        is_of = (np.asarray(seeds)[:, None] == np.unique(seeds)).astype(float)  # trial x group
        groups = is_of.shape[1]
        among = float(((off @ is_of) ** 2).sum()) / n**2
        ways.append((groups / (groups - 1) * among, groups - 1))
        sides.append(is_of)
    # what's left of each trial once its robot's part and its run's are taken out
    both_of = np.hstack(sides)
    parts, _, rank, _ = np.linalg.lstsq(both_of, d, rcond=None)
    free = max(n - int(rank), 1)
    rest = float(((d - both_of @ parts) ** 2).sum()) / free / n
    (robots, i), (runs, j) = ways
    both = robots + runs - rest
    if both > 0:
        dof = both**2 / (robots**2 / i + runs**2 / j + rest**2 / free)
        ways.append((both, min(max(dof, min(i, j)), n - 1)))
    return ways
