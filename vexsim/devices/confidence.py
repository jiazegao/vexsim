"""How sure a V5 Distance Sensor is of a reading, as team 1239E's logs show it (phase 25.4).

The MCL review measured, on logs 99-158, the chance of each confidence bucket given how far
the map says the sensor's target is and how far the reading is off it (``CONF_TABLE``), and
then, to make each bucket as often wrong as in the logs, how often a reading of each bucket
is a gross error besides (``GROSS``): docs/research/1239e_mcl_sensor_packet.md, section 4.7
and Appendix B. At 200 mm or less the sensor says 10, whatever it reads.
"""

from __future__ import annotations

import numpy as np

MM_PER_IN = 25.4
CLOSE_MM = 200  # at or under this, the confidence is CLOSE_CONFIDENCE
CLOSE_CONFIDENCE = 10
BUCKETS = ((63, 63), (40, 62), (20, 39), (10, 19), (0, 9))  # each bucket's confidences

# P(bucket | distance, error): rows by the distance in 10 in bins (the last, 60 in and over),
# then by the error (1 in or less, 1-3 in, more than 3 in), then the buckets above
CONF_TABLE = (
    ((0.7316, 0.0050, 0.0072, 0.2560, 0.0002), (0.6570, 0.0171, 0.0251, 0.2979, 0.0030),
     (0.5540, 0.0597, 0.1591, 0.1375, 0.0897)),
    ((0.9590, 0.0184, 0.0160, 0.0057, 0.0009), (0.8576, 0.0515, 0.0547, 0.0250, 0.0112),
     (0.7761, 0.0457, 0.0663, 0.0650, 0.0469)),
    ((0.9365, 0.0282, 0.0207, 0.0080, 0.0066), (0.7688, 0.0802, 0.0778, 0.0444, 0.0287),
     (0.5871, 0.1203, 0.1346, 0.0992, 0.0588)),
    ((0.7476, 0.1000, 0.1009, 0.0312, 0.0202), (0.4312, 0.1701, 0.2146, 0.1160, 0.0681),
     (0.3656, 0.1539, 0.2089, 0.1707, 0.1008)),
    ((0.6056, 0.1148, 0.1306, 0.0893, 0.0598), (0.4549, 0.1293, 0.1516, 0.1727, 0.0915),
     (0.2546, 0.1349, 0.2097, 0.2434, 0.1573)),
    ((0.4941, 0.1288, 0.1118, 0.1062, 0.1590), (0.1916, 0.1234, 0.2027, 0.1792, 0.3032),
     (0.1695, 0.1044, 0.2350, 0.2800, 0.2111)),
    ((0.2053, 0.2588, 0.2272, 0.1373, 0.1713), (0.0934, 0.2976, 0.2469, 0.2252, 0.1369),
     (0.1239, 0.0646, 0.1418, 0.2915, 0.3782)),
)  # fmt: skip
GROSS = (0.10, 0.28, 0.33, 0.36, 0.54)  # each bucket's share of extra gross errors


# Object size (phase 25.7), from logs 99-1018 over 200 mm: by confidence bucket, how often a
# reading has no size (-1), and its median size when it has one (8, 38, 53, 85 and 82 over
# every target, scaled to a wall square on, 97); at confidence 63, the median by distance (mm)
# against its 82; walls by incidence (97 square on, 71 at 45-55 degrees); the spread (walls'
# 10th-90th percentiles, 71-108 around 89). Something off the map reads as a wall would:
# what it loses (70 against a wall's 89) is in its lower confidence.
NO_SIZE = (0.010, 0.070, 0.105, 0.509, 1.0)
SIZE = (97, 101, 63, 45, 9)
SIZE_BY_MM = ((300, 1.05), (550, 0.93), (850, 1.01), (1200, 1.12), (1700, 1.30), (2300, 1.49))
SIZE_PER_DEGREE = 0.0054  # lost per degree off square
UNMAPPED_REFLECTIVITY = 1.0
SIZE_SPREAD = 0.16  # lognormal sigma
CLOSE_SIZE = 85  # a wall at 200 mm or less


def object_size(
    mm: float, confidence: int, angle_deg: float, reflectivity: float, gain: float,
    rng: np.random.Generator,
) -> int:  # fmt: skip
    """The object size a reading reports by the model of 1239E's logs: -1 as often as its
    confidence bucket has none, otherwise its bucket's size by the distance, the angle, the
    target's reflectivity and the sensor's gain, with the logs' spread, 0 to 400."""
    if mm <= CLOSE_MM:
        base, missing = CLOSE_SIZE, NO_SIZE[0]
    else:
        bucket = next(k for k, (low, high) in enumerate(BUCKETS) if low <= confidence <= high)
        base, missing = SIZE[bucket], NO_SIZE[bucket]
    if rng.random() < missing:
        return -1
    at_mm = np.interp(mm, [m for m, _ in SIZE_BY_MM], [f for _, f in SIZE_BY_MM])
    angle = max(0.0, 1.0 - SIZE_PER_DEGREE * angle_deg)
    size = base * at_mm * angle * reflectivity * gain * float(np.exp(rng.normal(0.0, SIZE_SPREAD)))
    return int(min(max(round(size), 0), 400))


def error_class(error_mm: float) -> int:
    error_in = error_mm / MM_PER_IN
    return 0 if error_in <= 1.0 else 1 if error_in <= 3.0 else 2


def table_confidence(
    distance_mm: float, error_mm: float, rng: np.random.Generator
) -> tuple[int, int]:
    """A confidence drawn from the table for a target ``distance_mm`` away read
    ``error_mm`` off, and its bucket (0 for 63, ..., 4 for 0-9)."""
    row = CONF_TABLE[min(6, int(distance_mm / MM_PER_IN // 10))][error_class(error_mm)]
    u, total, bucket = rng.random(), 0.0, len(BUCKETS) - 1
    for k, p in enumerate(row):
        total += p
        if u < total:
            bucket = k
            break
    low, high = BUCKETS[bucket]
    return int(rng.integers(low, high + 1)), bucket


def gross_error(reading_mm: float, rng: np.random.Generator) -> float:
    """A gross error in a reading's place: three times in four short, 0.15 to 0.85 of the
    way (something in front of it), otherwise 3 to 30 in long."""
    if rng.random() < 0.75:
        return reading_mm * float(rng.uniform(0.15, 0.85))
    return reading_mm + float(rng.uniform(3.0, 30.0)) * MM_PER_IN
