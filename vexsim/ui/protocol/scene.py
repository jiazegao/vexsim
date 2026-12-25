"""A run's scene: the robot and the field as the page draws them."""

from __future__ import annotations

from typing import Annotated, Literal

from pydantic import Field

from vexsim.ui.protocol.base import _Message


class WheelMount(_Message):
    name: str
    x: float  # robot frame: +x forward, +y left
    y: float
    heading: float
    diameter: float
    type: str
    roller: float  # mecanum: the ground rollers' angle to the wheel's axis; else 0


class SensorMount(_Message):
    kind: Literal["imu", "distance", "gps"]
    port: int
    x: float  # robot frame
    y: float
    heading: float  # where it faces


class MechanismMount(_Message):
    name: str
    range: tuple[float, float] | None  # hard stops, output degrees from the start


class RobotScene(_Message):
    name: str
    footprint: tuple[float, float]  # length (x) by width (y); of the box around a shape
    # a robot with a body.shape: its edge, as closed loops (robot frame) with the shape on
    # their left; filled together (nonzero), they're the shape. None: the footprint rectangle,
    # centered on the robot's origin
    outline: list[list[tuple[float, float]]] | None = None
    wheels: list[WheelMount]
    sensors: list[SensorMount]
    mechanisms: list[MechanismMount]


class CircleObstacle(_Message):
    shape: Literal["circle"]
    name: str
    x: float
    y: float
    radius: float
    color: str | None
    solid: bool  # False: robots drive over it, only sensors see it
    # its top above the floor (None: taller than any sensor) and its bottom: the page draws
    # taller ones over lower ones, as the field looks from above (left out: a scene made before)
    height: float | None = None
    bottom: float = 0.0
    motion: list[tuple[float, float, float]] | None = None  # simulation s, dx and dy in


class PolygonObstacle(_Message):
    shape: Literal["polygon"]
    name: str
    points: list[tuple[float, float]]
    color: str | None
    solid: bool
    height: float | None = None  # as a circle's
    bottom: float = 0.0
    motion: list[tuple[float, float, float]] | None = None  # simulation s, dx and dy in


class PieceStyle(_Message):
    radius: float
    color: str | None


Obstacle = Annotated[CircleObstacle | PolygonObstacle, Field(discriminator="shape")]


class FieldLine(_Message):
    """A line on the floor (a field config's ``autonomous_line``), which nothing touches."""

    name: str
    # a run is judged by whether it crosses a divider in its autonomous; the others are only tape
    role: Literal["divider", "midfield", "load_zone"]
    x: float  # its middle
    y: float
    heading: float  # which way it runs
    length: float | None  # None: across the whole field
    width: float | None  # None: a line with no width of its own
    color: str | None


class FieldScene(_Message):
    name: str
    size: tuple[float, float]  # inside the walls, centered on the origin
    obstacles: list[Obstacle]  # the elements on the field as the run starts
    pieces: list[PieceStyle]  # game pieces, in the order frames give their positions
    # the elements the robot code can put on the field (vexsim::set_element; the field config's
    # ``changes: true``) that aren't on it as the run starts (``present: false``)
    off_field: list[Obstacle] = []
    lines: list[FieldLine] = []  # tape on the floor (none in a scene made before they were sent)
