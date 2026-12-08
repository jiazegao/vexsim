"""New fields, for the app's New field: an empty field (its walls only, 144 x 144 in), or a copy
of one of vexsim's example fields (examples/fields, beside the package in a clone, as teams
install it; a copy installed without them offers none). ``create`` writes a new file and never
overwrites one.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from vexsim.app.configs import PatchError
from vexsim.app.yamledit import Change, _word, apply

SIZE_IN = (144, 144)  # a V5RC field's walls, nominally


@dataclass(frozen=True)
class Example:
    file: str  # its file's name in examples/fields
    name: str  # what the field is called
    detail: str  # "144 x 144 in, 9 elements"


def examples_folder() -> Path | None:
    """vexsim's example fields, where they sit beside the package (a clone); None without."""
    import vexsim

    folder = Path(vexsim.__file__).resolve().parent.parent / "examples" / "fields"
    return folder if folder.is_dir() else None


def examples() -> list[Example]:
    """The example fields a new field can start from: those that read without errors."""
    from vexsim.config.loader import validate_field

    folder = examples_folder()
    found = []
    for path in sorted(folder.glob("*.yaml")) if folder else []:
        report = validate_field(path)
        if report.config is None or not report.ok:
            continue
        width, height = report.config.size_in
        count = len(report.config.elements)
        detail = f"{width:g} x {height:g} in"
        if count:
            detail += f", {count} element{'s' if count != 1 else ''}"
        found.append(Example(path.name, report.config.name or path.stem, detail))
    return found


def field_text(name: str) -> str:
    """A new field config: the walls, and where the game elements go."""
    width, height = SIZE_IN
    lines = [
        f"# {name}: a field for vexsim (README, section 5). Lengths are inches from the field's",
        "# center, +x and +y as in docs/conventions.md; angles are degrees counter-clockwise",
        "# from +x.",
        "",
        "version: 1",
        f"name: {_word(name)}",
        "",
        "# Inside the walls: real fields measure a little less, so measure yours.",
        f"size_in: [{width}, {height}]",
        "",
        "# Obstacles stay put; pieces are discs the robot pushes (a ball, a ring). List them in",
        "# place of the [] below, one a line, for example:",
        "#   - {type: obstacle, name: barrier, shape: rect, pos_in: [0, 0], size_in: [48, 3]}",
        "#   - {type: obstacle, name: goal, shape: circle, pos_in: [-48, 48], diameter_in: 10}",
        "#   - {type: piece, name: ball, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25}",
        "elements: []",
        "",
    ]
    return "\n".join(lines)


def create(path: Path, name: str, example: str | None = None) -> str:
    """Write a new field config at ``path`` (never over a file): an empty field, or a copy of
    the example field ``example`` (its file's name, as ``examples`` lists it) named ``name``.
    Returns its text."""
    if path.suffix.lower() not in (".yaml", ".yml"):
        raise PatchError(f"{path.name} isn't a YAML file name (it should end in .yaml)")
    if example is None:
        text = field_text(name)
    else:
        folder = examples_folder()
        if folder is None or example not in {e.file for e in examples()}:
            raise PatchError(f"vexsim has no example field {example!r}")
        text = (folder / example).read_text(encoding="utf-8").replace("\r\n", "\n")
        text = apply(text, [Change("set", "name", name)])
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.open("x", encoding="utf-8", newline="\n") as file:
            file.write(text)
    except FileExistsError:
        raise PatchError(f"{path.name} is already there: pick another name") from None
    return text
