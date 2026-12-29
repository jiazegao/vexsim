"""Phase 12.3: the Design view's changes to a config's YAML (vexsim/app/yamledit.py): values
set, list items added and removed, keys renamed, in their neighbours' style, with every
comment and line that isn't changed left as it was."""

import difflib
import re
from pathlib import Path

import pytest
import yaml

from tests.test_configs import ROBOT
from vexsim.app.configs import Edit, PatchError, check_text
from vexsim.app.yamledit import Change, apply, number

ROOT = Path(__file__).resolve().parents[1]
ROBOT_1239E = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"


def diff(before: str, after: str) -> list[str]:
    """The lines taken out (-) and put in (+)."""
    lines = difflib.unified_diff(before.splitlines(), after.splitlines(), lineterm="", n=0)
    return [line for line in lines if line[:1] in "+-" and not line.startswith(("---", "+++"))]


def comments(text: str) -> list[str]:
    return re.findall(r"#.*", text)


# --- setting values --------------------------------------------------------------------------


def test_a_value_is_set_where_it_is_written():
    assert diff(ROBOT, apply(ROBOT, [Change("set", "drivetrain.type", "xdrive")])) == [
        "-  type: differential",
        "+  type: xdrive",
    ]
    assert diff(ROBOT, apply(ROBOT, [Change("set", "name", "Bot #2: the sequel")])) == [
        "-name: test bot",
        '+name: "Bot #2: the sequel"',  # quoted: it wouldn't read back as itself
    ]
    assert diff(ROBOT, apply(ROBOT, [Change("set", "body.mass_kg", 6.75)])) == [
        "-  mass_kg: 6.0",
        "+  mass_kg: 6.75",
    ]
    assert apply(ROBOT, [Change("set", "body.mass_kg", 6)]) == ROBOT  # 6.0 already
    gearing = apply(ROBOT, [Change("set", "drivetrain.gearing.left.wheels", ["lf", "lb", "lm"])])
    assert diff(ROBOT, gearing) == [
        "-    left: {motors: [1], cartridge: blue, wheels: [lf, lb]}",
        "+    left: {motors: [1], cartridge: blue, wheels: [lf, lb, lm]}",
    ]


def test_words_and_numbers_are_written_to_read_back_as_themselves():
    ratio = apply(ROBOT, [Change("set", "drivetrain.gearing.left.ratio", "36:48")])
    assert 'ratio: "36:48"' in ratio  # plain YAML 1.1 would read 36:48 as 2208
    for word in ("yes", "null", "1.5", "on", "-", "a: b", "[x]", "# no"):
        assert check_text(apply(ROBOT, [Change("set", "name", word)]), "robot").config.name == word
    assert number(1e-05) == "1.0e-05" and number(6.0) == "6" and number(0.1) == "0.1"
    assert number(2.5e20) == "2.5e+20" and number(True) == "true"
    with pytest.raises(PatchError, match="isn't a number"):
        number(float("inf"))


def test_a_missing_key_is_added_with_a_value_of_any_kind():
    added = apply(ROBOT, [Change("set", "sensors[1].scale_error", 0.0025)])
    assert added.endswith("    port: 4   # the IMU\n    scale_error: 0.0025\n")
    section = apply(
        ROBOT, [Change("set", "mechanisms.lift", {"motors": [7, -8], "cartridge": "red"})]
    )
    assert section.endswith(
        "    port: 4   # the IMU\n\nmechanisms:\n  lift: {motors: [7, -8], cartridge: red}\n"
    )
    group = apply(
        ROBOT,
        [Change("set", "drivetrain.gearing.strafe", {"motors": [9], "cartridge": "blue"})],
    )
    assert diff(ROBOT, group) == ["+    strafe: {motors: [9], cartridge: blue}"]  # as its peers
    empty = apply(ROBOT + "mechanisms:\n", [Change("set", "mechanisms.intake", {"motors": [5]})])
    assert empty.endswith("mechanisms:\n  intake: {motors: [5]}\n")


def test_a_shape_replaces_a_footprint():
    shaped = apply(
        ROBOT,
        [
            Change("remove", "body.footprint_in"),
            Change("set", "body.shape", [{"type": "rect", "size_in": [18, 18]}]),
            Change("add", "body.shape", {"type": "circle", "pos_in": [-9, 0], "diameter_in": 6}),
        ],
    )
    assert diff(ROBOT, shaped) == [
        "-  footprint_in: [18, 18]   # square",
        "+  shape:",
        "+    - {type: rect, size_in: [18, 18]}",
        "+    - {type: circle, pos_in: [-9, 0], diameter_in: 6}",
    ]
    assert [i.location for i in check_text(shaped, "robot").issues] == ["body.shape"]  # 21 in


# --- list items ------------------------------------------------------------------------------


def test_list_items_are_added_in_their_neighbours_style():
    wheel = {"name": "lm", "pos_in": [0, 7], "type": "omni", "diameter_in": 3.25}
    assert diff(ROBOT, apply(ROBOT, [Change("add", "drivetrain.wheels", wheel)])) == [
        "+    - {name: lm, pos_in: [0, 7], type: omni, diameter_in: 3.25}",  # after rb
    ]
    rotation = {"type": "rotation", "port": 11, "tracking_wheel": {"pos_in": [0, -1.5]}}
    assert diff(ROBOT, apply(ROBOT, [Change("add", "sensors", rotation)])) == [
        "+  - type: rotation",  # the last sensor is a block: so is this one
        "+    port: 11",
        "+    tracking_wheel: {pos_in: [0, -1.5]}",
    ]
    motors = apply(ROBOT, [Change("add", "drivetrain.gearing.left.motors", 3)])
    assert "left: {motors: [1, 3], cartridge: blue" in motors


def test_a_list_is_made_where_there_was_none():
    bare = ROBOT.split("\n\nsensors:")[0] + "\n"
    made = apply(bare, [Change("add", "sensors", {"type": "imu", "port": 10})])
    assert made.endswith("rb]}\n\nsensors:\n  - {type: imu, port: 10}\n")  # a section apart
    for empty in ("sensors: []  # none yet\n", "sensors:\n"):
        text = bare + "\n" + empty
        made = apply(text, [Change("add", "sensors", {"type": "imu", "port": 10})])
        comment = "     # none yet" if "#" in empty else ""  # where it was
        assert made == bare + f"\nsensors:{comment}\n  - {{type: imu, port: 10}}\n"
        if comment:  # and back
            assert apply(made, [Change("remove", "sensors[0]")]) == text


def test_list_items_and_keys_are_removed_with_their_lines():
    block = apply(ROBOT, [Change("remove", "drivetrain.wheels[2]")])
    assert diff(ROBOT, block) == [
        "-    - name: rf",
        "-      pos_in: [5, -7]   # right side",
        "-      type: omni",
        "-      diameter_in: 3.25",
    ]
    flow = apply(ROBOT, [Change("remove", "drivetrain.wheels[3]")])
    assert diff(ROBOT, flow) == [
        "-    - {name: rb, pos_in: [-5, -7], type: omni, diameter_in: 3.25}"
    ]
    motor = apply(ROBOT, [Change("remove", "drivetrain.gearing.left.wheels[0]")])
    assert "left: {motors: [1], cartridge: blue, wheels: [lb]}" in motor
    key = apply(ROBOT, [Change("remove", "drivetrain.gearing.left.cartridge")])
    assert "left: {motors: [1], wheels: [lf, lb]}" in key
    last = apply(ROBOT, [Change("remove", "sensors[1]"), Change("remove", "sensors[0]")])
    assert last.endswith("sensors: []\n")
    with pytest.raises(PatchError, match="shares its line"):  # the first key of a block item
        apply(ROBOT, [Change("remove", "sensors[1].type")])


def test_a_key_removed_again_is_left_out_and_a_list_item_that_isnt_there_is_refused():
    # a box committed twice at once sends its removal twice: the second changes nothing
    offset = apply(ROBOT, [Change("set", "sensors[0].offset_in", 0.5)])
    assert apply(offset, [Change("remove", "sensors[0].offset_in")]) == ROBOT
    assert apply(offset, [Change("remove", "sensors[0].offset_in")] * 2) == ROBOT
    assert apply(ROBOT, [Change("remove", "body.notes.first")]) == ROBOT  # (nor what'd hold it)
    empty = ROBOT + "mechanisms:\n"
    assert apply(empty, [Change("remove", "mechanisms.lift")]) == empty
    # a list's item, or a key of one, that isn't there is a place whose items have moved
    with pytest.raises(PatchError, match=r"sensors\[2\] isn't in the file"):
        apply(ROBOT, [Change("remove", "sensors[2]")])
    with pytest.raises(PatchError, match=r"sensors\[2\]\.offset_in isn't in the file"):
        apply(ROBOT, [Change("remove", "sensors[2].offset_in")])
    with pytest.raises(PatchError, match="isn't in the file"):  # nor is a key renamed
        apply(ROBOT, [Change("rename", "body.notes", "words")])
    with pytest.raises(PatchError, match="isn't in the file"):  # nor a key of a number
        apply(ROBOT, [Change("remove", "body.mass_kg.x")])


STEPS = """\
steps:
  # back off the wall
  - {call: moveForward, args: {inches: -10}}   # 10 in
  - {turn_to_heading: 270, timeout: 800}
  # the long one
  - move_to_point: [14, 0]
    timeout: 1000
  - wait_until_done
functions: [a.hpp, b.hpp]   # headers
"""


def test_a_list_item_is_put_in_before_another_and_the_comments_above_it():
    # (the autonomous maker's steps, phase 13.2)
    assert diff(STEPS, apply(STEPS, [Change("insert", "steps[2]", {"wait": 100})])) == [
        "+  - wait: 100",  # above "# the long one", which stays with its step; in its style
    ]
    first = apply(STEPS, [Change("insert", "steps[0]", "wait_until_done")])
    assert first.startswith("steps:\n  - wait_until_done\n  # back off the wall\n")
    assert diff(STEPS, apply(STEPS, [Change("insert", "steps[4]", {"wait": 5})])) == [
        "+  - {wait: 5}",  # at the end
    ]
    flow = apply(STEPS, [Change("insert", "functions[1]", "x.hpp")])
    assert "functions: [a.hpp, x.hpp, b.hpp]   # headers\n" in flow
    made = apply("steps: []\n", [Change("insert", "steps[0]", {"wait": 5})])
    assert made == "steps:\n  - {wait: 5}\n"
    with pytest.raises(PatchError, match="past the end of its list"):
        apply(STEPS, [Change("insert", "steps[5]", {"wait": 5})])


def test_a_list_item_moves_with_its_comments():
    down = apply(STEPS, [Change("move", "steps[0]", 2)])
    assert down == STEPS.replace(
        "  # back off the wall\n  - {call: moveForward, args: {inches: -10}}   # 10 in\n", ""
    ).replace(
        "  - wait_until_done\n",
        "  # back off the wall\n  - {call: moveForward, args: {inches: -10}}   # 10 in\n"
        "  - wait_until_done\n",
    )
    assert apply(down, [Change("move", "steps[2]", 0)]) == STEPS  # and back
    block = apply(STEPS, [Change("move", "steps[2]", 0)])  # a block item, all its lines
    assert block.startswith(
        "steps:\n  # the long one\n  - move_to_point: [14, 0]\n    timeout: 1000\n"
    )
    flow = apply(STEPS, [Change("move", "functions[0]", 1)])
    assert "functions: [b.hpp, a.hpp]   # headers\n" in flow
    with pytest.raises(PatchError, match=r"can only move to a place in its list \(0 to 3\)"):
        apply(STEPS, [Change("move", "steps[0]", 4)])


PATH = """\
steps:
  - ramsete: [  # round the goal
      [24, 0],    # past the ladder
      # the corner, well
      # clear of the wall
      [48.0, 24],

      # (the old way: [40, 40])

      [48, 48]  # the goal
    ]   # the path's end
    timeout: 4000
"""


def points(text: str) -> list:
    return yaml.safe_load(text)["steps"][0]["ramsete"]


def test_a_point_moves_in_a_list_written_over_several_lines():
    """The comments about a point go with it (those just above it, the one after it on its line);
    the brackets, commas, line breaks and any other comment stay where they are."""
    down = apply(PATH, [Change("move", "steps[0].ramsete[0]", 1)])
    assert down == PATH.replace(
        "      [24, 0],    # past the ladder\n"
        "      # the corner, well\n      # clear of the wall\n      [48.0, 24],\n",
        "      # the corner, well\n      # clear of the wall\n      [48.0, 24],\n"
        "      [24, 0],    # past the ladder\n",
    )
    assert apply(down, [Change("move", "steps[0].ramsete[1]", 0)]) == PATH  # and back
    last = apply(PATH, [Change("move", "steps[0].ramsete[2]", 0)])
    assert (
        last
        == """\
steps:
  - ramsete: [  # round the goal
      [48, 48],  # the goal
      [24, 0],    # past the ladder

      # (the old way: [40, 40])

      # the corner, well
      # clear of the wall
      [48.0, 24]
    ]   # the path's end
    timeout: 4000
"""
    )
    assert points(last) == [[48, 48], [24, 0], [48.0, 24]]
    windows = PATH.replace("\n", "\r\n")
    assert apply(windows, [Change("move", "steps[0].ramsete[0]", 1)]) == down.replace("\n", "\r\n")


def test_a_point_moves_where_several_share_a_line():
    text = """\
steps:
  - ramsete: [[24, 0], [36, 12],  # the first two
              [48, 24],  # the turn
              [48, 48]]  # over
    timeout: 4000
"""
    # a line's comment, after several, isn't one's: it stays on the line
    swapped = apply(text, [Change("move", "steps[0].ramsete[0]", 1)])
    assert swapped == text.replace("[24, 0], [36, 12]", "[36, 12], [24, 0]")
    # one that comes to stand before something on its line is the last on it
    first = apply(text, [Change("move", "steps[0].ramsete[2]", 0)])
    assert (
        first
        == """\
steps:
  - ramsete: [[48, 24],  # the turn
              [24, 0],  # the first two
              [36, 12],
              [48, 48]]  # over
    timeout: 4000
"""
    )
    end = apply(text, [Change("move", "steps[0].ramsete[2]", 3)])
    assert (
        end
        == """\
steps:
  - ramsete: [[24, 0], [36, 12],  # the first two
              [48, 48],
              [48, 24]  # the turn
              ]  # over
    timeout: 4000
"""
    )
    assert points(end) == [[24, 0], [36, 12], [48, 48], [48, 24]]


def test_an_item_written_somewhere_else_isnt_moved():
    text = "a: &p [1, 2]\nsteps:\n  - ramsete: [[0, 0],\n      *p]\n"
    with pytest.raises(PatchError, match="move it in the text"):
        apply(text, [Change("move", "steps[0].ramsete[1]", 0)])


def test_a_key_is_renamed_where_it_is_written():
    renamed = apply(ROBOT, [Change("rename", "drivetrain.gearing.left", "port_side")])
    assert diff(ROBOT, renamed) == [
        "-    left: {motors: [1], cartridge: blue, wheels: [lf, lb]}",
        "+    port_side: {motors: [1], cartridge: blue, wheels: [lf, lb]}",
    ]
    with pytest.raises(PatchError, match="already a 'right'"):
        apply(ROBOT, [Change("rename", "drivetrain.gearing.left", "right")])


def test_a_paragraph_is_changed_as_it_is_written_and_removed_with_its_lines():
    """A block scalar (a scenario's `description: >`) ends where its last line does, not past
    its line breaks: a new value takes its style (a folded one's paragraph wrapped again), it
    goes with all its lines, and a key added after it goes after them."""
    s_curve = (ROOT / "examples" / "scenarios" / "s_curve.yaml").read_text(encoding="utf-8")
    words = (
        "Follow an S through four waypoints at the controllers' default speeds. Halfway "
        "through, another robot shoves ours sideways for 0.4 s."
    )
    changed = apply(s_curve, [Change("set", "description", words)])
    was = s_curve.splitlines()[5:9]  # its four lines
    assert diff(s_curve, changed) == [f"-{line}" for line in was] + [
        "+  Follow an S through four waypoints at the controllers' default speeds. Halfway",
        "+  through, another robot shoves ours sideways for 0.4 s.",
    ]
    assert yaml.safe_load(changed)["description"] == words + "\n"
    assert check_text(changed, "scenario").issues == []
    paragraphs = apply(s_curve, [Change("set", "description", "One.\nTwo.")])
    assert "description: >\n  One.\n\n  Two.\nrobot: " in paragraphs
    assert yaml.safe_load(paragraphs)["description"] == "One.\nTwo.\n"
    gone = apply(s_curve, [Change("remove", "description")])
    assert diff(s_curve, gone) == ["-description: >"] + [f"-{line}" for line in was]

    literal = "notes: |-  # kept\n  one\n  two\nname: x\n"
    kept = apply(literal, [Change("set", "notes", "a\n\nb")])
    assert kept == "notes: |-  # kept\n  a\n\n  b\nname: x\n"
    # an indentation indicator, or what a block can't say: one line, quoted as need be
    indicated = "notes: >2\n   one\nname: x\n"
    assert apply(indicated, [Change("set", "notes", "z")]) == "notes: z\nname: x\n"
    assert apply(literal, [Change("set", "notes", "\ttab")]) == 'notes: "\\ttab"\nname: x\n'
    # a key added after a block goes after its last line, in its mapping
    nested = "a:\n  b: >\n    x y\n\n  c: 1\nd: 2\n"
    after = apply(nested, [Change("set", "a.e", 3)])
    assert after == "a:\n  b: >\n    x y\n\n  c: 1\n  e: 3\nd: 2\n"
    last = "a:\n  b: >\n    x y\nd: 2\n"
    assert apply(last, [Change("set", "a.e", 3)]) == "a:\n  b: >\n    x y\n  e: 3\nd: 2\n"
    crlf = "notes: >\r\n  x\r\n  y\r\nname: x\r\n"
    assert apply(crlf, [Change("set", "notes", "z")]) == "notes: >\r\n  z\r\nname: x\r\n"


def test_what_cant_be_changed_says_why():
    anchored = ROBOT.replace("cg_in: [0, 0, 4]", "cg_in: &cg [0, 0, 4]") + "extra: *cg\n"
    with pytest.raises(PatchError, match="anchor"):
        apply(anchored, [Change("set", "body.cg_in", [1, 0, 4])])
    with pytest.raises(PatchError, match="isn't in the file"):
        apply(ROBOT, [Change("remove", "sensors[7]")])
    with pytest.raises(PatchError, match="isn't a list"):
        apply(ROBOT, [Change("add", "body.mass_kg", 1)])
    with pytest.raises(PatchError, match="doesn't read"):
        apply("body: [", [Change("set", "name", "x")])


def test_numbers_and_changes_go_together_and_line_endings_stay():
    both = apply(
        ROBOT, [Edit("sensors[0].pos_in", [8.625, 0]), Change("set", "sensors[0].noise", "harsh")]
    )
    assert diff(ROBOT, both) == [
        "-  - {type: distance, port: 3, pos_in: [8.5, 0], heading_deg: 0}  # front",
        "+  - {type: distance, port: 3, pos_in: [8.625, 0], heading_deg: 0, noise: harsh}  # front",
    ]
    crlf = ROBOT.replace("\n", "\r\n")
    changed = apply(
        crlf,
        [Change("add", "sensors", {"type": "gps", "port": 15}), Change("remove", "sensors[0]")],
    )
    assert "\n" not in changed.replace("\r\n", "")
    assert changed.endswith("# the IMU\r\n  - type: gps\r\n    port: 15\r\n")


def test_the_1239e_robot_keeps_its_comments_through_a_redesign():
    text = ROBOT_1239E.read_text(encoding="utf-8")
    changes = [
        Change("set", "name", "1239E, redesigned"),
        Change("set", "body.mass_kg", 7.25),
        Change("set", "drivetrain.gearing.left.cartridge", "green"),  # (a mapping on two lines)
        Change("set", "sensors[2].height_in", 3.5),  # (a line with a comment after it)
        Change("add", "sensors", {"type": "gps", "port": 12, "pos_in": [0, -4]}),
        Change("set", "mechanisms.hood", {"motors": [1], "cartridge": "green"}),
    ]
    changed = apply(text, changes)
    assert comments(changed) == comments(text)  # every comment, in order
    left = (
        '    left:  {motors: [-15, -14, -13], cartridge: %s, ratio: "36:48", wheels: [lf, lm, lb],'
    )
    front = "  - {type: distance, port: 2,  pos_in: [ 2.754921,  6.510890], heading_deg: 0,    "
    mass = next(line for line in text.splitlines() if line.startswith("  mass_kg:"))
    assert diff(text, changed) == [
        "-name: 1239E six-bar (CAD)",
        '+name: "1239E, redesigned"',
        f"-{mass}",
        "+  mass_kg: 7.25",
        "-" + left % "blue",
        "+" + left % "green",
        "+  hood: {motors: [1], cartridge: green}",
        f"-{front}height_in: 5.327048}}  # front",
        f"+{front}height_in: 3.5}}  # front",
        "+  - {type: gps, port: 12, pos_in: [0, -4]}",
    ]
    checked = check_text(changed, "robot")
    assert [i for i in checked.issues if i.severity == "error"] == []
    assert checked.config.sensors[-1].type == "gps" and "hood" in checked.config.mechanisms
