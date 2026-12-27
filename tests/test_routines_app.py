"""FBLib routines in the app (PLAN.md section 25): the maker opens a routine of a project's
auton file, checks and edits its C++ in place, saves the file, and makes, copies, mirrors and
deletes routines in it; the workspace lists them as the project's routes. On tests/
test_cpproutines.py's stand-in for FBLib, so no compiler is needed."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from tests.test_cpproutines import AUTON_FILE, newer, project, saved  # noqa: F401  (a fixture)
from tests.test_ui import TOKEN, authorized

pytest.importorskip("fastapi")

PATH = f"proj/{AUTON_FILE}"


@pytest.fixture
def client(project, monkeypatch, tmp_path):  # noqa: F811
    from fastapi.testclient import TestClient

    from vexsim.ui.server import create_app

    monkeypatch.setenv("VEXSIM_RUNS_DIR", str(tmp_path / "runs"))
    robot = tmp_path / "robot.yaml"
    robot.write_text(
        (
            pytest.importorskip("pathlib").Path(__file__).parent.parent
            / "examples"
            / "robots"
            / "traction_6m.yaml"
        ).read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    app = create_app(
        project.parent, token=TOKEN, port=8642, hosts={"testserver"}, origins={"http://testserver"}
    )
    with TestClient(app) as test_client:
        yield authorized(test_client)


def test_a_routine_opens_as_a_route_its_steps_from_its_statements(client):
    opened = client.get(
        "/api/route", params={"path": PATH, "routine": "Left side", "robot": "robot.yaml"}
    )
    assert opened.status_code == 200, opened.text
    data = opened.json()
    assert data["routine"] == "Left side" and "void leftSide()" in data["text"]
    check = data["check"]
    route = check["route"]
    assert route["routine"] == "robot::leftSide" and route["start"] == [57.0, 6.75, 90.0]
    assert route["start_written"] and route["library"] == "fblib"
    kinds = [s["kind"] for s in route["steps"]]
    assert kinds[:4] == ["moveToPoint", "turnToHeading", "call", "wait"] and "code" in kinds
    first = route["steps"][0]
    assert first["target"] == [35.0, 14.0] and first["options"] == {"forwards": False}
    assert first["comment"] == "Out to the first pin"
    coded = route["steps"][8]  # chassis.moveToPoint(BACK_X, 12.0f, 1000)
    # (its other number is there beside it, for its box)
    assert coded["target"] == [] and coded["code"] == {"target[0]": "BACK_X", "target[1]": "12"}
    assert (
        check["places"]["steps[0]"]["line"]
        == data["text"]
        .splitlines()
        .index("    chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false});")
        + 1
    )
    assert "start" in check["places"]
    motions = {m["name"]: m for m in check["api"]["motions"]}
    assert motions["moveToPoint"]["shape"] == "point" and motions["moveToPoint"]["kind"] == "move"
    fields = {f["key"]: f for f in motions["moveToPoint"]["fields"]}
    assert fields["maxSpeed"]["default"] == 127 and fields["lead"]["hidden"]
    assert check["api"]["pause"] and check["libraries"] == ["fblib"]
    names = {f["name"] for f in check["functions"]}
    assert {"openClaw", "lift", "hold"} <= names  # (as the routine's namespace calls them)
    assert check["preview"] is not None and check["track"] is not None


def test_an_fblib_with_a_drive_model_is_given_the_robots(client, project):  # noqa: F811
    """What its ChassisConfig takes, in C++, worked out from the run bar's robot
    (its examples/robots/traction_6m.yaml): for an FBLib whose planned motions drive with it."""

    def check(robot: str | None) -> dict:
        body = {"path": PATH, "routine": "Left side", "text": saved(project), "robot": robot}
        answer = client.post("/api/route/check", json=body)
        assert answer.status_code == 200, answer.text
        return answer.json()

    assert check("robot.yaml")["drive_cpp"] is None  # (this FBLib has none)
    newer(project)
    given = check("robot.yaml")
    assert given["api"]["drive_model"] and given["api"]["wait_turned"]
    number = r"\d+\.\d+f"
    names = ("kS", "kV", "kA", "kT", "maxVelocity", "maxAccel")
    fields = ", ".join(rf"\.{name} = {number}" for name in names)
    assert re.fullmatch(
        rf"\.maxLateralAccel = {number}, \.driveModel = {{{fields}}},", given["drive_cpp"]
    ), given["drive_cpp"]
    assert check(None)["drive_cpp"] is None  # (no robot to work it out from)
    # one too heavy for its drive has none either, and its routine opens all the same
    robot = project.parent / "robot.yaml"
    heavy = re.sub(r"mass_kg: [\d.]+", "mass_kg: 300", robot.read_text(encoding="utf-8"))
    (project.parent / "heavy.yaml").write_text(heavy, encoding="utf-8")
    opened = check("heavy.yaml")
    assert opened["drive_cpp"] is None and opened["preview"] and opened["route"]["steps"]


def test_a_target_written_as_code_changes_in_its_box(client, project):  # noqa: F811
    """Each part of it as the form has it (its location by the motion's name, as a number's is):
    an arc's, a wait's for a turn, and a path's points, which are one text."""
    newer(project)
    text = saved(project).replace("movePlannedArc(18.0f, 90.0f,", "movePlannedArc(18.0f, AROUND,")
    text = text.replace("waitUntilTurned(45.0f)", "waitUntilTurned(AROUND / 2)")
    text = text.replace("movePlanned({{-30.0f, 0.0f}, {-24.0f, 24.0f}, {-24.0f, 24.25f}},",
                        "movePlanned(CORNER,")  # fmt: skip
    body = {"path": PATH, "routine": "robot::gained", "text": text, "robot": None}
    steps = client.post("/api/route/check", json=body).json()["route"]["steps"]
    assert steps[1]["code"] == {"target[0]": "18", "target[1]": "AROUND"}
    assert steps[2]["code"] == {"target[0]": "AROUND / 2"}
    assert steps[3]["code"] == {"target": "CORNER"}

    def patch(location: str, value):
        edit = {"op": "set", "location": location, "value": value}
        return client.post("/api/route/patch", json={**body, "edits": [edit]})

    for location, value, line in (
        ("steps[1].movePlannedArc[1]", "AROUND * 2", "movePlannedArc(18.0f, AROUND * 2, 2000,"),
        ("steps[1].movePlannedArc[0]", 24, "movePlannedArc(24.0f, AROUND, 2000,"),
        ("steps[2].wait_until_turned", 45, "waitUntilTurned(45.0f);"),
        ("steps[3].movePlanned", "{{1.0f, 2.0f}}", "movePlanned({{1.0f, 2.0f}}, 4000, {},"),
    ):
        answer = patch(location, value)
        assert answer.status_code == 200 and line in answer.json()["text"], answer.text
    refused = patch("steps[3].movePlanned", 5)
    assert refused.status_code == 422 and "its points are a list" in refused.text


def test_a_routines_text_is_checked_and_patched_in_place(client, project):  # noqa: F811
    text = saved(project)
    patched = client.post(
        "/api/route/patch",
        json={
            "path": PATH, "routine": "Left side", "text": text,
            "edits": [{"op": "set", "location": "steps[0].maxSpeed", "value": 60}],
        },
    )  # fmt: skip
    assert patched.status_code == 200, patched.text
    after = patched.json()["text"]
    assert (
        "chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false, .maxSpeed = 60.0f});" in after
    )
    assert patched.json()["check"]["route"]["steps"][0]["options"]["maxSpeed"] == 60
    refused = client.post(
        "/api/route/patch",
        json={
            "path": PATH, "routine": "Left side", "text": text,
            "edits": [{"op": "set", "location": "steps[1].forwards", "value": False}],
        },
    )  # fmt: skip
    assert refused.status_code == 422 and "has no forwards" in refused.json()["detail"]
    checked = client.post(
        "/api/route/check",
        json={"path": PATH, "routine": "Left side", "text": after.replace("60.0f", "6")},
    )
    assert checked.status_code == 200
    assert checked.json()["route"]["steps"][0]["options"]["maxSpeed"] == 6
    # saved, in the file's own line endings
    version = client.get("/api/route", params={"path": PATH, "routine": "Left side"}).json()[
        "version"
    ]
    put = client.put("/api/config", json={"path": PATH, "text": after, "version": version})
    assert put.status_code == 200, put.text
    assert saved(project) == after


def test_new_copied_mirrored_and_deleted_routines_go_in_the_auton_file(client, project):  # noqa: F811
    made = client.post(
        "/api/routes/new", json={"project": "proj", "name": "Right side", "start": [57, 6.75, 0]}
    )
    assert made.status_code == 200, made.text
    assert made.json() == {"path": PATH, "routine": "Right side", "note": None}
    text = saved(project)
    assert 'FBLIB_AUTON("Right side", rightSide);' in text
    assert "chassis.setPose({57.0f, 6.75f, vexToStdRad(90.0f)});" in text
    copied = client.post("/api/routines/duplicate", json={"path": PATH, "routine": "Right side"})
    assert copied.status_code == 200, copied.text
    assert copied.json()["routine"] == "Right side (copy)"
    assert 'FBLIB_AUTON("Right side (copy)", rightSideCopy);' in saved(project)
    mirrored = client.post(
        "/api/routes/mirror",
        json={"path": PATH, "routine": "Left side", "text": saved(project), "axis": "x"},
    )
    assert mirrored.status_code == 200, mirrored.text
    assert mirrored.json()["routine"] == "Left side (mirrored)"
    assert "chassis.setPose({-57.0f, 6.75f, vexToStdRad(270.0f)});" in saved(project)
    unsaved = client.post(
        "/api/routes/mirror",
        json={"path": PATH, "routine": "Left side", "text": "changed", "axis": "x"},
    )
    assert unsaved.status_code == 422 and "save" in unsaved.json()["detail"]
    gone = client.post("/api/routines/delete", json={"path": PATH, "routine": "Right side (copy)"})
    assert gone.status_code == 200 and "rightSideCopy" not in saved(project)
    elsewhere = client.post("/api/routines/delete", json={"path": PATH, "routine": "Left side"})
    assert elsewhere.status_code == 422 and "src/main.cpp" in elsewhere.json()["detail"]


def test_the_workspace_lists_a_projects_routines_as_its_routes(client):
    items = client.get("/api/workspace").json()["items"]
    routes = [(i["name"], i["path"], i.get("routine")) for i in items if i["kind"] == "route"]
    assert routes == [("Left side", PATH, "Left side"), ("robot::spare", PATH, "robot::spare")]
    listed = client.get("/api/routines", params={"project": "proj"}).json()
    assert [(r["name"], r["display"], r["registered"]) for r in listed["routines"]] == [
        ("robot::leftSide", "Left side", True), ("robot::spare", "robot::spare", False),
    ]  # fmt: skip


def test_a_start_a_function_it_calls_sets_is_sent_as_its_start_not_its_own(client, project):  # noqa: F811
    """The editor draws the routine from where the function it calls first puts the robot,
    and says where that is set: the start isn't the routine's own to change."""
    from tests.test_cpproutines import with_helper_start

    with_helper_start(project)
    opened = client.get(
        "/api/route", params={"path": PATH, "routine": "Right side", "robot": "robot.yaml"}
    )
    assert opened.status_code == 200, opened.text
    route = opened.json()["check"]["route"]
    assert route["start"] == [-57.0, 6.75, 270.0] and route["start_from"] == "startRight"
    assert not route["start_written"] and "start" not in opened.json()["check"]["places"]
    refused = client.post(
        "/api/route/patch",
        json={
            "path": PATH, "routine": "Right side", "text": saved(project),
            "edits": [{"op": "set", "location": "start[0]", "value": -50}],
        },
    )  # fmt: skip
    assert refused.status_code == 422 and "set in startRight()" in refused.json()["detail"]
    left = client.get("/api/route", params={"path": PATH, "routine": "Left side"}).json()
    assert left["check"]["route"]["start_from"] is None  # (its own setPose)


def test_an_older_fblibs_routines_are_listed_saying_what_they_need(client, project):  # noqa: F811
    """A project whose FBLib can't run a routine by its name (the team's six-bar program on
    FBLib's main, which has 1239E's auton.hpp too): its routines are listed, each saying
    what it needs, so the maker doesn't run them; the run bar runs the header's."""
    from tests.test_cpproutines import OLDER_FBLIB, with_team_header

    with_team_header(project, runs_by_name=False)
    items = client.get("/api/workspace").json()["items"]
    routes = [(i["name"], i["problem"]) for i in items if i["kind"] == "route"]
    assert routes == [("Left side", OLDER_FBLIB), ("robot::spare", OLDER_FBLIB)]
    listed = client.get("/api/routines", params={"project": "proj"}).json()
    assert listed["header"] == "include/custom/auton.hpp"
    assert [r["name"] for r in listed["routines"]] == ["robot::leftSide", "robot::spare"]


OLD_ROUTE = """\
version: 1
name: Two pins
library: fblib
robot: ../../robot.yaml
start: [57, 6.75, 90]
functions: [include/robot/mechanisms.hpp]
steps:
  - {move_to_point: [35, 14], timeout: 2000, forwards: false, max_speed: 60}
  - {wait: 300}
"""


def test_an_fblib_route_from_before_is_converted_into_a_routine(client, project):  # noqa: F811
    """The maker's Convert…: what vexsim route convert would write, written nowhere; then
    written, and the routine it made opens. The route's file stays."""
    old = "proj/routes/two.yaml"
    (project / "routes").mkdir(exist_ok=True)
    (project / "routes" / "two.yaml").write_text(OLD_ROUTE)
    before = saved(project)
    check = client.get("/api/route", params={"path": old}).json()["check"]
    assert check["convertible"] and check["route"] is None
    planned = client.get("/api/routes/convert", params={"path": old})
    assert planned.status_code == 200, planned.text
    plan = planned.json()
    assert (plan["path"], plan["routine"], plan["function"]) == (PATH, "Two pins", "twoPins")
    assert (plan["file"]["path"], plan["file"]["state"]) == (AUTON_FILE, "changed")
    assert '+FBLIB_AUTON("Two pins", twoPins);' in plan["file"]["diff"]
    assert plan["notes"][-1].startswith("routes/two.yaml is left as it was")
    assert (plan["robot"], plan["field"]) == ("robot.yaml", None)  # (what the route ran with)
    assert saved(project) == before  # nothing's written yet
    done = client.post("/api/routes/convert", json={"path": old})
    assert done.status_code == 200 and done.json() == plan
    text = saved(project)
    call = "chassis.moveToPoint(35.0f, 14.0f, 2000, {.forwards = false, .maxSpeed = 60.0f});"
    assert call in text
    opened = client.get("/api/route", params={"path": PATH, "routine": "Two pins"}).json()
    assert opened["check"]["route"]["routine"] == "robot::twoPins"
    assert not opened["check"]["convertible"] and (project / "routes" / "two.yaml").is_file()
    # again: the project has a routine of that name now
    again = client.get("/api/routes/convert", params={"path": old})
    assert again.status_code == 422 and "already has a" in again.json()["detail"]


def test_what_cant_be_converted_says_why_and_writes_nothing(client, project):  # noqa: F811
    """A route with a step that doesn't read, one of LemLib's, a file that isn't a route, and an
    auton file that's read-only: each refused, by the workspace's names for the files."""
    (project / "routes").mkdir(exist_ok=True)
    texts = {
        "bad": OLD_ROUTE + "  - {move_to_point: [1], timeout: 2000}\n",
        "lemlib": OLD_ROUTE.replace("library: fblib\n", "").split("steps:")[0] + "steps: []\n",
        "good": OLD_ROUTE,
    }
    for name, text in texts.items():
        (project / "routes" / f"{name}.yaml").write_text(text)
    before = saved(project)

    def refused(path: str) -> str:
        answers = [
            client.get("/api/routes/convert", params={"path": path}),
            client.post("/api/routes/convert", json={"path": path}),
        ]
        assert [a.status_code for a in answers] == [422, 422]
        assert answers[0].json() == answers[1].json()
        return answers[0].json()["detail"]

    assert refused("proj/routes/bad.yaml").startswith(
        "proj/routes/bad.yaml has errors: steps[2].move_to_point: must be [x, y]"
    )
    assert "proj/routes/lemlib.yaml" in refused("proj/routes/lemlib.yaml")
    assert "isn't in a PROS project's routes/ folder" in refused("robot.yaml")
    assert "outside the workspace" in refused("../two.yaml")
    auton = project / AUTON_FILE
    auton.chmod(0o444)
    try:
        locked = client.post("/api/routes/convert", json={"path": "proj/routes/good.yaml"})
    finally:
        auton.chmod(0o644)
    assert locked.status_code == 422
    assert locked.json()["detail"] == f"can't write {AUTON_FILE}: read-only. Nothing was changed"
    assert saved(project) == before


def test_an_fblib_route_from_before_is_listed_saying_to_convert_it(client, project):  # noqa: F811
    """A route that still says library: fblib is listed with its project's routines, as a
    route that doesn't read, which says to convert it; and in the run bar's list too."""
    from vexsim.app.routes import CONVERT

    (project / "routes").mkdir(exist_ok=True)
    (project / "routes" / "old.yaml").write_text(
        "version: 1\nname: Old\nlibrary: fblib\nstart: [0, 0, 0]\nsteps: []\n"
    )
    items = client.get("/api/workspace").json()["items"]
    old = [i for i in items if i["path"] == "proj/routes/old.yaml"]
    assert [(i["kind"], i["problem"]) for i in old] == [("route", f"library: {CONVERT}")]
    listed = client.get("/api/routines", params={"project": "proj"}).json()
    assert [(r["path"], r["problem"]) for r in listed["routes"]] == [
        ("proj/routes/old.yaml", f"library: {CONVERT}")
    ]


def test_an_edit_reads_a_config_again_only_once_it_changes(
    client,
    project,  # noqa: F811
    monkeypatch,
):
    """The maker checks every edit against the run's robot and field, and a field takes most of a
    second to read: they're read once, and again when they change on disk."""
    from vexsim.config import loader

    field = project.parent / "field.yaml"
    field.write_text("version: 1\nname: Small\nsize_in: [96, 96]\nelements: []\n", encoding="utf-8")
    text = saved(project)
    body = {"path": PATH, "routine": "Left side", "robot": "robot.yaml", "field": "field.yaml"}

    def take_out(text: str) -> dict:
        edits = [{"op": "remove", "location": "steps[0]"}]
        answer = client.post("/api/route/patch", json={**body, "text": text, "edits": edits})
        assert answer.status_code == 200, answer.text
        return answer.json()

    first = take_out(text)
    read = []
    load = loader.load_yaml_file
    monkeypatch.setattr(loader, "load_yaml_file", lambda path: read.append(path) or load(path))
    second = take_out(first["text"])
    assert read == []
    assert len(second["check"]["route"]["steps"]) == len(first["check"]["route"]["steps"]) - 1
    assert second["check"]["preview"]["field"]["size"] == [96, 96]
    field.write_text(field.read_text(encoding="utf-8").replace("[96, 96]", "[120, 120]"), "utf-8")
    third = take_out(second["text"])
    assert [Path(p).name for p in read] == ["field.yaml"]
    assert third["check"]["preview"]["field"]["size"] == [120, 120]
