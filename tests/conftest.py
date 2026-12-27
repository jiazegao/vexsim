"""Shared test data, plus fixtures for the C++ bridge tests (test_bridge.py, test_lemlib.py).

The C++ tests compile with g++. Without a compiler they are skipped, unless
VEXSIM_REQUIRE_CXX is set (as in CI), which turns the skip into a failure.
"""

import copy
import os
from contextlib import contextmanager
from pathlib import Path

import pytest

from vexsim.app.yamledit import Change, apply
from vexsim.bridge.build import BuildError, build_project, find_toolchain
from vexsim.config import load_robot
from vexsim.config.yaml_io import load_yaml_file

ROOT = Path(__file__).resolve().parent.parent
EXAMPLE_ROBOT = ROOT / "examples" / "robots" / "full_omni_6m.yaml"
EXAMPLE_FIELD = ROOT / "examples" / "fields" / "v5rc_empty.yaml"

_EXAMPLE_DATA = load_yaml_file(EXAMPLE_ROBOT)

# A practice field with generic game elements: a barrier at the center, two goals, and six balls
# that slide (pieces). The examples had it as examples/fields/practice_elements.yaml until 12/10
# (PLAN.md, 31.7); the game's fields have no pieces, so the tests that need some write this.
PRACTICE_FIELD = """\
# A practice field with generic game elements: two goals, a barrier, and balls.
# Not any season's real layout.
version: 1
name: Practice field with game elements
size_in: [144, 144]
elements:
  - {type: obstacle, name: barrier, shape: rect, pos_in: [0, 0], size_in: [48, 3]}
  - {type: obstacle, name: red goal, shape: circle, pos_in: [-48, 48], diameter_in: 10,
     color: "#d33f49"}
  - {type: obstacle, name: blue goal, shape: circle, pos_in: [48, -48], diameter_in: 10,
     color: "#2a78d6"}
  - {type: piece, name: ball 1, pos_in: [-24, 24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 2, pos_in: [24, -24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 3, pos_in: [24, 24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 4, pos_in: [-24, -24], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 5, pos_in: [0, 36], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
  - {type: piece, name: ball 6, pos_in: [0, -36], diameter_in: 7, mass_kg: 0.25, color: "#eda100"}
"""


def practice_field(path: Path) -> Path:
    """PRACTICE_FIELD written to ``path`` (a file, or a folder to write practice_elements.yaml
    in); the file."""
    path = Path(path)
    if path.is_dir():
        path = path / "practice_elements.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(PRACTICE_FIELD, encoding="utf-8", newline="\n")
    return path


# 1239E's distance sensors where its code's notes had them until 2026-12-26: by port, the place
# and the height (in). (The back corners' two haven't changed.)
NOTED_SENSORS = {
    2: ([2.754921, 6.500079], 3.327301),
    21: ([-5.374094, -4.756890], 3.025004),
    3: ([0.289449, 6.759719], 2.077872),
    5: ([0.289449, -6.759720], 2.077872),
}


def drawn_six_bar(folder: Path) -> Path:
    """1239E's six-bar as its CAD and its code's notes have it, written to ``folder`` with its
    file's comments: that file holds what has been measured on the robot since. For the tests
    whose numbers rest on that robot, and the calibrations that start from one nobody has done.
    Its distance sensors are where the file has them, as they are in its program."""
    file = ROOT / "examples" / "robots" / "1239e_six_bar_cad.yaml"
    drawn = {
        "body.mass_kg": 6.2,
        **{f"drivetrain.wheels[{k}].diameter_in": 2.75 for k in range(6)},
        "sensors[0].scale_error": -0.015714,  # its IMU
        "overrides": {"sensor.distance.beam": "cone"},
    }
    text = apply(
        file.read_text(encoding="utf-8"), [Change("set", at, value) for at, value in drawn.items()]
    )
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / file.name
    path.write_text(text, encoding="utf-8", newline="\n")
    return path


def as_drawn(config):
    """A six-bar robot (the skills one, or the match one) as ``drawn_six_bar`` has it, and with
    its distance sensors where the notes had them (NOTED_SENSORS)."""
    robot = config.model_dump(mode="json", exclude_unset=True)
    robot["body"]["mass_kg"] = 6.2
    for wheel in robot["drivetrain"]["wheels"]:
        wheel["diameter_in"] = 2.75
    for sensor in robot["sensors"]:
        if sensor["type"] == "imu":
            sensor["scale_error"] = -0.015714
        if sensor["port"] in NOTED_SENSORS:
            sensor["pos_in"], sensor["height_in"] = NOTED_SENSORS[sensor["port"]]
    robot["overrides"] = {"sensor.distance.beam": "cone"}
    return load_robot(robot)


def on_four_wheels(config):
    """A robot without its middle wheels: on its corner wheels alone. With omni ones nothing in
    its middle holds it as it turns, so it turns about a point near its heavier axle, and slides."""
    robot = config.model_dump(mode="json", exclude_unset=True)
    drivetrain = robot["drivetrain"]
    drivetrain["wheels"] = [w for w in drivetrain["wheels"] if abs(w["pos_in"][0]) > 1]
    corners = {w["name"] for w in drivetrain["wheels"]}
    assert len(corners) == 4 < len(config.drivetrain.wheels)
    for group in drivetrain["gearing"].values():
        group["wheels"] = [name for name in group["wheels"] if name in corners]
    return load_robot(robot)


@pytest.fixture
def practice(tmp_path) -> Path:
    """The practice field (PRACTICE_FIELD), as a file of the test's own."""
    return practice_field(tmp_path / "practice_elements.yaml")


@pytest.fixture
def workspace_on_its_own_drive(monkeypatch):
    """The app's workspace as on a drive of its own on Windows: from there no path leads to a file
    outside it (os.path.relpath raises)."""
    from vexsim.app.workspace import Workspace

    relative = Workspace.relative

    def on_its_own_drive(self, path):  # as ntpath.relpath does for a path on another drive
        found = Path(path).resolve()
        if found != self.root and self.root not in found.parents:
            raise ValueError(f"path is on mount {found}, start on mount {self.root}")
        return relative(self, path)

    monkeypatch.setattr(Workspace, "relative", on_its_own_drive)


@pytest.fixture
def robot_data():
    """A fresh, mutable copy of the example robot as plain data."""
    return copy.deepcopy(_EXAMPLE_DATA)


@pytest.fixture(autouse=True, scope="session")
def _user_dir(tmp_path_factory):
    """vexsim's folder for this user (the preferences the app's server reads and saves,
    vexsim.app.preferences) is one of the tests' own: no test reads or writes the real one."""
    patch = pytest.MonkeyPatch()
    patch.setenv("VEXSIM_USER_DIR", str(tmp_path_factory.mktemp("user")))
    yield
    patch.undo()


@contextmanager
def using_cache(path: Path):
    old = os.environ.get("VEXSIM_CACHE_DIR")
    os.environ["VEXSIM_CACHE_DIR"] = str(path)
    try:
        yield
    finally:
        if old is None:
            del os.environ["VEXSIM_CACHE_DIR"]
        else:
            os.environ["VEXSIM_CACHE_DIR"] = old


@pytest.fixture(scope="session")
def cache_dir(tmp_path_factory):
    """One build cache for the session, so vexsim's runtime and LemLib compile once."""
    try:
        toolchain = find_toolchain()
        problems = toolchain.problems()
        if problems:
            raise BuildError("; ".join(problems))
    except BuildError as exc:
        if os.environ.get("VEXSIM_REQUIRE_CXX"):
            raise
        pytest.skip(f"no usable C++ compiler: {exc}")
    return tmp_path_factory.mktemp("vexsim-build-cache")


@pytest.fixture(scope="session")
def in_cache(cache_dir):
    """in_cache() -> a context manager that points vexsim at the session's build cache."""
    return lambda: using_cache(cache_dir)


@pytest.fixture(scope="session")
def build(cache_dir):
    """build(project, **kwargs) -> BuildResult, in the session's cache."""

    def _build(project: Path, **kwargs):
        with using_cache(cache_dir):
            return build_project(project, **kwargs)

    return _build


@pytest.fixture(scope="session")
def lemlib_build(build):
    """build(project) for projects that use LemLib (fetched and compiled on first use);
    skips when LemLib can't be downloaded, unless VEXSIM_REQUIRE_CXX is set."""

    def _build(project: Path):
        try:
            return build(project)
        except BuildError as exc:
            if "couldn't get LemLib" in str(exc) and not os.environ.get("VEXSIM_REQUIRE_CXX"):
                pytest.skip(str(exc))
            raise

    return _build


# --- what the server sends, checked (phase 15.6) ------------------------------------------------
#
# Every answer a test gets from the app's server is checked against the model its endpoint is
# said to answer with (vexsim.ui.protocol.RESPONSES), whatever the test itself looks at: an
# endpoint that sends what its model doesn't have, or leaves out what it does, fails the test
# that called it. The server doesn't check as it runs.

_ADAPTERS: dict[int, object] = {}
_ANSWERED: set[tuple[str, str]] = set()  # the endpoints whose answers some test has had checked


def _endpoint(app, method: str, path: str):
    """The app's route that takes a request (its path as declared, the path's values), or
    None: the page and its files, an address nothing answers."""
    from starlette.routing import Match

    scope = {"type": "websocket" if method == "WS" else "http", "path": path, "method": method}
    for route in app.router.routes:
        if not hasattr(route, "endpoint"):
            continue  # the page's files
        match, child = route.matches(scope)
        if match is Match.FULL:
            return route.path, child.get("path_params", {})
    return None


def check_answer(app, method: str, path: str, status: int, body: bytes | str, kind: str) -> None:
    """Fail the test if what an endpoint of the vexsim server answered isn't what
    protocol.RESPONSES says it answers with. ``kind``: the answer's content type."""
    import json

    from pydantic import TypeAdapter, ValidationError

    from vexsim.ui import protocol

    if getattr(getattr(app, "state", None), "server", None) is None:
        return  # not vexsim's server
    found = _endpoint(app, method.upper(), path)
    if found is None:
        return
    route, params = found
    where = f"{method.upper()} {route}"
    if (method.upper(), route) not in protocol.RESPONSES:
        pytest.fail(f"protocol.RESPONSES doesn't say what {where} answers with")
    if method != "WS" and not 200 <= status < 300:
        if "json" in kind:  # an answer that says no says why: a detail, or a RunProblem
            said = json.loads(body)
            if not isinstance(said, dict) or not ("detail" in said or "error" in said):
                pytest.fail(f"{where} said no ({status}) without saying why: {said!r}")
        return
    model = protocol.response_model(method, route, params)
    _ANSWERED.add((method.upper(), route))
    if model is None:
        return
    adapter = _ADAPTERS.get(id(model))
    if adapter is None:
        adapter = _ADAPTERS[id(model)] = TypeAdapter(model)
    try:
        adapter.validate_json(body)
    except ValidationError as exc:
        name = getattr(model, "__name__", str(model))
        pytest.fail(f"{where} answered with what isn't its model ({name}):\n{exc}")


@pytest.fixture(autouse=True, scope="session")
def _answers_checked():
    """Check every answer the tests get from the app's server (see ``check_answer``)."""
    try:
        from starlette.testclient import TestClient, WebSocketTestSession
    except ImportError:  # the app's server isn't installed: its tests skip
        yield
        return
    patch = pytest.MonkeyPatch()
    request, receive = TestClient.request, WebSocketTestSession.receive

    def checked_request(self, method, url, *args, **kwargs):
        response = request(self, method, url, *args, **kwargs)
        kind = response.headers.get("content-type", "")
        path = response.request.url.path
        check_answer(self.app, method, path, response.status_code, response.content, kind)
        return response

    def checked_receive(self):
        message = receive(self)
        if message.get("type") == "websocket.send" and message.get("text") is not None:
            check_answer(self.app, "WS", self.scope["path"], 200, message["text"], "json")
        return message

    patch.setattr(TestClient, "request", checked_request)
    patch.setattr(WebSocketTestSession, "receive", checked_receive)
    yield
    patch.undo()


def pytest_sessionfinish(session, exitstatus):
    """With VEXSIM_REQUIRE_ANSWERS set (CI's run of every test): fail if there's an endpoint
    no test got an answer from, so none goes unchecked. (A page holds /api/presence open and
    is sent nothing, so that one has nothing to check.)"""
    if not os.environ.get("VEXSIM_REQUIRE_ANSWERS") or exitstatus != 0:
        return
    from vexsim.ui import protocol

    missed = sorted(set(protocol.RESPONSES) - _ANSWERED - {("WS", "/api/presence")})
    if missed:
        reporter = session.config.pluginmanager.get_plugin("terminalreporter")
        lines = ["no test got an answer from these endpoints (protocol.RESPONSES):"]
        lines += [f"  {method} {path}" for method, path in missed]
        for line in lines:
            if reporter is not None:
                reporter.write_line(line, red=True)
            else:
                print(line)
        session.exitstatus = 1
