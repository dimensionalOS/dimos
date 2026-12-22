# Testing

Start with the [official installer](/docs/installation/index.md) in developer mode to provision system, Python, test, and lint dependencies.

`uv run` syncs the project deps + `tests` group on demand, so the default test suite needs no upfront install: `uv run pytest --numprocesses=auto` (xdist parallelizes across cores).

Before the first run:

- `bin/fetch-test-data` downloads the datasets the code references. Tests otherwise download lazily, and a slow link trips the 600 s per-test timeout.
- `uv run playwright install chromium firefox` for the browser tests.
- If tests get killed for lack of memory, pass a smaller `--numprocesses` than `auto`, which starts one worker per core regardless of RAM.

Self-hosted tests need the heavy optional extras (large datasets, perception models, simulation, hardware SDKs, …). Sync them explicitly before running:

```bash
uv sync --all-groups              # all dependency groups (tests-self-hosted, lint, …)
uv sync --group tests-self-hosted # just what CI installs on the self-hosted runner
```

## Types of tests

In general, there are different types of tests based on what their goal is:

| Type | Description | Mocking | Speed |
|------|-------------|---------|-------|
| Unit | Test a small individual piece of code | All external systems | Very fast |
| Integration | Test the integration between multiple units of code | Most external systems | Some fast, some slow |
| Functional | Test a particular desired functionality | Some external systems | Some fast, some slow |
| End-to-end | Test the entire system as a whole from the perspective of the user | None | Very slow |

The distinction between unit, integration, and functional tests is often debated and rarely productive.

Rather than waste time on classifying tests, it's better to separate tests by how they are used:

| Test Group | When to run | Typical usage |
|------------|-------------|---------------|
| **default** | after each code change | often run with filesystem watchers so tests rerun whenever a file is saved |
| **self-hosted** | every once in a while to make sure you haven't broken anything | maybe every commit, but definitely before publishing a PR |
| **e2e** | once a day on `main` (the `e2e` workflow), or by hand on a branch | the whole stack: DimSim navigation, the cockpit and the web SDK in real browsers |

The purpose of running tests in a loop is to get immediate feedback. The faster the loop, the easier it is to identify a problem since the source is the tiny bit of code you changed.

Self-hosted tests are marked with `@pytest.mark.self_hosted` (they need large datasets, ROS, CUDA, or other heavy deps); the default suite is everything else.

## Usage

### Default suite

```bash
./bin/pytest-fast
```

This is the same as:

```bash
pytest --numprocesses=auto
```

The default `addopts` in `pyproject.toml` includes a `-m` filter that excludes `self_hosted`, so plain `pytest` runs only the default suite; `--numprocesses=auto` parallelizes across cores via pytest-xdist.

### Self-hosted tests

```bash
./bin/pytest-slow
```

(Shortcut for `pytest -m 'not self_hosted_large'`: runs the default suite *and* self-hosted tests, excluding only `self_hosted_large`.)

Before running tests it calls `bin/build-test-natives`, which builds any missing native test dependencies. It uses `cargo`, `npm` and `nix` when they are installed, and warns about the ones that are missing.

The installer does not set up three packages that these tests need. Without `cmake` and `libsqlite3-dev` the native test builds fail, and without `ffmpeg` Firefox cannot decode the test video:

```sh skip
sudo apt-get install -y cmake libsqlite3-dev ffmpeg
```

This includes slow agent and MCP-style integration tests in addition to slower transport and module tests. If one of those paths is broken, a failure can take close to a minute to surface because the harness waits for the agent flow to finish before timing out.

When writing or debugging a specific self-hosted test, override `-m` yourself to run it:

```bash
pytest -m self_hosted packages/dimos-core/python/dimos/path/to/test_something.py
```

## Testing on a fresh Ubuntu install

Installation CI runs `scripts/test-install.sh` in fresh Ubuntu 22.04/24.04/26.04 containers on x86_64 and ARM64. On a pull request, library mode builds and installs a wheel from the PR's source distribution. Developer mode installs the checkout. Both render the Go2 graph without an audio server. To check the latest published PyPI package, run the **Test installation script** workflow manually. See [local installation checks](#test-a-checkout-locally).

## Configuration

Run `uv run pytest` from the repository root to collect every folder listed in `testpaths` in the root `pyproject.toml`. From a subdirectory, the same command collects tests under the current directory.

No other `pyproject.toml` of the [planned package workspace](/docs/development/packages.md) gets a `[tool.pytest.ini_options]` table. A package with its own table becomes the rootdir and hides the tests of its siblings.

Shared fixtures and collection hooks live in the `conftest.py` at the repository root. They apply to every collected test. It also loads [`dimos/cli/run_test_support.py`](/packages/dimos-core/python/dimos/cli/run_test_support.py), which holds the stand-ins for tests of the run command.

The root run skips a folder with its own `pyproject.toml`, such as the projects below `native/python/`. Those have their own environment and their own pytest run. The workspace members are the exception. A member is the `python/` folder of a package, `packages/<package>/python/`, and the root run collects it. A Python project inside a crate, such as `packages/<package>/crates/<crate>/py/`, is not a member and is skipped.

## Writing tests

Test files live next to the code they test. If you have `packages/dimos-core/python/dimos/core/pubsub.py`, its tests go in `test_pubsub.py` next to it.

When writing tests you probably want to limit the run to whatever tests you're writing:

```bash
pytest -sv packages/dimos-core/python/dimos/core/test_my_code.py
```

### Fixtures

Pytest fixtures are very useful for making sure test failures don't affect other tests.

Whenever you have something that needs to be cleaned up when the test is over (disconnect, close, delete temp files, etc.), you should use a fixture.

Simple example code:

```python
import pytest

class RobotArm:
    def __init__(self, device: str) -> None:
        self.device = device
        self._position = (0.0, 0.0, 0.0)

    def connect(self) -> None:
        return None

    def disconnect(self) -> None:
        return None

    def move_to(self, x: float, y: float, z: float) -> None:
        self._position = (x, y, z)

    @property
    def position(self) -> tuple[float, float, float]:
        return self._position

@pytest.fixture
def arm():
    arm = RobotArm(device="/dev/ttyUSB0")
    arm.connect()
    yield arm
    arm.disconnect()

def test_arm_moves_to_position(arm):
    arm.move_to(x=0.5, y=0.3, z=0.1)
    assert arm.position == (0.5, 0.3, 0.1)
```

The `yield` is key: everything before it is setup, everything after is teardown. The teardown runs even if the test fails, so you never leak resources between tests.

### Mocking

It's easier to use the `mocker` fixture instead of `unittest.mock`. It automatically undoes all patches when the test ends, so you don't need `with` blocks.

Patching a method:

```python
def test_uses_cached_position(mocker):
    mocker.patch("dimos.hardware.RobotArm.get_position", return_value=(0.0, 0.0, 0.0))
    arm = RobotArm()
    assert arm.get_position() == (0.0, 0.0, 0.0)
```

There are other useful things in `mocker`, like `mocker.MagicMock()` for creating fake objects.

## Useful pytest options

| Option | Description |
|--------|-------------|
| `-s` | Show stdout/stderr output |
| `-v` | More verbose test names |
| `-x` | Stop on first failure |
| `-k foo` | Only run tests matching `foo` |
| `--lf` | Rerun only the tests that failed last time |
| `--pdb` | Drop into the debugger when a test fails |
| `--tb=short` | Shorter tracebacks |
| `--durations=0` | Measure the speed of each test |

## Manual demos

Keep automated checks in collected `test_*.py` files with meaningful assertions.
Use standalone `demo_*.py` scripts for maintained examples that need human interaction,
and document their direct invocation. Do not use pytest as a manual script runner.

## Markers

We have a few markers in use now.

* `self_hosted`: used to mark tests that need the self-hosted runner (large datasets, ROS, CUDA, heavy deps).
* `self_hosted_large`: the end-to-end tests (DimSim, the rest of `packages/app/python/dimos/e2e_tests/`) and other tests that need the large self-hosted runner.
* `web_browser`: the Playwright tests of the cockpit and the web SDK in `packages/app/python/dimos/e2e_tests/` (see [Development](/packages/dimos-web/docs/web/development.md#tests)).

`self_hosted_large` and `web_browser` tests do not run on pull requests. The `e2e` workflow runs them once a day on `main`; start it by hand on a branch (`workflow_dispatch`) to check a change before merging. Every test module under `packages/app/python/dimos/e2e_tests/` must carry one of the two markers; `packages/app/python/dimos/codebase_checks/test_e2e_tests_marked.py` enforces that.

## Test a checkout locally

From the repository, run either mode in a fresh temporary directory:

```sh skip
INSTALL_TEST_ROOT="$(mktemp -d)" bash scripts/test-install.sh library
INSTALL_TEST_ROOT="$(mktemp -d)" bash scripts/test-install.sh dev
```

Library mode tests this checkout's installer against the published package. Developer mode clones the current commit (commit local changes first to include them). Logs are saved in `logs/install.log` under each temporary directory.

These checks disable GPU access and skip replay and sysctl changes. The temporary directory isolates the project and Python environment; apt or Homebrew packages are installed on the host. Use a disposable Ubuntu container for isolation. On macOS, these commands test Homebrew setup. On Arch, they require manually installed system dependencies because the test helper disables Nix.

The independently packaged robots and simulators live under `packages/` and import as
`packages.m20`, `packages.sim2`, and their sibling namespaces. The root uv workspace
installs them with the `tests` group. The root pytest configuration collects both
`dimos/` and `packages/`; their shared process-isolation fixtures live in `conftest.py`.
