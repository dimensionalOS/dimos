# Python package boundaries

The repository is a uv workspace. Its members each have a folder below `packages/`.
Twenty-one are public: core, agents, arms, astar, contracts, control, drone, hardware,
imitation, manipulation, mapping, models, navigation, orchestration, perception, robots,
simulation, teleop, unitree, visualization and web. The twenty-second is the application,
`packages/app/`, which is private. The root holds no Python code.
A file belongs to the package whose folder holds it, and a package requires what its
`pyproject.toml` names. The boundary test reads both and applies the rules below.

## The rules

1. The five layers are core, contracts, capabilities, robots and application. A package
   imports only from layers below it. Inside the capability layer it imports only what the
   table allows.
2. A blueprint, demo, CLI command or test that combines packages lives in the highest package
   it imports.
3. A contract that two packages need belongs to `dimos-contracts`. Examples include Spec
   protocols, value types, constants, base classes without heavy imports and pure helpers
   for core messages. Core knows no other package, so it takes such a file only when its
   own code imports it.
4. Code for one robot lives in that robot's package.
5. Packages plug into core through one generated file each, in a folder all packages share:
   `dimos/registry/<package>.py`. It lists the package's blueprints, modules and commands,
   and the modules of other packages that it imports as an option. Core lists the folder. Core never imports a package by name. A command is a file in the
   package's `subcommands/` folder. Packages from outside the repository keep the
   `dimos.blueprints` entry points.
6. `@skill` is part of core, so any package can offer skills without the agent. The general
   skill containers in `dimos/agents/skills/` stay in `dimos-agents` and use the capabilities
   they wrap as optional siblings.
7. The split changes no import path. A folder moves into its package as it is, and a file
   that `dimos-contracts` takes over by rule 3 keeps its path. The package folder a file sits in says who
   owns it, so many `dimos/` folders hold files of two packages. A file that rule 2 or 4
   sends to another package usually gets a path below its new owner.
8. Extras exist only for an optional third-party backend of one package, such as `dds`, `webrtc` or `pgo`.
9. A package may use an optional sibling without declaring it. Examples include the viewer and the packages
   of a heavier blueprint. The import is lazy, or the module is on the package's optional list.
   When the sibling is missing, the error names the package to install.
10. Once a package is published, a file leaves it only upward, to a package that requires
    it, or under a new path. pip deletes a file that moves down to a dependency or sideways.
    So what core and `dimos-contracts` should own is settled before a package's first
    release, and so is the cut between two packages.
11. One folder per package. `packages/<package>/` holds `python/` (the Python project),
    `crates/` (one folder per Rust crate, named after the crate), `msgs/` (message
    definitions, `<lcm package>/<Type>.lcm`), one folder per isolated Python project
    (a folder of any other name with its own `pyproject.toml`, such as `lerobot/`), `native_cpp/` (core's header-only C++ SDK for
    native modules) and `docs/`. Each exists only when the package
    needs it. Nothing else sits there. A crate folder may hold crates of its own: a PyO3
    crate in `py/`, vendored crates in `vendor/`. `crates/` may also hold a `README.md` and
    the `.nix` files that its crates share, with their `flake.lock`. The crates of every package
    are one cargo workspace: the root `Cargo.toml` lists them, and
    `packages/dimos-core/crates/default.nix` builds them. A crate that needs nix inputs beyond the
    shared ones pins them in a `flake.nix` and `flake.lock` of its own folder.
12. The name says who can install a package. The folder name is the distribution name. A name
    that starts with `dimos-` is published to PyPI. Any other name is private. Today that is
    `app`.
13. New code goes into role folders below the package's own folder (`dimos/<name>/`):
    `modules/` for modules, `blueprints/` for blueprints, `protocols/` for Spec protocols,
    `subcommands/` for CLI commands, `msgs/` for the classes generated from the package's
    `.lcm` files. Existing code stays where it is and is on a list of exceptions that only
    shrinks.
14. Generated code is not committed. The message classes are written when a package is built
    or installed.

The [layout check](/packages/app/python/dimos/codebase_checks/test_package_layout.py) enforces rules 11 and 12
for everything below `packages/`. The [role folder check](#role-folders) enforces rule 13
for every file that is added.

## A package folder

```
packages/dimos-<name>/
    docs/
    crates/<crate name>/
    <project>/                          an isolated Python project (IsolatedPythonModule), own pyproject.toml
    native_cpp/                         C++ native-module SDK (core only)
    msgs/<lcm package>/<Type>.lcm
    python/
        pyproject.toml
        dimos/<name>/
            modules/
            blueprints/
            protocols/
            subcommands/
            msgs/                       generated, not committed
```

`python/` cannot hold the role folders directly. The two levels `dimos/<name>/` are the import
path. An older package keeps the root it has today, such as `dimos/robot/unitree/` for
`dimos-unitree`. Its role folders go below that root.

`docs/` holds the pages about the package. The docs site lays it over the root `docs/`, so
a page is on the site at its path below this folder. See
[Writing Docs](/docs/development/writing_docs.md).

## Role folders

New code goes below a folder named after what it defines (rule 13). The
[role folder check](/packages/app/python/dimos/codebase_checks/test_role_folders.py) fails a file that defines
one of these anywhere else. Run it with
`uv run pytest packages/app/python/dimos/codebase_checks/test_role_folders.py`.

| What a file defines | Folder | What counts |
|---|---|---|
| A module | `modules/` | a `Module` subclass, as the generator of [the registry](#the-registry) finds it |
| A blueprint | `blueprints/` | a blueprint at module level, as the generator finds it |
| A Spec protocol | `protocols/` | a class with `Spec` among its bases |
| A CLI command | `subcommands/` | the file is the command, see [CLI commands](#cli-commands) |

The folder can be anywhere on the path of the file. A package uses the folders directly
below its own folder, such as `dimos/mapping/modules/`. A package with parts of its own may
keep them per part, as the arms do with `dimos/robot/manipulators/xarm/blueprints/`.

A file with the name of a role folder, such as `blueprints.py`, hides a folder of that name
next to it. Python imports the file, so nothing below the folder can be imported, and the
check fails a file there. Next to such a file the role folder sits one folder up: a new
blueprint of `dimos/teleop/webxr/` goes in `dimos/teleop/blueprints/webxr/`. A role folder
never sits directly below `dimos/`, which no package owns. So in `dimos/memory/` the
existing `blueprints.py` has to move into `dimos/memory/blueprints/` first.

- Helpers, algorithms and types have no role folder. They sit wherever the package wants.
- A test sits next to the code it tests. A module class or a Spec protocol in a test file
  does not count. A test file is `test_*.py`, `*_test.py` or `conftest.py`. A blueprint at
  module level of a test file does count, because the generator lists it.
- A module class in a test helper or below `dimos/core/`, where the framework classes are,
  does not count. The generator does not list it.
- `msgs/` holds generated classes, so the check has nothing to read there.

Files that are older than the rule stay where they are. The
[list of exceptions](/packages/app/python/dimos/codebase_checks/role_folders_exceptions.txt) names each one by
its path as imported, such as `dimos/mapping/costmapper.py`. The list is exact both ways,
so it only shrinks:

- A file that breaks the rule and is not on the list fails. Move what it defines into the
  role folder. Do not add a line.
- A line whose file no longer breaks the rule fails. Remove the line when the file moves
  into its role folder, is deleted or loses its last module.
- A renamed file fails until its line has the new name.

Moving an existing file into its role folder changes its import path. Nothing requires
that move.

## The packages

| Package | Owns, of today's `dimos/` | Requires, besides core | Main weight |
|---|---|---|---|
| `dimos-core` | `core`, `protocol`, `msgs`, `messages`, `types`, `utils`, `spec`, `memory`, `porcelain`, `cli`, `hosted`, `__init__.py`, `constants.py`, `robot/assets`, the blueprint registry, the files in the folders of other packages that its own code imports, such as `@skill` and the detection types | nothing | Open3D 1.1 GB, OpenCV 0.2 GB |
| `dimos-contracts` | the Spec protocols, value types and helpers that packages share (rule 3), in the folders `agents`, `hardware`, `mapping`, `navigation`, `perception` and `visualization` | None | |
| `dimos-visualization` | `visualization`, including the Rerun bridge, its websocket server, the URDF loader | None | rerun-sdk, dimos-viewer |
| `dimos-mapping` | `mapping` | None | numba |
| `dimos-navigation` | `navigation` | mapping, astar | gtsam (backend `pgo`) |
| `dimos-astar` | the C++ A* search of `navigation/go2/replanning_a_star/` and its stub. No Python file | nothing, not even core | the only compiled wheel |
| `dimos-control` | `control` without the IK tasks, the teleop coordinator and the policy of the G1 | None | pinocchio |
| `dimos-web` | `web`, with the built relay, SDK and cockpit | None | aioquic, uvloop |
| `dimos-hardware` | `hardware` | None | vendor SDKs from outside PyPI |
| `dimos-perception` | `perception` without the model-backed detectors | None | |
| `dimos-models` | `models`, `perception/detection/detectors`, `memory/semantic_search.py` | None | torch, transformers |
| `dimos-orchestration` | `orchestration`: the `Orchestrator` module and the engine that runs a workflow file | None | cel-expr-python |
| `dimos-simulation` | `simulation` without the Habitat blueprints, the worlds of the Go2 and the M20 and the connection of the G1, `robot/assets/mjcf.py` | control, mapping | mujoco |
| `dimos-manipulation` | `manipulation`, the IK tasks and the teleop coordinator of `control`, `robot/urdf_manager_point_clearing.py`, `robot/roboplan_body_filter.py` | control, perception, mapping | drake, roboplan, viser, pink |
| `dimos-agents` | `agents`, `stream` | web | langchain, openai, faster-whisper (extra `whisper`) |
| `dimos-teleop` | `teleop` | control | fastapi, pygame |
| `dimos-imitation` | `imitation` | control, manipulation | h5py |
| `dimos-unitree` | `robot/unitree`, the policy of the G1 in `control`, the world of the Go2 and the connection of the G1 in `simulation` | control, hardware, mapping, navigation with its extra `pgo`, perception, simulation | Unitree SDKs |
| `dimos-drone` | `robot/drone` | web | pymavlink |
| `dimos-arms` | `robot/manipulators`, `robot/raw_robot_bridge.py` | control, manipulation | xArm, Piper and CAN SDKs |
| `dimos-robots` | the rest of `robot/` without the FlowBase keyboard blueprint, the two simulations of the M20 in `simulation` | arms, control, hardware, mapping, navigation, orchestration, simulation | |
| `app`, private | `cloud`, `evals`, `experimental`, `e2e_tests`, `codebase_checks`, `message_codegen`, the gateway, the blueprints and demos that join packages, such as the five `habitat-*` blueprints in `simulation` and `coordinator-flowbase-keyboard-teleop` in `robot/flowbase` | everything | |

The table names folders. For a single file, the package folder that holds it decides.
Mapping owns `dimos/mapping`, and `packages/dimos-contracts/python/dimos/mapping/models.py`
is a file of `dimos-contracts`. `--files` of the [check](#checking-changes) lists the files
of a package. The top-level `dimos/__init__.py` belongs to core.

Most packages also require `dimos-contracts`. The table leaves that out.

The application is never published. Its blueprints come with a checkout or the AppImage, and
`dimos run` does not know them where only published packages are installed. A page that tells
users to run such a blueprint should say so next to the command.

## What a robot package requires

A robot package requires what its driver and its default blueprints need. So
`pip install dimos-unitree` gives a robot that connects and a blueprint that runs. The
packages of a heavier blueprint are optional (rule 9), and there is no extra for them
(rule 8). Such a blueprint names the package to install, one at a time:

```
blueprint unitree-go2-agentic needs dimos-agents: pip install dimos-agents
```

| Package | Default blueprints | Optional packages |
|---|---|---|
| `dimos-drone` | `drone-basic` | agents, mapping, models |
| `dimos-unitree` | `unitree-go2-basic`, `unitree-go2`, `unitree-g1` (with the DDS extra) | agents, imitation, manipulation, models, orchestration, teleop, visualization, web |
| `dimos-arms` | every `coordinator-*` and `*-planner-coordinator` blueprint | agents, hardware, imitation, simulation, teleop, visualization |
| `dimos-robots` | `alfred-nav`, `m20`, `r1pro-coordinator` | visualization |

- The viewer is optional for every package. With `--viewer none` the default blueprints load
  without it. A blueprint that only shows the robot, such as `go2-nav-viewer`, does not start
  without a viewer.
- `unitree-go2` needs the extra `pgo` of navigation. Its mapper imports gtsam when it starts,
  also with loop closure off.
- `unitree-g1` with `--simulation` needs the extra `onnx` of `dimos-unitree` and
  `dimos-manipulation`: the simulated robot runs the whole-body policy and the coordinator
  of the arm teleoperation. The package check loads it with that install.
- `dimos-drone` requires `dimos-web`, although none of its files imports it: `drone-basic` has
  core start the web dashboard.
- A driver file imports an optional package inside the function that needs it. At the top of
  the file, the import would make the whole driver optional.
- Blueprints that need different packages go in different files, because a file is imported as
  a whole. The keyboard blueprints of the xArm are in `keyboard_teleop.py`, so those in
  `teleop.py` run without `dimos-teleop`. The simulated xArm is in files of its own too.
- The [package check](#what-a-pip-user-gets) installs each robot package alone and imports
  every module of it. A blueprint file that does not import there has to be in
  `optional_modules.txt` with the module it misses, and the smoke test of the package loads
  the default blueprints by name. When a default blueprint fails there, make the import
  lazy or require the package.

## Checking changes

Run the check and inspect the files and outstanding imports of a package with

```bash
uv run pytest packages/app/python/dimos/codebase_checks/test_package_boundaries.py
uv run python -m dimos.codebase_checks.package_boundaries mapping
uv run python -m dimos.codebase_checks.package_boundaries mapping --files
uv run python -m dimos.codebase_checks.package_boundaries mapping --shared
```

The check reads the Python files under `packages/*/python/dimos/` and
`packages/app/python/experimental/gateway/` that git does not ignore.
It counts runtime imports, including imports inside functions, and skips imports
guarded by `TYPE_CHECKING`. A package can
import any sibling it requires directly or transitively. The check takes that from the
`dependencies` of each `pyproject.toml`. Only an optional import (rule 9)
may cross a boundary beyond that, and each needs a line with the file and the imported module
in the [whitelist](/packages/app/python/dimos/codebase_checks/package_boundaries_whitelist.txt).
Remove the line when its last matching import disappears. An import that is not optional gets
no line. Fix it in one of these ways:

- The file belongs to a package above both (rules 2 and 4). Give it to that package.
- The file does two things. Split it.
- It needs only a contract. Give it a Spec of its own with the methods it calls, such as
  the [battery Spec](/packages/dimos-teleop/python/dimos/teleop/protocols/battery_spec.py) of teleop, or give the contract
  to `dimos-contracts` (rule 3).

`--shared` lists the modules that other packages import, and from how many files. It shows
what `dimos-contracts` may have to own (rule 3):

```
dimos.control.tasks.operator_hold_task.operator_hold_spec (imports only core): app 1, dimos-agents 1 as an option
```

`dimos-contracts` takes such a module when its user then needs nothing else from the owner.
The agent's navigation skill needs only `NavigationInterfaceSpec` from navigation, so
`dimos-contracts` owns that Spec. The skill that asks for the operator hold also needs the
status and the routes of the hold, so the Spec above stays in control. Settle this before
the first release of the owner. After it, a file can no longer go down (rule 10).

A capability does not import a robot, not even as an option. The robot passes or publishes
what the capability needs. The Go2 publishes the calibration of its camera, and the skill that
follows a person reads it from that stream.

The root holds no code. Before the packages, the code sat in `dimos/` and
`experimental/gateway/` of the root. A pull request from then adds its files there without a
conflict, and nothing reads them. Such a file fails the check. Move it below
`packages/<package>/python/`.

To import an optional sibling, put the import inside the function that needs it and wrap it
in `name_missing_package()` from `dimos.core.packages`. When the sibling is not installed,
the error names it:

```python skip
with name_missing_package("an SVG of a PointCloud2"):
    from dimos.mapping.pointclouds.occupancy import height_cost_occupancy
```

```
MissingPackageError: an SVG of a PointCloud2 needs dimos-mapping: pip install dimos-mapping
```

In a checkout the command in the message is `uv sync --package dimos-mapping --inexact`.
Outside the folder of the checkout it also has `--project` with the path of the checkout.
A plain `uv sync` installs every package, so a package is missing there only after a sync
of one package.

Core holds no list of the packages. It takes the name from `optional_imports` in
[the registry](#the-registry) file of the package that imports. Run the generator after
adding an optional import, or the error stays a plain `ModuleNotFoundError`.

Import the sibling before a library that comes with it, such as torch with `dimos-models`.
Otherwise the missing library fails first, and the error does not name the package. At the
top of a file, `# isort: split` between the two keeps ruff from sorting them.

## The workspace

The root `pyproject.toml` lists the members, `packages/*/python`. Its own project,
`workspace`, is never built and holds no code. It requires the application, so `uv sync`
installs the complete system. The root also holds the dev groups, the `[tool.uv]` resolver
settings and the tool configuration.

The group `gateway` is not for development. It is the environment of the copy of dimos that
dimOS Desktop keeps for the [gateway](/packages/app/docs/usage/gateway.md#running-it-yourself):
`dimos-core`, `dimos-web` and the libraries that the gateway imports. A test builds it and
imports the gateway there.

The application, `packages/app/`, requires every package. It carries the classifier
`Private :: Do Not Upload`, and the `dimos` project on PyPI stays at its last release.

- uv installs every member in editable mode, except `dimos-astar`. Run `uv sync` after
  pulling a change that adds a member.
- `dimos-astar` is installed as a wheel, because it is compiled: `uv sync` builds the
  extension and puts it into the environment, not into the source folder. It builds again
  when the C++ file, its stub, the `setup.py` or the `pyproject.toml` of the package changes.
  The build needs a C++ compiler.
- A checkout from before the packages still has a `dimos/` folder in the root, with what git
  ignores there: a built extension, `__pycache__`. Nothing reads it. Core leaves the folder
  out of the `dimos` namespace, and you can delete it. Delete `dimos.egg-info` and `build/`
  in the root too. They are from the time when the root was a package, and with the first
  a Python that starts in the root still finds a distribution called `dimos`.
- `uv sync` installs every package, also `dimos-visualization` and `dimos-models`, which no
  other package requires (rule 9). For less, sync one package:
  `uv sync --package dimos-unitree`. That environment has no viewer, so a robot runs
  headless and Rerun opens no port, and no PyTorch, which is 7 GB with its CUDA libraries on
  Linux x86_64. The Nix packages `go2` and `sim` are made this way. The Nix package `dimos`
  holds every package but those two.
- The application has six extras, each a real choice: `cpu` and `cuda` for the build of ONNX
  Runtime, `dds` and `scene` for libraries that lack a wheel on some platform, `spot` for
  the SDK of the Spot, and `yolo`, whose licence is AGPL-3.0. Add one with
  `uv sync --package app --extra cuda --inexact`. The root has no extras.
- `onnxruntime` and `onnxruntime-gpu` install the same files, and every sync installs the
  first. Add `cuda` with the command above, after the plain sync, so that the files of the
  GPU build are the ones left. A later plain `uv sync` removes the GPU build and those
  files with it. Then `import onnxruntime` fails until the command of the extra runs again,
  or until `uv sync --reinstall-package onnxruntime` puts the CPU build back.
- Every member has the same version, and a member that requires another pins it exactly, as
  in `dimos-core==0.1.0`. A test checks both, and
  [`bin/set-version`](/bin/set-version) writes both. The root has no version of its own.
- Only the root `pyproject.toml` configures pytest, mypy, ruff and coverage.
- An optional backend of a package is an extra of it, such as `dimos-core[dds]`. A module
  that does not import without one is listed in `optional_modules.txt` next to the
  `pyproject.toml`, with the module it misses.
- In a checkout, the application requires most of these backends, so `uv sync` installs
  them. Others, such as the one that tunes the relocalization, come with
  `uv sync --package dimos-mapping --extra tune --inexact`.
- A member declares what its own files import. deptry checks each tree against the
  `pyproject.toml` of its own project:

```bash
uv run deptry packages/dimos-core/python/dimos --config packages/dimos-core/python/pyproject.toml
```

## What a pip user gets

The workspace installs every member in editable mode, and `[tool.uv]` in the root repairs
the metadata of other projects. A user gets wheels that pip resolves, with none of that.
[`bin/check-packages`](/bin/check-packages) checks those wheels for every public package,
the folders `packages/dimos-*/`. The `packages` job of CI runs it on each pull request. A
[release](/docs/development/releasing.md) runs it too and publishes the files it built.

```bash
bin/check-packages /tmp/dimos-packages
```

The folder has to be new or empty. It receives the sdists, the wheels and
`wheel-files.json`, the files of each wheel. The script needs `uv` and the network. Once
pip has the downloads in its cache, it takes about half a minute per package.

The installed code gets none of your dimos settings: no environment variable but `HOME`
and `PATH`, an empty config folder and a bus of its own. A dimos that runs on the same
machine does not disturb it.

1. It builds each package with `uv build --no-sources`: the sdist, the wheel from the sdist
   and the wheel from the tree. Both wheels must list the same files. No sdist holds a
   `node_modules` folder, the recordings that tests replay, or more than 40 MB unpacked. No
   wheel holds a pointer of Git LFS in place of a file. The wheel of `dimos-robots` holds
   the meshes of the M20, so fetch them first:
   `git lfs pull --include="packages/*/python/**" --exclude=""`. The AppImage build fetches
   the meshes itself.
2. No path is in two wheels. No wheel holds a test file, a second `__init__.py`, a `.lcm`
   file, a crate or a docs page. The wheel of `dimos-core` holds the class of every message
   definition.
3. It installs each wheel with pip into a fresh virtual environment outside the checkout.
   Sibling packages come from the built wheels, even when PyPI has the same version.
   Everything else comes from PyPI. `pip check` must pass.
4. It imports every module of the wheel, each in a process of its own. A module may fail
   only when `optional_modules.txt` lists it with the module it misses, such as
   `dimos.protocol.pubsub.impl.ddspubsub cyclonedds`. A listed module that imports fails
   the check too, so the list stays true. A library that only the system has, as `gi`
   often is, counts as missing.
5. No install holds a model library, a robot SDK or a build of ONNX Runtime, and only the
   one of `dimos-visualization` holds the viewer. `onnxruntime` and `onnxruntime-gpu` install
   the same files, so a package offers what needs one as an extra, such as
   `dimos-agents[whisper]`.
6. It runs the smoke test of the package with the Python of that environment. The test is
   the file `smoke.py` next to the `pyproject.toml`, such as
   [`packages/dimos-core/python/smoke.py`](/packages/dimos-core/python/smoke.py). Every
   public package has one. A package can have a second one for an install that its README
   names with more than the package, such as `smoke_g1_simulation.py` of `dimos-unitree`.
   `MORE_SMOKE_TESTS` in the script names the file and what pip adds for it.
7. With `--previous <wheel-files.json>` it compares the wheels with those of the last
   release (rule 10). A file that left a wheel may only sit in a wheel that requires its
   old owner on every platform and without an extra. The job takes the lists from the
   assets of the last release.

When step 4 fails, the module imports something that the package does not declare. Declare
the library in the `pyproject.toml` of the package, or import it inside the function that
needs it, or add the module to `optional_modules.txt`. When the error is a missing data
file, add its file type to `include` of the wheel target.

The smoke test of core replays a recording twice and stops a run that takes longer than
5 minutes. Each recording it makes must hold messages of every stream.

The wheel of `dimos-web` holds the relay, a Deno program in `web/` at the repository root,
with the built cockpit and SDK. Its build hook,
[`packages/dimos-web/python/hatch_build.py`](/packages/dimos-web/python/hatch_build.py),
copies them and refuses to build without the two bundles. Build them first with
`(cd web && deno task -r build)`, as the job does. An editable install gets no copy and uses
`web/` of the checkout. The smoke test starts the relay of the wheel and fetches the cockpit
from it.

## The tests of one package

The `package-tests` job of CI runs the tests of each public package in an environment that
holds only the package, what it requires and the test tools. A test that needs another
package fails there, also when no import shows it. The job runs once for every folder
`packages/dimos-*/` that holds a test. `dimos-astar` holds none: the tests of
`dimos-navigation` run the extension.

To do the same for core, in an environment of its own:

```bash
alone=/tmp/dimos-core-alone
UV_PROJECT_ENVIRONMENT=$alone uv sync --frozen --package dimos-core
uv export --frozen --only-group test-tools --no-emit-workspace --no-hashes | uv pip install --python $alone -r -
UV_PROJECT_ENVIRONMENT=$alone uv run --no-sync pytest packages/dimos-core/python --numprocesses=auto --no-cov
```

Without `UV_PROJECT_ENVIRONMENT` the sync removes every other package from your `.venv`.

- The test tools are the root group `test-tools`: pytest, its plug-ins and what the root
  `conftest.py` imports. `uv sync --package` does not see a group of the root, so the second
  command installs them from the lock. The root `conftest.py` imports only core and these
  tools.
- What only the tests of one package need is in the `tests` group of that package. `tests`
  is a default group of the workspace, so the sync includes it. Core's group holds its
  extras that have wheels on every platform.
- A test of a backend that is not installed there skips, as for `cyclonedds` and ROS.
- pytest runs from the repository root, so the root `pyproject.toml` and `conftest.py`
  apply, with the markers of the default suite. `--no-sync` keeps `uv run` from installing
  the whole workspace.
- The job has the dataset download limit of the `tests` job. A test that needs a large
  dataset fails in both.
- A test cannot import a package that is not installed. It can still read a file of
  another package by its path. To find those, run the commands in a spare clone and delete
  the folders of the other packages there.

## Tests

A test belongs to the highest package it needs (rule 2). The check reads the imports of
test files too. It cannot see a blueprint started by name, a pickle that names a class or a
fixture from the `conftest.py` of another package. The
[`package-tests` job](#the-tests-of-one-package) fails such a test.

- A test of core starts modules and blueprints of core. `memory-module` is a registered
  module of core that runs without settings, and `replay` is a blueprint of core.
- A test of core may read the recording of a robot by name with `get_data`. It turns the raw
  frames into core messages itself and does not import the types of the robot.
- A test that checks a file of core together with another package keeps the path of that
  file as imported. It sits in the folder of the package that owns it, such as
  `packages/app/python/dimos/memory/cli/test_render_store.py`.
- A test of code that needs an optional sibling (rule 9) stays with that code and skips where
  the sibling is not installed. Skip above the first import that needs it, and name the
  registry file of the sibling. That file is there exactly when the package is:
  `pytest.importorskip("dimos.registry.simulation", reason="dimos-simulation is not installed")`.
  When only some tests of a file need the sibling, skip in those tests and import it there.
  A test of the arms that goes over several blueprints loads each by its name with
  `registered_blueprint()` of `dimos/robot/manipulators/_blueprint_test_helpers.py`, which skips
  the ones that need more.
- A test that goes over every registered blueprint belongs to the application, such as
  `dimos.robot.test_all_blueprints`. A test that starts a blueprint by name belongs to the
  package of that blueprint or to one above it.
- A demo or a test that joins packages can keep its path as imported too, such as
  `packages/app/python/dimos/mapping/osm/demo_osm.py` of the application.
- A test that only needs some robot or some arm does not import a real one. Manipulation
  plans for the arm of `plain_arm_config()` in `dimos/manipulation/_manipulation_test_helpers.py`,
  and control calibrates the robots of `dimos/control/calibration/_toy_arm.py`. A test of what
  a real arm deploys belongs to the arms.
- A test that runs an agent on a recorded conversation uses `agent_runner()` of
  `dimos/agents/_agent_test_helpers.py`, as the Unitree skills do. The recording sits in a
  `fixtures/` folder next to the test. Check the result of the tool and not only the last
  answer, which is recorded and stays the same when the tool fails.
- The test of a file that core owns inside the folder of another package sits next to it in
  core, such as `packages/dimos-core/python/dimos/agents/test_annotation.py`.
- A `conftest.py` serves the tests below its folder in the same package. A fixture for
  tests of several packages lives in the root `conftest.py`, or in a support module that
  the root `conftest.py` loads, such as [`dimos/cli/run_test_support.py`](/packages/dimos-core/python/dimos/cli/run_test_support.py).
- A support file for tests has `_test_` in its name, such as `_control_test_helpers.py`. The
  registry leaves such a file out. A test may import the support file of a package that its
  own package requires, as the arms do with control's.

## The registry

Each package lists its blueprints, modules and CLI commands in a generated file,
`dimos/registry/<name>.py`, named after the package without `dimos-`, such as `mapping.py`
or `app.py`. The generator gives every name to the package whose folder holds its file.
Run it after adding or renaming a blueprint, a module or a command file, and after adding
an optional import:

```bash
uv run pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py
```

- Read the registry from `dimos.robot.all_blueprints`. It lists the folder and merges the
  files of the packages that are installed.
- A name belongs to one package. The generator fails when two packages define the same one.
- A blueprint can import a package that is not installed (rule 9). Loading it then fails
  with the package to install, such as
  `blueprint unitree-go2-agentic needs dimos-agents: pip install dimos-agents`.
- `optional_imports` of the file holds each module that the package imports from a package
  it does not require, with the name of that package. The error above takes the name from
  there. The imports of tests are left out.
- All packages of an install have one version. The merge stops when an installed package
  has another version than `dimos-core`. It asks every package with a registry file and
  what such a package pins to its own version, which is how it finds `dimos-astar`.

## CLI commands

A package keeps its commands in a folder called `subcommands/`, one file per command.

| File | Command |
|---|---|
| `dimos/mapping/subcommands/map.py` | `dimos map` |
| `dimos/agents/subcommands/agent_send.py` | `dimos agent-send` |
| `dimos/robot/unitree/subcommands/hardware/g1.py` | `dimos hardware g1` |
| `dimos/robot/unitree/subcommands/map/global_.py` | `dimos map global` |

To add a command, add the file and run the generator. It lists the file in `all_commands`
of the package's registry file. No other file changes.

- The file name is the command name, with `_` for `-`. A name that is a Python keyword
  gets a trailing `_`: `global_.py` is the command `global`.
- The file defines `main`, a command function, or `app`, a Typer app. An `app` with one
  command and no callback is that command, as in Typer itself. Use it when the command
  needs settings such as `allow_extra_args`, and pass them to `@app.command(...)`.
- The file is wiring. It imports the code of the command and exposes it. Code that is more
  than that sits elsewhere in the package.
- A folder nests the command below a group that exists. `hardware/g1.py` goes below the
  `hardware` group of core, and `map/global_.py` below the `map` group of mapping.
- If a group already has a command or subgroup with that name, the CLI keeps it and
  prints a warning naming the skipped plugin.
- A folder cannot sit next to a file of the same name, such as `map.py` and `map/`.
  Python finds the file first. So a package adds the commands below its own group in the
  group's file. A folder is for the group of another package.
- Every `.py` file in the folder is a command, apart from `test_*.py` and `conftest.py`.
- A command that fails to import stays in `dimos --help`. It prints the import error when
  it is called.

`dimos/cli/dimos.py` registers the commands of core and nothing else. A
[test](/packages/dimos-core/python/dimos/cli/test_plugins.py) holds the list.

## Finding the code

The code sits in one `dimos/` folder per package, `packages/<package>/python/dimos/`, so no
code may assume where that folder is.

- The repository root is `DIMOS_PROJECT_ROOT` from `dimos.constants`. Do not compute it from
  the `__file__` of the package or from `Path(__file__).parents[N]`. A path that stays inside
  the file's own package is fine.
- Crates, message definitions and docs sit next to the Python project, not in it. A
  Python file that reaches one of them names it from `DIMOS_PROJECT_ROOT`, never by a path
  relative to itself.
- A file of the `dimos` package can be in any folder of `dimos.__path__`. Look in each.
- A check that walks the tree takes its files from
  [`dimos/codebase_checks/sources.py`](/packages/app/python/dimos/codebase_checks/sources.py). Whitelists and
  messages name a file by its path as imported, such as `dimos/core/module.py`. That path
  does not change when the file moves to another package folder.
- The scripts in `bin/` cannot import dimOS. Each repeats the list of folders from that file.
