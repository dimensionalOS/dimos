# Copyright 2025-2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import ast
from collections import defaultdict
from collections.abc import Generator, Iterator
import difflib
import keyword
import os
from pathlib import Path
import re
import subprocess

import pytest

from dimos.codebase_checks import sources
from dimos.codebase_checks.import_paths import module_name as imported_name
from dimos.codebase_checks.package_boundaries import owners, package_imports, requirements
from dimos.core.packages import REGISTRY
from dimos.robot import all_blueprints as merged
from dimos.robot.get_all_blueprints import class_name_to_registry_key

# The blueprints, the modules and the commands of one package, each by its name.
Registry = tuple[dict[str, str], dict[str, str], dict[str, str]]
REGISTRY_FOLDER = REGISTRY.rpartition(".")[2]
# A package keeps its CLI commands in a folder of this name, one file per command.
COMMANDS_FOLDER = "subcommands"
# A string that names a module, or something in it: "dimos.models.embedding.clip:CLIPModel".
NAMED_MODULE = re.compile(r"dimos(\.\w+)+")

IGNORED_FILES: set[str] = {
    "dimos/robot/all_blueprints.py",
    "dimos/robot/get_all_blueprints.py",
    "dimos/robot/test_all_blueprints.py",
    "dimos/robot/test_all_blueprints_generation.py",
    "dimos/core/blueprints.py",
    "dimos/core/test_blueprints.py",
}
# Terminal builder methods that mark a top-level blueprint expression. "blueprint"
# is included so a bare single-module `X.blueprint(...)` (no transports/remappings
# override needed) is still discovered as a runnable blueprint.
BLUEPRINT_METHODS = {
    "blueprint",
    "transports",
    "global_config",
    "remappings",
    "requirements",
    "configurators",
}
# These blueprint attributes are supplied by module __getattr__ on lookup.
_LAZY_BLUEPRINT_EXPORTS = {"dimos.memory.blueprints": ("replay",)}

_EXCLUDED_MODULE_NAMES = {
    "AgentModule",
    "BaseAgent",
    "Module",
    "ModuleBase",
    "StreamModule",
    "ConnectionModule",
    "DamiaoConnection",
    "FeetechConnection",
    "SimWorld",
    "CollectionModule",  # Requires profile-owned ports; compose with collect(profile=...).
}


def test_all_blueprints_is_current() -> None:
    roots = sources.dimos_dirs()
    folders = [root / REGISTRY_FOLDER for root in roots]
    registries = _scan_for_blueprints(roots)
    files = {_package(root): _registry_file(root) for root in roots}
    python_files = sources.python_files()
    # Every package with Python code has the file, also one that lists nothing. Code asks
    # for the file to see whether the package is here.
    for module, package in owners(python_files).items():
        if not module.startswith(f"{REGISTRY}."):
            registries.setdefault(files[package], ({}, {}, {}))
    optional = {
        files[package]: imports for package, imports in _optional_imports(python_files).items()
    }
    generated = {
        path: _generate_registry_content(*registry, optional.get(path, {}))
        for path, registry in registries.items()
    }
    current = {path: path.read_text() for folder in folders for path in folder.glob("*.py")}

    if "CI" in os.environ:
        diff_str = "".join(
            line
            for path in sorted(generated.keys() | current.keys())
            for line in difflib.unified_diff(
                current.get(path, "").splitlines(keepends=True),
                generated.get(path, "").splitlines(keepends=True),
                fromfile=f"{path.name} (current)",
                tofile=f"{path.name} (generated)",
            )
        )
        if diff_str:
            pytest.fail(
                f"The blueprint registry is out of date. Run "
                f"`pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` locally to update.\n\n"
                f"Diff:\n{diff_str}"
            )
    else:
        for path in current.keys() - generated.keys():
            path.unlink()
        for path, content in generated.items():
            path.parent.mkdir(exist_ok=True)
            path.write_text(content)

        if _has_uncommitted_changes(folders):
            pytest.fail(
                "The blueprint registry was updated and has uncommitted changes. "
                "Please commit the changes."
            )

    # The files are current, so the merged view has to hold what they list.
    for index, view in enumerate((merged.all_blueprints, merged.all_modules, merged.all_commands)):
        assert view == {
            name: path for registry in registries.values() for name, path in registry[index].items()
        }
    assert merged.optional_imports == {
        module: package for imports in optional.values() for module, package in imports.items()
    }


def _get_base_class_names(node: ast.ClassDef) -> list[str]:
    """Extract base class names from a ClassDef, handling Name, Attribute, and Subscript."""
    names: list[str] = []
    for base in node.bases:
        if isinstance(base, ast.Name):
            names.append(base.id)
        elif isinstance(base, ast.Attribute):
            names.append(base.attr)
        elif isinstance(base, ast.Subscript):
            # Handle Generic[T] style: class Module(ModuleBase[ConfigT])
            value = base.value
            if isinstance(value, ast.Name):
                names.append(value.id)
            elif isinstance(value, ast.Attribute):
                names.append(value.attr)
    return names


def _build_module_class_set(paths: list[Path]) -> set[str]:
    """Build the set of all class names that are Module subclasses.

    Uses the same transitive-closure approach as dimos.core.test_modules:
    start from {"Module", "ModuleBase"} and iteratively add any class whose
    base appears in the known set until convergence.
    """
    known: set[str] = {"Module", "ModuleBase"}
    all_classes: list[tuple[str, list[str]]] = []

    for path in paths:
        try:
            tree = ast.parse(path.read_text("utf-8"), str(path))
        except Exception:
            continue
        for node in tree.body:
            if isinstance(node, ast.ClassDef):
                all_classes.append((node.name, _get_base_class_names(node)))

    changed = True
    while changed:
        changed = False
        for name, bases in all_classes:
            if name not in known and any(base_class in known for base_class in bases):
                known.add(name)
                changed = True

    return known


def is_test_file(file_path: Path) -> bool:
    """A file that pytest reads: `test_*.py`, `*_test.py` or `conftest.py`."""
    stem = file_path.stem
    return stem.startswith("test_") or stem.endswith("_test") or stem == "conftest"


def _is_production_module_file(file_path: Path, root: Path) -> bool:
    """Return True if this file should contribute to the all_modules registry.

    Excludes tests, test helpers, deprecated code, and framework base classes in core/.
    """
    relative_path = file_path.relative_to(root)
    rel = str(relative_path)
    stem = file_path.stem
    return not (
        is_test_file(file_path)
        or "_test_" in stem
        or stem.startswith("tool_")
        or stem.startswith("fake_")
        or stem.startswith("mock_")
        or "deprecated" in rel
        or "/testing/" in rel
        or "example" in relative_path.parts
        or relative_path == Path("experimental/isolated_python/module.py")
        or rel.startswith("core/")
    )


@pytest.mark.parametrize(
    "relative_path",
    [
        "experimental/isolated_python/example/contract.py",
        "experimental/isolated_python/example/support.py",
        "experimental/isolated_python/module.py",
    ],
)
def test_isolated_python_framework_is_not_a_production_module(
    tmp_path: Path,
    relative_path: str,
) -> None:
    assert _is_production_module_file(tmp_path / relative_path, tmp_path) is False


def find_definitions(roots: list[Path]) -> Iterator[tuple[str, Path, Path, list[str], list[str]]]:
    """Every file of the folders that together hold the dimos package.

    Each comes as its module name, its path, its folder of `roots`, and the blueprints and
    the module classes it defines. The role folder check reads them too.
    """
    # Ordered by module name, so the result does not depend on which folder holds a file.
    files = sorted(
        (_path_to_module_name(path, root), path, root)
        for root in roots
        for path in _get_all_python_files(root)
    )
    module_classes = _build_module_class_set([path for _, path, _ in files])
    for module_name, file_path, root in files:
        blueprint_vars, module_vars = _find_blueprints_in_file(
            file_path, module_classes, _LAZY_BLUEPRINT_EXPORTS.get(module_name, ())
        )
        # Only register modules from production files (skip test, deprecated, core)
        if not _is_production_module_file(file_path, root):
            module_vars = []
        yield module_name, file_path, root, blueprint_vars, module_vars


def _package(root: Path) -> str:
    """The package of a source folder, `packages/<package>/python/dimos`."""
    return root.parent.parent.name


def _registry_file(root: Path) -> Path:
    """The file that lists what the package of a source folder defines. It is named after it."""
    return root / REGISTRY_FOLDER / f"{_package(root).removeprefix('dimos-')}.py"


def _optional_imports(files: list[tuple[Path, Path]]) -> dict[str, dict[str, str]]:
    """The modules that each package imports from a package it does not require.

    Each module comes with the package that has it. Core names that package when the
    import fails. `files` is what `python_files` returns. No wheel holds a test or a
    support file of the tests, so their imports do not count. A module that a string names
    counts: a table of models is imported by name.
    """
    allowed = requirements(files)
    owner = owners(files)
    optional: defaultdict[str, dict[str, str]] = defaultdict(dict)
    for name, source, target, dest in package_imports(files):
        if dest not in allowed[source] and not _is_test_only(name):
            optional[source][target] = dest
    for path, name in files:
        # A registry file names the modules that this function gave it.
        if _is_test_only(name) or name.parts[:2] == ("dimos", REGISTRY_FOLDER):
            continue
        source = owner[imported_name(name)]
        for node in ast.walk(ast.parse(path.read_bytes(), filename=str(path))):
            if not isinstance(node, ast.Constant) or not isinstance(node.value, str):
                continue
            module = node.value.partition(":")[0]
            if not NAMED_MODULE.fullmatch(module):
                continue
            # "dimos.web.server.Server" names a class of the module.
            while module and module not in owner:
                module = module.rpartition(".")[0]
            if module and owner[module] not in allowed[source]:
                optional[source][module] = owner[module]
    return optional


def _is_test_only(name: Path) -> bool:
    return is_test_file(name) or "_test_" in name.stem


def _scan_for_blueprints(roots: list[Path]) -> dict[Path, Registry]:
    """Scan the folders that together hold the dimos package, one for each package.

    Returns what each package defines, by the file that lists it. The file sits in the
    source folder of the package's own files, so it moves with them.
    """
    registries: dict[Path, Registry] = {}

    command_files: dict[str, str] = {}
    for module_name, _, root, blueprint_vars, module_vars in find_definitions(roots):
        command = _command_name(module_name)
        if not blueprint_vars and not module_vars and command is None:
            continue

        all_blueprints, all_modules, all_commands = registries.setdefault(
            _registry_file(root), ({}, {}, {})
        )

        for var_name in blueprint_vars:
            full_path = f"{module_name}:{var_name}"
            cli_name = var_name.replace("_", "-")
            all_blueprints[cli_name] = full_path

        for class_name in module_vars:
            all_modules[class_name_to_registry_key(class_name)] = f"{module_name}.{class_name}"

        if command is not None:
            if command in command_files:
                raise ValueError(
                    f"Two files define the command {command!r}: "
                    f"{command_files[command]} and {module_name}"
                )
            command_files[command] = module_name
            all_commands[command] = module_name

    for module_name in command_files.values():
        # Python finds the file first, so nothing below a folder of the same name imports.
        hidden = [other for other in command_files.values() if other.startswith(f"{module_name}.")]
        if hidden:
            raise ValueError(
                f"{module_name} is a file, so {hidden[0]} cannot be imported. "
                f"Add the command in the file, or keep the folder in another {COMMANDS_FOLDER}/."
            )

    owners: dict[str, Path] = {}
    for registry_file, (blueprints, modules, _) in registries.items():
        for name in sorted(blueprints.keys() | modules.keys()):
            if name in owners:
                raise ValueError(
                    f"Two packages define {name!r}: {owners[name].stem} and {registry_file.stem}"
                )
            owners[name] = registry_file
        # A package's configured blueprint takes precedence over its raw module.
        for name in blueprints.keys() & modules.keys():
            del modules[name]

    return registries


def _command_name(module_name: str) -> str | None:
    """The command that a file below a commands folder is, such as `hardware g1`."""
    *folders, name = module_name.split(".")
    if COMMANDS_FOLDER not in folders or name.startswith("test_") or name == "conftest":
        return None
    words = [*folders[folders.index(COMMANDS_FOLDER) + 1 :], name]
    return " ".join(_command_word(word) for word in words)


def _command_word(name: str) -> str:
    """`agent_send` is `agent-send`. `global_` is `global`, which no file can be called."""
    if name.endswith("_") and keyword.iskeyword(name[:-1]):
        name = name[:-1]
    return name.replace("_", "-")


def _generate_registry_content(
    all_blueprints: dict[str, str],
    all_modules: dict[str, str],
    all_commands: dict[str, str],
    optional_imports: dict[str, str],
) -> str:
    lines = [
        "# Copyright 2025-2026 Dimensional Inc.",
        "#",
        '# Licensed under the Apache License, Version 2.0 (the "License");',
        "# you may not use this file except in compliance with the License.",
        "# You may obtain a copy of the License at",
        "#",
        "#     http://www.apache.org/licenses/LICENSE-2.0",
        "#",
        "# Unless required by applicable law or agreed to in writing, software",
        '# distributed under the License is distributed on an "AS IS" BASIS,',
        "# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.",
        "# See the License for the specific language governing permissions and",
        "# limitations under the License.",
        "",
        "# This file is auto-generated. Do not edit manually.",
        "# Run `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py` to regenerate.",
        "",
        *_dict_lines("all_blueprints", all_blueprints),
        "",
        "",
        *_dict_lines("all_modules", all_modules),
        "",
        "",
        *_dict_lines("all_commands", all_commands),
        "",
        "",
        "# A module of a package that this one does not require, and that package.",
        *_dict_lines("optional_imports", optional_imports),
        "",
    ]

    return "\n".join(lines)


def _dict_lines(name: str, entries: dict[str, str]) -> list[str]:
    if not entries:
        return [f"{name}: dict[str, str] = {{}}"]
    return [
        f"{name}: dict[str, str] = {{",
        *(f'    "{key}": "{entries[key]}",' for key in sorted(entries)),
        "}",
    ]


def _has_uncommitted_changes(folders: list[Path]) -> bool:
    """Whether a file in the folders is changed, new or deleted and not staged."""
    try:
        result = subprocess.run(
            ["git", "status", "--porcelain", "--", *folders],
            capture_output=True,
            text=True,
            cwd=folders[0].parent,
        )
        # The second column is the working tree. A staged change has a space there.
        return any(line[1] != " " for line in result.stdout.splitlines())
    except Exception:
        return False


def _get_all_python_files(root: Path) -> Generator[Path, None, None]:
    for directory, children, filenames in os.walk(root):
        parent = Path(directory)
        children[:] = [
            name
            for name in children
            if name not in ("__pycache__", "e2e_tests")
            and not (parent / name / "pyproject.toml").is_file()
        ]
        for name in filenames:
            path = parent / name
            if path.suffix == ".py" and str(path.relative_to(root.parent)) not in IGNORED_FILES:
                yield path


def _path_to_module_name(path: Path, root: Path) -> str:
    parts = list(path.relative_to(root.parent).parts)
    parts[-1] = parts[-1].removesuffix(".py")
    return ".".join(parts)


def _find_blueprints_in_file(
    file_path: Path, module_classes: set[str] | None = None, lazy_exports: tuple[str, ...] = ()
) -> tuple[list[str], list[str]]:
    blueprint_vars: list[str] = []
    module_vars: list[str] = []

    try:
        source = file_path.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(file_path))
    except Exception:
        return [], []

    # Only look at top-level statements (direct children of the Module node)
    for node in tree.body:
        if isinstance(node, ast.Assign):
            # Get the variable name(s)
            for target in node.targets:
                if not isinstance(target, ast.Name):
                    continue
                var_name = target.id

                if var_name.startswith("_"):
                    continue

                # Check if it's a blueprint
                if _is_autoconnect_call(node.value) or _ends_with_blueprint_method(node.value):
                    blueprint_vars.append(var_name)

        elif isinstance(node, ast.FunctionDef) and node.name == "__getattr__":
            blueprint_vars.extend(lazy_exports)

        # Detect Module subclasses by checking base classes against the known set
        elif isinstance(node, ast.ClassDef) and module_classes:
            if node.name.startswith("_") or node.name in _EXCLUDED_MODULE_NAMES:
                continue
            if any(base_class in module_classes for base_class in _get_base_class_names(node)):
                module_vars.append(node.name)

    return blueprint_vars, module_vars


def _is_autoconnect_call(node: ast.expr) -> bool:
    if isinstance(node, ast.Call):
        func = node.func
        # Direct call: autoconnect(...)
        if isinstance(func, ast.Name) and func.id == "autoconnect":
            return True
        # Attribute call: module.autoconnect(...)
        if isinstance(func, ast.Attribute) and func.attr == "autoconnect":
            return True
    return False


def _ends_with_blueprint_method(node: ast.expr) -> bool:
    if isinstance(node, ast.Call):
        func = node.func
        if isinstance(func, ast.Attribute) and func.attr in BLUEPRINT_METHODS:
            return True
    return False


def _source_folder(tmp_path: Path, package: str) -> Path:
    return tmp_path / "packages" / package / "python/dimos"


def test_nested_projects_do_not_contribute_modules_or_blueprints(tmp_path: Path) -> None:
    root = _source_folder(tmp_path, "dimos-mapping")
    runtime = root / "mapping/python"
    runtime.mkdir(parents=True)
    (runtime / "pyproject.toml").write_text('[project]\nname = "runtime"\n')
    (root / "mapping/contract.py").write_text(
        "class HostContract(Module): pass\n"
        "class RuntimeOnlyBase: pass\n"
        "class NotAModule(RuntimeOnlyBase): pass\n"
        "host_blueprint = HostContract.blueprint()\n"
    )
    (runtime / "runtime.py").write_text(
        "class PublicRuntime(HostContract): pass\n"
        "class RuntimeOnlyBase(Module): pass\n"
        "runtime_blueprint = PublicRuntime.blueprint()\n"
    )

    assert _scan_for_blueprints([root]) == {
        root / "registry/mapping.py": (
            {"host-blueprint": "dimos.mapping.contract:host_blueprint"},
            {"host-contract": "dimos.mapping.contract.HostContract"},
            {},
        )
    }


def test_unbound_annotation_does_not_shadow_blueprint(tmp_path: Path) -> None:
    root = _source_folder(tmp_path, "dimos-core")
    root.mkdir(parents=True)
    (root / "camera.py").write_text(
        "from dimos.core.coordination.blueprints import autoconnect\n"
        "camera_pipeline = autoconnect()\n"
    )
    (root / "state.py").write_text(
        "from dimos.core.coordination.blueprints import MetaBlueprint\n"
        "camera_pipeline: MetaBlueprint\n"
    )

    assert _scan_for_blueprints([root]) == {
        root / "registry/core.py": ({"camera-pipeline": "dimos.camera:camera_pipeline"}, {}, {})
    }


def test_e2e_tests_do_not_contribute_modules_or_blueprints(tmp_path: Path) -> None:
    root = _source_folder(tmp_path, "app")
    fixture_dir = root / "e2e_tests" / "domain_isolation"
    fixture_dir.mkdir(parents=True)
    (fixture_dir / "domain_fixture.py").write_text(
        "class ControlCoordinator(Module): pass\nalpha = ControlCoordinator.blueprint()\n"
    )

    assert _scan_for_blueprints([root]) == {}


def test_each_package_lists_its_own_names_next_to_its_files(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(sources, "DIMOS_PROJECT_ROOT", tmp_path)
    drone = _source_folder(tmp_path, "dimos-drone")
    mapping = _source_folder(tmp_path, "dimos-mapping")
    for folder in (drone / "robot/drone", mapping / "mapping"):
        folder.mkdir(parents=True)
    (drone / "robot/drone/camera.py").write_text(
        "class Camera(Module): pass\ncamera = Camera.blueprint()\nfly = autoconnect(camera)\n"
    )
    (mapping / "mapping/server.py").write_text("class Server(Module): pass\n")
    (mapping / "mapping/voxels.py").write_text("voxels = Camera.blueprint()\n")

    assert _scan_for_blueprints(sources.dimos_dirs()) == {
        drone / "registry/drone.py": (
            {"camera": "dimos.robot.drone.camera:camera", "fly": "dimos.robot.drone.camera:fly"},
            {},
            {},
        ),
        mapping / "registry/mapping.py": (
            {"voxels": "dimos.mapping.voxels:voxels"},
            {"server": "dimos.mapping.server.Server"},
            {},
        ),
    }


def test_optional_imports_are_the_modules_of_packages_that_are_not_required(
    tmp_path: Path,
) -> None:
    sources_of = {
        "dimos-core": {"dimos/core/module.py": ""},
        "dimos-models": {
            "dimos/models/clip.py": "import dimos.core.module\n",
            "dimos/models/siglip.py": "",
            "dimos/models/yolo.py": "",
        },
        "dimos-perception": {
            "dimos/perception/detect.py": (
                "import dimos.core.module\ndef load():\n    import dimos.models.clip\n"
            ),
            "dimos/perception/table.py": 'MODELS = {"siglip": "dimos.models.siglip:SigLIP"}\n',
            "dimos/perception/test_detect.py": "import dimos.models.yolo\n",
            "dimos/registry/perception.py": 'optional_imports = {"dimos.models.yolo": "x"}\n',
        },
    }
    files = []
    for package, texts in sources_of.items():
        folder = tmp_path / "packages" / package / "python"
        folder.mkdir(parents=True)
        requires = [] if package == "dimos-core" else ["dimos-core==0.1.0"]
        (folder / "pyproject.toml").write_text(f"[project]\ndependencies = {requires}\n")
        for name, text in texts.items():
            (folder / name).parent.mkdir(parents=True, exist_ok=True)
            (folder / name).write_text(text)
            files.append((folder / name, Path(name)))

    assert _optional_imports(files) == {
        "dimos-perception": {
            "dimos.models.clip": "dimos-models",
            "dimos.models.siglip": "dimos-models",
        }
    }


@pytest.mark.parametrize("control_entry", ["shared = autoconnect()", "class Shared(Module): pass"])
def test_a_name_that_two_packages_define_fails(tmp_path: Path, control_entry: str) -> None:
    roots = []
    for folder, entry in (("mapping", "shared = autoconnect()"), ("control", control_entry)):
        roots.append(_source_folder(tmp_path, f"dimos-{folder}"))
        (roots[-1] / folder).mkdir(parents=True)
        (roots[-1] / folder / "blueprints.py").write_text(entry)

    with pytest.raises(ValueError, match="'shared': control and mapping"):
        _scan_for_blueprints(roots)


def test_an_empty_dictionary_is_generated_on_one_line() -> None:
    content = _generate_registry_content({}, {"server": "dimos.web.server.Server"}, {}, {})

    assert "all_blueprints: dict[str, str] = {}\n" in content
    assert (
        'all_modules: dict[str, str] = {\n    "server": "dimos.web.server.Server",\n}\n' in content
    )


def _write_empty_files(root: Path, names: list[str]) -> None:
    for name in names:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text("")


def test_a_file_in_a_commands_folder_is_a_command_of_its_package(tmp_path: Path) -> None:
    agents = _source_folder(tmp_path, "dimos-agents")
    mapping = _source_folder(tmp_path, "dimos-mapping")
    unitree = _source_folder(tmp_path, "dimos-unitree")
    _write_empty_files(
        mapping,
        [
            "mapping/subcommands/map.py",
            "mapping/subcommands/test_map.py",
            "mapping/subcommands/conftest.py",
        ],
    )
    _write_empty_files(agents, ["agents/subcommands/agent_send.py"])
    _write_empty_files(
        unitree,
        [
            "robot/unitree/subcommands/hardware/g1.py",
            "robot/unitree/subcommands/map/global_.py",
        ],
    )

    assert _scan_for_blueprints([agents, mapping, unitree]) == {
        agents / "registry/agents.py": (
            {},
            {},
            {"agent-send": "dimos.agents.subcommands.agent_send"},
        ),
        mapping / "registry/mapping.py": ({}, {}, {"map": "dimos.mapping.subcommands.map"}),
        unitree / "registry/unitree.py": (
            {},
            {},
            {
                "hardware g1": "dimos.robot.unitree.subcommands.hardware.g1",
                "map global": "dimos.robot.unitree.subcommands.map.global_",
            },
        ),
    }


def test_a_command_that_two_files_define_fails(tmp_path: Path) -> None:
    mapping = _source_folder(tmp_path, "dimos-mapping")
    unitree = _source_folder(tmp_path, "dimos-unitree")
    _write_empty_files(mapping, ["mapping/subcommands/map.py"])
    _write_empty_files(unitree, ["robot/unitree/subcommands/map.py"])

    with pytest.raises(
        ValueError,
        match=r"'map': dimos\.mapping\.subcommands\.map and dimos\.robot\.unitree\.subcommands\.map",
    ):
        _scan_for_blueprints([mapping, unitree])


def test_a_command_file_next_to_a_folder_of_its_name_fails(tmp_path: Path) -> None:
    root = _source_folder(tmp_path, "app")
    _write_empty_files(root, ["evals/subcommands/evals.py", "evals/subcommands/evals/vqa.py"])

    with pytest.raises(ValueError, match=r"dimos\.evals\.subcommands\.evals is a file"):
        _scan_for_blueprints([root])
