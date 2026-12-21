# Experimental Isolated Python Modules

`IsolatedPythonModule` runs a Python module in a separate dependency environment
while preserving dimOS streams, RPCs, skills, module references, and lifecycle
management. Its API is experimental and may change without compatibility aliases.

## Project layout

Keep the host contract in `dimos/` and its isolated project in a folder of its own, directly in the package:

```text
dimos/my_module/contract.py
packages/dimos-my-module/my_module/
├── pyproject.toml
└── my_runtime/
    └── runtime.py
```

Define the host-visible contract:

```python skip
from dimos.core.core import rpc
from dimos.experimental.isolated_python.module import (
    IsolatedPythonModule,
    IsolatedPythonModuleConfig,
)


class MultiplierConfig(IsolatedPythonModuleConfig):
    initial_multiplier: int = 2


class Multiplier(IsolatedPythonModule):
    project_dir = "my_module"  # packages/dimos-my-module/my_module
    implementation = "my_runtime.runtime:MultiplierRuntime"
    config: MultiplierConfig

    @rpc
    def get_multiplier(self) -> int:
        raise NotImplementedError
```

The isolated runtime imports and implements that contract:

```python skip
from typing import Any

from dimos.core.core import rpc
from dimos.my_module.contract import Multiplier


class MultiplierRuntime(Multiplier):
    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._multiplier = self.config.initial_multiplier

    @rpc
    def get_multiplier(self) -> int:
        return self._multiplier
```

Every contract RPC and skill must be overridden with a compatible signature and
the same `@rpc` or `@skill` classification. Startup fails if the runtime inherits
a contract stub or changes its signature or classification.

## Runtime behavior

During `build()`, dimOS uses `uv run` to sync the declared project and prepare a
cached overlay containing dimOS from the shared checkout and its dependencies.
The first build can take minutes to download; later builds reuse the cache.
If `pixi.toml` exists, Pixi supplies `uv`. If `uv.lock` exists, dimOS uses
`--frozen` and treats the lockfile as the source of truth.

The runtime project is the folder `project_dir` nearest the contract's file, so it sits
beside the package that defines the contract: `packages/dimos-my-module/my_module` here, or
anywhere in another repository. An installed contract has no folder around it; its project
then comes from the shared dimOS checkout (`get_project_root()`), which an installed host
clones on first use
([native sources](/packages/dimos-core/docs/usage/native_modules.md#native-sources-in-pip-installations)).

The child gets dimOS like any other dependency: the project's `pyproject.toml` requires
the dimos packages its runtime imports, the contract's package among them, from git at a
pinned revision, and its `uv.lock` records them:

```toml
[project]
dependencies = ["dimos-my-module"]

[tool.uv.sources]
dimos-my-module = { git = "https://github.com/dimensionalOS/dimos", subdirectory = "packages/dimos-my-module/python", rev = "<sha>" }
dimos-core = { git = "https://github.com/dimensionalOS/dimos", subdirectory = "packages/dimos-core/python", rev = "<sha>" }
```

The child runs that revision, not the host's checkout: an edit to the contract reaches the
runtime once it is pushed and the project's `rev` moves to it (`uv lock` again). So two
runtimes can run different versions of dimOS.

An installed host without git, or without access to GitHub, cannot clone. The
build then fails with an error that says the repository is needed.

The project's `.python-version` and `requires-python` select its Python
version. Environments are stored under the dimOS cache directory in
`isolated-python/<project-path-hash>/.venv`, so projects do not share environments.
Preparation also warms the DimOS overlay before starting the readiness deadline.

Runtime projects are not packaged in dimOS wheels or source distributions.
The examples use `[tool.uv] package = false` and import runtime code from the
project working directory. Load models and download checkpoints in `start()`,
keeping imports and construction lightweight.

The host contract retains the public module name and forwards contract RPCs to a
unique internal endpoint. Ordinary dimOS serialization and transport handle RPC
values, exceptions, timeouts, async methods, skills, streams, and module
references. Restarting the contract starts a fresh interpreter and reloads the
runtime package.

Runtime classes and tests live outside `dimos/`, so host blueprint discovery and
source checks do not scan them. Run runtime tests with their project's pytest
configuration and `--confcutdir=.` to avoid loading host fixtures.

## Example

The source tree includes a complete example with a locked external project:

```bash
uv run python -m dimos.experimental.isolated_python.example.run
```

The example demonstrates streams, RPCs, skills, an injected module reference,
restart behavior, and automatic shutdown.

## Runtime development

Root pytest and mypy check `dimos/`; isolated projects live outside that tree. Run their tests and type
checks inside their own environment. For GraspGenX, from the repository root:

```bash
cd packages/dimos-manipulation/graspgenx
export UV_PROJECT_ENVIRONMENT="${XDG_CACHE_HOME:-$HOME/.cache}/dimos/graspgenx-tests"
uv run --frozen --group tests python -m pytest
uv run --frozen --group lint python -m mypy
```

The tests mock the model backend and need no GPU or checkpoints. Runtime mypy
reads the annotated dimOS and GraspGenX source despite their missing `py.typed`
markers. Each runtime owns its lint configuration and dependencies.
