# Copyright 2026 Dimensional Inc.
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

from pathlib import Path
import pkgutil
import sys

# The CLI needs the installation location before .env sets the XDG directories.
# A checkout holds this folder at <repo>/packages/dimos-core/python/dimos, and so does a copy
# without .git, such as the evals image. The sim app of flake.nix links an installed dimos
# to <root>/dimos. Only these two exact places are tried: a search upward would take a
# virtual environment inside somebody else's repository for a checkout.
_package_dir = Path(__file__).parent

# dimos 0.0.x was one package, and it installed the files that the dimos-* packages install
# now. pip puts both into one environment and reports nothing.
_old_dimos = sorted(_package_dir.parent.glob("dimos-0.0.*.dist-info"))
if _old_dimos:
    raise ImportError(
        f"{_old_dimos[0].name.removesuffix('.dist-info')} is installed next to dimos-core, in "
        f"{_package_dir.parent}. It holds the same files as the dimos-* packages, so the two "
        "cannot share an environment. Use a new virtual environment. Or repair this one: "
        "`pip uninstall dimos`, then `pip install --force-reinstall --no-deps` with every "
        "dimos-* package that `pip list` shows, because the uninstall deletes their files "
        "too. See https://docs.dimensional.org/installation/packages/"
    )
_in_repository = _package_dir.parts[-4:-1] == ("packages", "dimos-core", "python")
DIMOS_PROJECT_ROOT = _package_dir.parents[3] if _in_repository else _package_dir.parent
IS_CHECKOUT = (DIMOS_PROJECT_ROOT / ".git").exists()

# Editable members contribute namespace directories. A different checkout may
# also be on sys.path, with its own core and its own namespace members.
for _entry in sys.path:
    _finder = pkgutil.get_importer(_entry)
    _spec = _finder.find_spec(__name__) if _finder is not None else None
    if _spec is None or _spec.loader is not None:
        continue
    for _location in _spec.submodule_search_locations or ():
        # A member's folder is <root>/packages/<name>/python/dimos.
        _root = Path(_location).parent
        if _root.name == "python" and _root.parent.parent.name == "packages":
            _root = _root.parent.parent.parent
        elif _in_repository and _root.resolve() == DIMOS_PROJECT_ROOT.resolve():
            # <root>/dimos held the code before it moved into packages/. A checkout from then
            # keeps the folder, with what git ignores: a built extension, __pycache__.
            continue
        if (
            IS_CHECKOUT
            and (_root / ".git").exists()
            and _root.resolve() != DIMOS_PROJECT_ROOT.resolve()
        ):
            continue
        if _location not in __path__:
            __path__.append(_location)


def __getattr__(name: str) -> object:
    if name == "Dimos":
        from dimos.porcelain.dimos import Dimos

        return Dimos
    raise AttributeError(f"module 'dimos' has no attribute {name!r}")
