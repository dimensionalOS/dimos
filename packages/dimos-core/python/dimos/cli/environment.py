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

"""Load CLI settings before imports that read the environment."""

from collections.abc import MutableMapping
import hashlib
import hmac
import json
import os
import secrets

from dotenv import load_dotenv

from dimos import DIMOS_PROJECT_ROOT, IS_CHECKOUT
from dimos.core.domain_id import domain_env_alias, workspace_dotenv_paths

# A daemon can re-exec the CLI. Carry salted digests across exec without copying values.
DOTENV_KEYS_ENV = "_DIMOS_DOTENV_KEYS"


def _fingerprint(name: str, value: str, salt: str | None = None) -> str:
    salt = secrets.token_hex(8) if salt is None else salt
    payload = f"{salt}\0{name}\0{value}".encode("utf-8", "surrogateescape")
    return f"{salt}:{hashlib.blake2b(payload, digest_size=16).hexdigest()}"


def _matches(name: str, value: str, token: str) -> bool:
    salt, sep, _ = token.partition(":")
    return (
        bool(sep)
        and token.isascii()
        and hmac.compare_digest(_fingerprint(name, value, salt), token)
    )


def _dotenv_markers() -> tuple[dict[str, str | None], bool]:
    """Return unchanged dotenv keys and whether their Host values came from this checkout."""
    try:
        raw = json.loads(os.environ.get(DOTENV_KEYS_ENV, "[]"))
    except ValueError:
        return {}, False
    if isinstance(raw, list):
        return {name: None for name in raw if isinstance(name, str)}, False
    if not isinstance(raw, dict):
        return {}, False
    # Our own key is reserved, so it can carry the checkout fingerprint without becoming
    # a dotenv setting. Verify values separately so another checkout can still remove them.
    origin = raw.pop(DOTENV_KEYS_ENV, None)
    same_checkout = (
        IS_CHECKOUT
        and isinstance(origin, str)
        and _matches(DOTENV_KEYS_ENV, str(DIMOS_PROJECT_ROOT), origin)
    )
    markers: dict[str, str | None] = {}
    for name, token in raw.items():
        if not isinstance(name, str):
            continue
        if token is None:
            markers[name] = None
        elif (
            isinstance(token, str)
            and (val := os.environ.get(name)) is not None
            and _matches(name, val, token)
        ):
            markers[name] = token
    return markers, same_checkout


def dotenv_keys() -> set[str]:
    markers, _ = _dotenv_markers()
    return set(markers)


def set_domain_env(environment: MutableMapping[str, str], domain_id: str | None) -> None:
    """Replace domain aliases with one explicit domain, or clear them for automatic selection."""
    for key in list(environment):
        if domain_env_alias(key) is not None:
            del environment[key]
    if domain_id is not None:
        environment["DIMOS_DOMAIN_ID"] = domain_id


def dotenv_disabled() -> bool:
    """Match python-dotenv's PYTHON_DOTENV_DISABLED opt-out without private imports."""
    return os.environ.get("PYTHON_DOTENV_DISABLED", "").casefold() in {"1", "true", "t", "yes", "y"}


def load_cli_dotenv() -> None:
    markers, same_checkout = _dotenv_markers()
    disabled = dotenv_disabled()
    explicit_hosts = {
        name.upper()
        for name in os.environ
        if name not in markers and name.upper().startswith("HOST__")
    }
    # Only a child of the same checkout may reuse resolved Host values with discovery off.
    for name in [
        key
        for key, tok in markers.items()
        if tok is not None
        and key.upper().startswith("HOST__")
        and (not (same_checkout and disabled) or key.upper() in explicit_hosts)
    ]:
        del os.environ[name]
        del markers[name]
    inherited = set(os.environ)
    inherited_host = {name.upper() for name in inherited if name.upper().startswith("HOST__")}
    refreshed_hosts: dict[str, str] = {}
    if IS_CHECKOUT and not disabled:
        checkout_dotenv = DIMOS_PROJECT_ROOT / ".env"
        # When unchanged inherited dotenv vars exist, evaluate checkout HOST__* against
        # actual exports and the current checkout .env without leaving refreshed Host
        # keys live during ordinary interpolation or hiding PYTHON_DOTENV_DISABLED.
        stashed = {
            name: os.environ.pop(name)
            for name, tok in markers.items()
            if tok is not None and name != "PYTHON_DOTENV_DISABLED"
        }
        if stashed:
            before_host = set(os.environ)
            try:
                load_dotenv(checkout_dotenv)
                refreshed_hosts = {
                    name: os.environ[name]
                    for name in os.environ.keys() - before_host
                    if name.upper().startswith("HOST__") and name.upper() not in inherited_host
                }
            finally:
                for name in os.environ.keys() - before_host:
                    del os.environ[name]
                os.environ.update(stashed)
        load_dotenv(checkout_dotenv)
        for name in os.environ.keys() - inherited:
            if name == DOTENV_KEYS_ENV or name.upper() in inherited_host:
                del os.environ[name]
    after_checkout = set(os.environ)
    # Load current directory's .env before enclosing checkout/worktree root .env
    # (load_dotenv keeps the first value set, so more specific directories win).
    for dotenv_path in reversed(workspace_dotenv_paths()):
        if dotenv_disabled():
            break
        load_dotenv(dotenv_path)
    for name in os.environ.keys() - after_checkout:
        if name == DOTENV_KEYS_ENV or name.upper().startswith("HOST__"):
            # HostConfig reads HOST_ENV_FILE; working-directory .env must not override it.
            del os.environ[name]
    os.environ.update(refreshed_hosts)
    for name in os.environ.keys() - inherited:
        markers[name] = _fingerprint(name, os.environ[name])
    if not markers:
        os.environ.pop(DOTENV_KEYS_ENV, None)
    elif all(token is None for token in markers.values()):
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(markers))
    else:
        if IS_CHECKOUT and any(
            token is not None and name.upper().startswith("HOST__")
            for name, token in markers.items()
        ):
            markers[DOTENV_KEYS_ENV] = _fingerprint(DOTENV_KEYS_ENV, str(DIMOS_PROJECT_ROOT))
        os.environ[DOTENV_KEYS_ENV] = json.dumps(markers, sort_keys=True)


def clear_cli_dotenv() -> None:
    """Drop values loaded from .env so a restarted CLI reloads them from its working directory."""
    legacy: list[str] = []
    markers, _ = _dotenv_markers()
    for name, token in markers.items():
        if token is None:
            legacy.append(name)
        else:
            del os.environ[name]
    if legacy:
        os.environ[DOTENV_KEYS_ENV] = json.dumps(sorted(legacy))
    else:
        os.environ.pop(DOTENV_KEYS_ENV, None)
