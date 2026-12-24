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

"""Robot process lifecycle commands: run, status, stop, restart, and log."""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path
import signal
import sys
import time
import traceback
from typing import TYPE_CHECKING, Any

from pydantic import ValidationError
import typer

from dimos.cli.commands.record import stop_recorders
from dimos.cli.environment import set_domain_env
from dimos.constants import CONFIG_DIR, LOG_DIR, RUN_SHUTDOWN_TIMEOUT
from dimos.core.coordination.coordinator_rpc import CoordinatorAlreadyRunningError
from dimos.core.coordination.process_lifecycle import has_run_processes
from dimos.core.daemon import (
    DAEMON_STATUS_FD_ENV,
    detach_stdio,
    fork_daemon,
    read_daemon_status,
    run_coordinator,
    write_daemon_status,
)
from dimos.core.global_config import global_config
from dimos.core.log_pruning import prune_logs_in_background
from dimos.core.packages import MissingPackageError, install_command, missing_package
from dimos.core.process_output import close_output
from dimos.core.run_registry import get_most_recent, list_runs, stop_entry
from dimos.core.run_state import RunState
from dimos.utils.cache import cache_usage_guard, cache_usage_locked
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping, Sequence

    from dimos.core.coordination.blueprint_config.parsed import ParsedBlueprintConfig
    from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint
    from dimos.core.coordination.module_coordinator import ModuleCoordinator
    from dimos.core.run_registry import RunEntry

logger = setup_logger()

DEFAULT_CONFIG_PATH = CONFIG_DIR / "config"


def _reject_legacy_config() -> None:
    """~/.config/dimos used to BE the config file; it is now a directory."""
    if CONFIG_DIR.is_file():
        typer.echo(
            f"config found at old path {CONFIG_DIR}, which is now a directory; move it:\n"
            f"  mv {CONFIG_DIR} {CONFIG_DIR}.tmp && mkdir {CONFIG_DIR}"
            f" && mv {CONFIG_DIR}.tmp {CONFIG_DIR}/config",
            err=True,
        )
        raise typer.Exit(2)


def _run_registered(
    blueprint: Blueprint,
    config: ParsedBlueprintConfig,
    entry: RunEntry,
    *,
    sigint: bool = True,
    on_ready: Callable[[ModuleCoordinator], None] | None = None,
) -> None:
    """run_coordinator with ``entry`` in the registry from readiness until exit.

    At exit every recording of the run is finished, the ones ``dimos record start`` began too.
    """

    def ready(coordinator: ModuleCoordinator) -> None:
        entry.mcp_url = _mcp_url(blueprint, coordinator)
        entry.save()
        if on_ready is not None:
            on_ready(coordinator)
        prune_logs_in_background(Path(entry.log_dir).parent)

    try:
        run_coordinator(
            blueprint,
            config,
            run_id=entry.run_id,
            log_dir=entry.log_dir,
            sigint=sigint,
            on_ready=ready,
        )
    finally:
        entry.remove()
        stop_recorders(entry)


def _record(entry: RunEntry) -> None:
    """Start recording the run with the Rust engine, when the flags ask for it.

    Call it before anything is deployed. The file is finished when the run exits.
    """
    if global_config.record != "mcap":
        return
    from dimos.experimental.memory.rust_cli_recorder import start_recorder

    recorder = start_recorder(entry, file_name="memory.mcap", topics=global_config.record_topics)
    typer.echo(f"Recording to {recorder.path}")


def _with_relay_bridge(blueprint: Blueprint) -> Blueprint:
    """Append one relay bridge to an enabled CLI run after blueprint resolution."""
    # dimos-web is optional for core, so each import waits for a flag that needs it.
    try:
        if global_config.topic_metadata:
            from dimos.web.relay_bridge.topic_descriptors import with_topic_metadata

            blueprint = with_topic_metadata(blueprint)
        if global_config.local_relay or global_config.relay_url:
            from dimos.web.relay_bridge.relay_bridge_module import with_relay_bridge

            blueprint = with_relay_bridge(blueprint)
    except ImportError as e:
        # No package is missing when dimos-web is there and one of its libraries is not.
        package = missing_package(e) or "dimos-web"
        raise RuntimeError(
            f"--local-relay, --relay-url and --topic-metadata need {package}: "
            f"{install_command(package)}"
        ) from e
    return blueprint


def _run_hosted(
    blueprint: Blueprint,
    entry: RunEntry,
    overrides: Mapping[str, Any],
    global_overrides: Mapping[str, Any],
) -> None:
    """Place the Blueprint on the live Hosts and stream their logs until Ctrl-C, SIGTERM or a hangup."""
    import threading

    from dimos.core.transport_factory import zenoh_prefix
    from dimos.experimental.memory.rust_cli_recorder import RunZenoh, save_run_zenoh
    from dimos.hosted.client import root_rpc
    from dimos.hosted.deploy import deployed, log_printer, wait_for_hosts
    from dimos.hosted.machine import local_host
    from dimos.hosted.protocol import run_coordinator_rpc_name
    from dimos.hosted.run_coordinator import serve_hosted_run_coordinator
    from dimos.protocol.service.zenohservice import ZenohConfig, split_csv

    local = local_host()
    connect = split_csv(global_config.zenoh_connect) or ([local.client_endpoint] if local else [])
    if not connect:
        typer.echo(
            "Error: no local Host is running: `dimos host start`, or --zenoh-connect", err=True
        )
        raise typer.Exit(2)
    named = {p.host for p in blueprint.hosted_placements if isinstance(p.host, str)}
    if local is not None:
        named.add(local.host_id)
    tag_sets = [p.tags for p in blueprint.hosted_placements if p.tags]
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())

    def hangup(*_: object) -> None:
        # A shell sends one more as it exits.
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
        # The terminal is gone, and a print() to it raises. The fragments still log as they stop.
        detach_stdio(or_devnull=True)
        # As Ctrl-C does, this also ends the wait for the Hosts and for a fragment that is
        # starting. Nothing is started for an operator who is gone.
        raise KeyboardInterrupt

    # Under nohup it stays ignored.
    if signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:
        signal.signal(signal.SIGHUP, hangup)
    # The fragments run in the run's own domain, as clients of their Host's router. So does a recorder,
    # on this board's Host when it has one, so the streams made here are recorded without leaving it.
    domain = global_config.model_copy(update={"domain_id": entry.run_id})
    recorded_from = [local.client_endpoint] if local else connect
    client = ZenohConfig(mode="client", connect=recorded_from, multicast=False, scouting=False)
    save_run_zenoh(entry, RunZenoh(zenoh_prefix(domain), client.to_wire()))
    try:
        typer.echo("Waiting for Hosts...")
        _record(entry)
        with root_rpc(connect) as rpc, rpc.in_domain(entry.run_id) as run_rpc:
            descriptors = wait_for_hosts(rpc, named, tag_sets=tag_sets)
            with deployed(
                blueprint,
                rpc,
                run_id=entry.run_id,
                local_host_id=local.host_id if local else None,
                descriptors=descriptors,
                overrides=overrides,
                global_overrides=global_overrides,
                on_log=log_printer(),
            ) as placement:
                for module, host in sorted(placement.items()):
                    typer.echo(f"{host:>16}  {module}")
                typer.echo("Running; Ctrl-C stops every fragment")
                entry.save()
                prune_logs_in_background(Path(entry.log_dir).parent)
                served = None
                if global_config.serve_coordinator_rpc:
                    global_config.update(transport="zenoh", domain_id=entry.run_id)
                    placed = set(placement.values())
                    served = serve_hosted_run_coordinator(
                        run_rpc,
                        [
                            run_coordinator_rpc_name(entry.run_id, d.host_id)
                            for d in descriptors
                            if d.name in placed
                        ],
                    )
                try:
                    stop.wait()
                except KeyboardInterrupt:
                    pass
                finally:
                    if served is not None:
                        served.stop()
    except (RuntimeError, TimeoutError, ValueError) as exc:
        typer.echo(f"Error: {exc}", err=True)
        raise typer.Exit(1) from exc
    finally:
        entry.remove()
        stop_recorders(entry)


def _mcp_url(blueprint: Blueprint, coordinator: ModuleCoordinator) -> str | None:
    for atom in blueprint.active_blueprints:
        if "mcp_url" in atom.module.rpcs:
            return str(coordinator.get_instance(atom.name).mcp_url())
    return None


@cache_usage_locked
def run(
    ctx: typer.Context,
    robot_types: list[str] | None = typer.Argument(None, help="Blueprints or modules to run"),
    daemon: bool = typer.Option(False, "--daemon", "-d", help="Run in background"),
    disable: list[str] = typer.Option([], "--disable", help="Module names to disable"),
    choice: list[str] = typer.Option(
        [], "--choice", help="Select a blueprint alternative as NAME=OPTION; may be repeated"
    ),
    config_path: Path = typer.Option(
        DEFAULT_CONFIG_PATH, "--config", "-c", help="Path to config file"
    ),
    local_relay: bool | None = typer.Option(
        None,
        "--local-relay/--no-local-relay",
        help="Spawn a local cockpit relay and bridge this robot to it",
    ),
    relay_url: str | None = typer.Option(
        None,
        "--relay-url",
        help="Bridge this robot to a relay started elsewhere (its HTTP URL, e.g. "
        "http://localhost:7780)",
    ),
    show_help: bool = typer.Option(False, "--help"),
) -> None:
    """Start a robot blueprint"""

    if not robot_types:
        if show_help:
            typer.echo(ctx.get_help())
            return
        ctx.fail("Missing blueprint name.")

    # Log this at the start so that people get immediate feedback that the program has started.
    logger.info("Starting DimOS")

    if config_path == DEFAULT_CONFIG_PATH:
        _reject_legacy_config()
    from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
    from dimos.core.coordination.blueprint_config.parser import (
        BlueprintConfigParser,
        split_run_arguments,
    )
    from dimos.core.coordination.blueprint_config.sources import (
        canonicalize_global_mapping,
        configuration_environment,
        merge_global_environment,
    )
    from dimos.core.coordination.blueprint_config.values import plain_mapping
    from dimos.core.coordination.blueprints import ChoiceResolutionError, autoconnect
    from dimos.core.coordination.module_coordinator import (
        check_module_dependencies,
        stream_name_types,
    )
    from dimos.core.coordination.process_lifecycle import DIMOS_RUN_ID_ENV, process_identity
    from dimos.core.run_registry import RunEntry, cleanup_stale, generate_run_id
    from dimos.core.transport_factory import session_config, zenoh_prefix
    from dimos.experimental.memory.rust_cli_recorder import (
        RecorderStartError,
        RunZenoh,
        check_mcap_recording,
        recorded_stream_names,
        save_run_zenoh,
    )
    from dimos.memory.tap import check_topics
    from dimos.protocol.service.zenohservice import ZenohConfig
    from dimos.robot.get_all_blueprints import get_by_name_or_exit, get_module_by_name_or_exit
    from dimos.utils.logging_config import set_run_log_dir, setup_exception_handler

    setup_exception_handler()

    try:
        blueprint_names, config_tokens = split_run_arguments(robot_types)
        choices: dict[str, str] = {}
        for selection in choice:
            name, separator, option = selection.partition("=")
            if not separator or not name or not option:
                raise BlueprintConfigError(f"Invalid --choice {selection!r}: expected NAME=OPTION")
            if name in choices:
                raise BlueprintConfigError(f"Choice {name!r} was specified more than once")
            choices[name] = option
    except BlueprintConfigError as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(2) from error

    global_option_overrides: dict[str, Any] = dict(ctx.obj or {})

    # These flags are accepted on `run` itself, not just as global options.
    run_overrides = {
        name: value
        for name, value in (
            ("local_relay", local_relay),
            ("relay_url", relay_url),
        )
        if value is not None
    }
    if run_overrides:
        global_option_overrides.update(run_overrides)

    run_environ = dict(os.environ)
    try:
        preparsed_global_config, explicit_global_fields = (
            BlueprintConfigParser.preparse_global_sources(
                config_tokens,
                config_path=config_path,
                environ=run_environ,
                global_overrides=global_option_overrides,
            )
        )
    except BlueprintConfigError as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(2) from error
    # Some blueprint modules select their composition at import time, so all
    # global sources must be visible before resolving the requested names.
    try:
        global_config.apply_resolved(preparsed_global_config, explicit_global_fields)
    except ValidationError as error:
        typer.echo(f"Error: {error.errors()[0]['msg']}", err=True)
        raise typer.Exit(2) from error

    replay_placeholder = None
    if "replay" in blueprint_names:
        from dimos.memory import blueprints as replay_blueprints, replay as replay_worker

        replay_placeholder = replay_blueprints.build_replay(discover=False)

    resolved_blueprints = [
        replay_placeholder
        if name == "replay" and replay_placeholder is not None
        else get_by_name_or_exit(name)
        for name in blueprint_names
    ]
    disabled_classes = (
        tuple(get_module_by_name_or_exit(name).blueprints[0].module for name in disable)
        if disable
        else ()
    )

    def compose_blueprint(parts: Sequence[Blueprint | MetaBlueprint]) -> Blueprint:
        composed = autoconnect(*parts).solidify(choices=choices)
        if disabled_classes:
            composed = composed.disabled_modules(*disabled_classes)
        return _with_relay_bridge(composed)

    try:
        blueprint = compose_blueprint(resolved_blueprints)
    except ChoiceResolutionError as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(2) from error

    parser = BlueprintConfigParser(blueprint)

    if show_help:
        reserved_options = {
            option
            for parameter in ctx.command.params
            for option in (
                *getattr(parameter, "opts", ()),
                *getattr(parameter, "secondary_opts", ()),
            )
            if option.startswith("--")
        }
        typer.echo(ctx.get_help())
        typer.echo()
        typer.echo(parser.format_help(reserved_options))
        return

    try:
        parsed_config = parser.parse(
            config_tokens,
            config_path=config_path,
            environ=run_environ,
            global_overrides=global_option_overrides,
        )
        if replay_placeholder is not None and any(
            atom.module is replay_worker.Replay for atom in blueprint.active_blueprints
        ):
            replay_kwargs = parsed_config.module_kwargs("replay")
            module_dataset = replay_kwargs.get("dataset", "")
            discovered_replay = replay_blueprints.build_replay(
                discover=True,
                explicit=True,
                dataset=module_dataset or global_config.replay_db,
                topics=replay_kwargs.get("topics", "*"),
                export_env=not module_dataset,
            )
            resolved_blueprints = [
                discovered_replay if part is replay_placeholder else part
                for part in resolved_blueprints
            ]
            blueprint = compose_blueprint(resolved_blueprints)
            parsed_config = BlueprintConfigParser(blueprint).parse(
                config_tokens,
                config_path=config_path,
                environ=run_environ,
                global_overrides=global_option_overrides,
            )
    except MissingPackageError as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(1) from error
    except (BlueprintConfigError, ValueError, FileNotFoundError) as error:
        typer.echo(f"Error: {error}", err=True)
        raise typer.Exit(2) from error

    if global_config.record:
        try:
            if global_config.record == "mcap":
                check_mcap_recording()
                names = recorded_stream_names(blueprint)
            else:
                names = {name for name, _ in stream_name_types(blueprint)}
            check_topics(global_config.record_topics, names)
        except ValueError as error:
            typer.echo(f"Error: {error}", err=True)
            raise typer.Exit(2) from error

    # Hosted fragments check on their executing host, where dependencies live.
    if not blueprint.hosted_placements:
        try:
            check_module_dependencies(blueprint, parsed_config)
        except ImportError as error:
            typer.echo(f"Error: {error}", err=True)
            raise typer.Exit(1) from error

    # Clean stale registry entries only after the full command has validated.
    stale = cleanup_stale()
    if stale:
        logger.info(f"Cleaned {stale} stale run entries")

    blueprint_name = "-".join(blueprint_names)
    # A daemon re-execs this command. Preserve the launcher's run/log
    # identity rather than generating a second one in the fresh interpreter.
    inherited_run_id = (
        os.environ.get(DIMOS_RUN_ID_ENV) if daemon and DAEMON_STATUS_FD_ENV in os.environ else None
    )
    run_id = inherited_run_id or generate_run_id(blueprint_name)
    log_dir = LOG_DIR / run_id

    # Tag every descendant with the run id so the watchdog and stale-run
    # cleanup can identify them via os.environ after main dies.
    os.environ[DIMOS_RUN_ID_ENV] = run_id

    # Route structured logs (main.jsonl) to the per-run directory.
    # Workers inherit DIMOS_RUN_LOG_DIR env var via forkserver.
    set_run_log_dir(log_dir)

    effective_domain_id = (
        run_id if blueprint.hosted_placements else str(parsed_config.global_config["domain_id"])
    )
    bp_global = canonicalize_global_mapping(plain_mapping(blueprint.global_config_overrides))
    file_cli_global = canonicalize_global_mapping(parsed_config.file_and_cli.get("g", {}))
    env_global: dict[str, Any] = {}
    merge_global_environment(env_global, configuration_environment(None))
    user_set_domain = (
        "domain_id" in canonicalize_global_mapping(global_option_overrides)
        or "domain_id" in file_cli_global
        or "domain_id" in env_global
    )
    domain_pinned_by_blueprint = (
        not blueprint.hosted_placements
        and effective_domain_id == ""
        and bp_global.get("domain_id") == ""
        and not user_set_domain
    )
    try:
        run_cwd: str | None = os.getcwd()
    except OSError:
        run_cwd = None
    entry = RunEntry(
        run_id=run_id,
        pid=os.getpid(),
        blueprint=blueprint_name,
        started_at=datetime.now(timezone.utc).isoformat(),
        log_dir=str(log_dir),
        cli_args=list(blueprint_names),
        config_overrides=global_option_overrides,
        original_argv=sys.argv,
        domain_id=effective_domain_id,
        cwd=run_cwd,
        domain_pinned_by_blueprint=domain_pinned_by_blueprint,
        pid_identity=process_identity(os.getpid()),
    )
    # The build applies these values anyway. The recorder needs them now, to reach the run's session.
    global_config.update(**parsed_config.global_config_values())
    session = session_config()
    if isinstance(session, ZenohConfig):
        save_run_zenoh(entry, RunZenoh(zenoh_prefix(), session.to_wire()))
    if blueprint.hosted_placements:
        if daemon:
            typer.echo("Error: a hosted blueprint runs in the foreground", err=True)
            raise typer.Exit(2)
        _run_hosted(
            blueprint,
            entry,
            parsed_config.file_and_cli,
            global_option_overrides,
        )
        return

    if daemon:
        # Fork before building: zenoh's process-global runtime does not survive
        # fork, so the daemon must open every session itself (issue #3395).
        daemon_pgid, status_fd = fork_daemon(log_dir)

        if daemon_pgid:
            # Launcher: wait for the daemon to report build/health outcome. Its
            # build output streams to this terminal via the inherited stdio.
            try:
                status = read_daemon_status(status_fd)
            except KeyboardInterrupt:
                try:
                    os.killpg(daemon_pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                typer.echo("Interrupted; daemon startup aborted.", err=True)
                raise typer.Exit(130) from None
            if not status or not status.get("ok"):
                message = (status or {}).get("error") or "daemon exited during startup"
                typer.echo(f"Error: {message}", err=True)
                raise typer.Exit(1)

            typer.echo(f"✓ All modules started ({status['n_modules']} modules)")
            typer.echo("✓ Health check passed")
            typer.echo("✓ DimOS running in background\n")
            typer.echo(f"  Run ID:    {run_id}")
            _print_process_details(status["pid"], status["mcp_url"], status.get("domain_id"))
            typer.echo(f"  Log:       {log_dir}")
            typer.echo("  Stop:      dimos stop")
            typer.echo("  Status:    dimos status")
            return

        # Daemon grandchild: stdio still attached so build output streams.
        started = False

        def ready(coordinator: ModuleCoordinator) -> None:
            nonlocal started
            # Workers let go of the terminal they inherited, and print to files.
            coordinator.suppress_console()
            # Before the status, so that the launcher can report a failure.
            detach_stdio()
            write_daemon_status(
                status_fd,
                {
                    "ok": True,
                    "n_modules": coordinator.n_modules,
                    "pid": entry.pid,
                    "mcp_url": entry.mcp_url,
                    "domain_id": entry.domain_id,
                },
            )
            os.close(status_fd)
            started = True

        try:
            # The launcher's exit released the pre-fork cache-usage marker (shared
            # flock); hold a fresh one for the daemon's lifetime.
            with cache_usage_guard():
                _record(entry)
                _run_registered(blueprint, parsed_config, entry, on_ready=ready)
        except Exception as exc:
            if started:
                raise
            if isinstance(exc, (CoordinatorAlreadyRunningError, RecorderStartError)):
                startup_error = str(exc)
            else:
                traceback.print_exc()
                startup_error = f"{type(exc).__name__}: {exc}"
            write_daemon_status(status_fd, {"ok": False, "error": startup_error})
            sys.stderr.flush()
            close_output()
            # os._exit: never unwind the launcher's typer/atexit state in a
            # forked image.
            os._exit(1)
    else:
        try:
            _record(entry)
            _run_registered(blueprint, parsed_config, entry)
        except (CoordinatorAlreadyRunningError, RecorderStartError) as exc:
            typer.echo(f"Error: {exc}", err=True)
            raise typer.Exit(1) from exc


def _print_process_details(pid: int, mcp_url: str | None, domain_id: str | None = None) -> None:
    typer.echo(f"  PID:       {pid}")
    if domain_id is not None:
        typer.echo(f"  Domain:    {domain_id or '(default)'}")
    if mcp_url:
        typer.echo(f"  MCP:       {mcp_url}")


def _print_other_domain_runs(others: list[RunEntry], *, err: bool = False) -> None:
    for other in others:
        domain = other.domain_id if other.domain_id is not None else "(unknown)"
        typer.echo(
            f"  {other.run_id}  ({other.blueprint}, PID {other.pid}, domain {domain!r})",
            err=err,
        )


def _age(since: str) -> str:
    """How long ago an ISO time was, as `7m 30s` or `3h 22m`."""
    try:
        age = datetime.now(timezone.utc) - datetime.fromisoformat(since)
    except (TypeError, ValueError):
        return "unknown"
    hours, remainder = divmod(int(age.total_seconds()), 3600)
    minutes, seconds = divmod(remainder, 60)
    return f"{hours}h {minutes}m" if hours > 0 else f"{minutes}m {seconds}s"


def _print_run_status(entry: RunEntry) -> bool:
    """Print what is known about a run. False if one of its workers died."""
    typer.echo(f"  Run ID:    {entry.run_id}")
    _print_process_details(entry.pid, entry.mcp_url, entry.domain_id)
    typer.echo(f"  Blueprint: {entry.blueprint}")
    typer.echo(f"  Uptime:    {_age(entry.started_at)}")
    typer.echo(f"  Log:       {entry.log_dir}")
    from dimos.experimental.memory.rust_cli_recorder import recorder_state, run_recorders

    for recorder in run_recorders(entry):
        typer.echo(f"  Recorder:  {recorder_state(recorder)}, PID {recorder.pid}, {recorder.path}")

    if entry.domain_id == entry.run_id:
        # A hosted run. Its fragments on other machines keep their state there.
        typer.echo("  Workers:   checked only for the fragments that log to this folder")
    dead = [
        (state.host, worker, worker.exit)
        for state in RunState.load_all(Path(entry.log_dir))
        for worker in state.workers
        if worker.exit
    ]
    for host, worker, how in dead:
        where = f"PID {worker.pid}, Host {host}" if host else f"PID {worker.pid}"
        typer.echo(
            f"  Dead:      worker {worker.id} ({where}), {how.cause},"
            f" {_age(how.time)} ago, modules: {', '.join(worker.modules) or 'none'}"
        )
    return not dead


def _argv_has_domain_flag(argv: list[str]) -> bool:
    return any(
        arg in ("--domain-id", "--zenoh-domain", "--g.domain-id", "--g.zenoh-domain")
        or arg.startswith(
            ("--domain-id=", "--zenoh-domain=", "--g.domain-id=", "--g.zenoh-domain=")
        )
        for arg in argv
    )


def status(
    all_runs: bool = typer.Option(
        False, "--all", "-a", help="Show all running DimOS instances across all domains"
    ),
) -> None:
    """Show the running DimOS instance for the active domain, or all running instances.

    Exits with status 1 if a worker of a shown run died.
    """
    if all_runs:
        entries = list_runs(alive_only=True)
        if not entries:
            typer.echo("No running DimOS instance")
            return
        healthy = True
        for idx, run_entry in enumerate(entries):
            if idx:
                typer.echo("")
            healthy &= _print_run_status(run_entry)
        if not healthy:
            raise typer.Exit(1)
        return

    include_legacy = "domain_id" not in global_config.model_fields_set
    entry = get_most_recent(
        alive_only=True,
        domain_id=global_config.domain_id,
        include_legacy=include_legacy,
    )
    if not entry:
        others = list_runs(alive_only=True)
        if others:
            typer.echo(f"No running DimOS instance in domain {global_config.domain_id!r}.")
            typer.echo("Running in other domains (pass --domain-id <domain> to target):")
            _print_other_domain_runs(others)
            return
        typer.echo("No running DimOS instance")
        return

    if not _print_run_status(entry):
        raise typer.Exit(1)


def stop(
    force: bool = typer.Option(False, "--force", "-f", help="Force kill (SIGKILL)"),
) -> None:
    """Stop the running DimOS instance for the active domain."""

    include_legacy = "domain_id" not in global_config.model_fields_set
    entry = get_most_recent(
        alive_only=True,
        domain_id=global_config.domain_id,
        include_legacy=include_legacy,
    )
    if not entry:
        others = list_runs(alive_only=True)
        if others:
            typer.echo(
                f"No running DimOS instance in domain {global_config.domain_id!r}. "
                "Pass --domain-id <domain> to stop another run:",
                err=True,
            )
            _print_other_domain_runs(others, err=True)
        else:
            typer.echo("No running DimOS instance", err=True)
        raise typer.Exit(1)

    sig_name = "SIGKILL" if force else "SIGTERM"
    typer.echo(f"Stopping {entry.run_id} (PID {entry.pid}) with {sig_name}...")
    msg, ok = stop_entry(entry, force=force)
    typer.echo(f"  {msg}", err=not ok)
    if not ok:
        raise typer.Exit(1)
    stop_recorders(entry, force=force)


def log_cmd(
    follow: bool = typer.Option(False, "--follow", "-f", help="Follow log output"),
    lines: int = typer.Option(50, "--lines", "-n", min=0, help="Number of lines to show"),
    all_lines: bool = typer.Option(False, "--all", "-a", help="Show full log"),
    json_output: bool = typer.Option(False, "--json", help="Raw JSONL output"),
    run_id: str = typer.Option("", "--run", "-r", help="Specific run ID"),
) -> None:
    """View logs from a DimOS run."""
    from dimos.core.log_viewer import follow_log, format_line, read_log, resolve_log_path

    include_legacy = "domain_id" not in global_config.model_fields_set
    path = resolve_log_path(
        run_id,
        domain_id=global_config.domain_id,
        include_legacy=include_legacy,
    )
    if not path:
        typer.echo("No log files found", err=True)
        raise typer.Exit(1)

    count = None if all_lines else lines
    if follow:
        _stop = False

        def _on_sigint(_sig: int, _frame: object) -> None:
            nonlocal _stop
            _stop = True

        prev = signal.signal(signal.SIGINT, _on_sigint)
        try:
            for line in follow_log(path, stop=lambda: _stop, count=count):
                typer.echo(format_line(line, json_output=json_output))
        finally:
            signal.signal(signal.SIGINT, prev)
    else:
        for line in read_log(path, count):
            typer.echo(format_line(line, json_output=json_output))


def restart(
    force: bool = typer.Option(False, "--force", "-f", help="Force kill before restarting"),
) -> None:
    """Restart the running DimOS instance for the active domain with the same arguments."""
    include_legacy = "domain_id" not in global_config.model_fields_set
    entry = get_most_recent(
        alive_only=True,
        domain_id=global_config.domain_id,
        include_legacy=include_legacy,
    )
    if not entry:
        others = list_runs(alive_only=True)
        if others:
            typer.echo(
                f"No running DimOS instance to restart in domain {global_config.domain_id!r}. "
                "Pass --domain-id <domain> to restart another run:",
                err=True,
            )
            _print_other_domain_runs(others, err=True)
        else:
            typer.echo("No running DimOS instance to restart", err=True)
        raise typer.Exit(1)

    if not entry.original_argv:
        typer.echo("Cannot restart: run entry missing original command", err=True)
        raise typer.Exit(1)

    # Reuse the running console script, including user installs outside the venv.
    # Switching a console script to python -m would let cwd shadow its package.
    script = Path(sys.argv[0]).absolute()
    if script.name == "dimos":
        if not script.is_file():
            typer.echo(f"Cannot restart: current CLI script is missing: {script}", err=True)
            raise typer.Exit(1)
        command = [sys.executable, str(script)]
    else:
        # A CLI started with python -m already uses module lookup.
        command = [sys.executable, "-m", "dimos.cli.entry"]
    argv = [*command, *entry.original_argv[1:]]

    typer.echo(f"Restarting {entry.run_id} ({entry.blueprint})...")
    msg, ok = stop_entry(entry, force=force)
    typer.echo(f"  {msg}", err=not ok)
    if not ok:
        raise typer.Exit(1)

    # After SIGKILL the watchdog may still be stopping hardware in the old workers.
    deadline = time.monotonic() + RUN_SHUTDOWN_TIMEOUT
    while entry.is_alive() or has_run_processes(entry.run_id):
        if time.monotonic() >= deadline:
            typer.echo(f"Cannot restart: processes from {entry.run_id} are still running", err=True)
            raise typer.Exit(1)
        time.sleep(0.1)

    # Preserve the run's original working directory and domain ID so restarting from
    # another directory never moves the stack onto the caller's directory domain.
    if entry.cwd and Path(entry.cwd).is_dir():
        os.chdir(entry.cwd)
    if entry.has_automatic_domain:
        set_domain_env(os.environ, None)
    elif entry.domain_id is not None and not _argv_has_domain_flag(entry.original_argv):
        set_domain_env(os.environ, entry.domain_id)

    typer.echo(f"  Running: {' '.join(argv)}")
    try:
        os.execv(argv[0], argv)
    except OSError as exc:
        typer.echo(f"Error: failed to restart — {exc}", err=True)
        raise typer.Exit(1)
