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

"""DataPrep build orchestration — the impure layer over `core.py`.

`run_dataprep` (build) and `inspect_dataset` (read-back) own the I/O and side
effects — open/close the store, drive the writer/reader, emit logs, write
files; they compose the pure helpers in `core.py` and the per-format
readers/writers. Built-in workflows expose it through `dimos imitation`.
"""

from __future__ import annotations

from collections.abc import Iterator
from itertools import chain
import json
from pathlib import Path
import shutil
from typing import Any, Literal

from dimos.imitation.dataprep.core import (
    get_writer,
    inspect_episode_quality,
    inspect_episodes,
    iter_episode_samples,
)
from dimos.imitation.dataprep.formats.hdf5 import writer as hdf5
from dimos.imitation.dataprep.formats.lerobot.features import canonical_feature_names
from dimos.imitation.dataprep.formats.lerobot.publication import staged_dataset
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    Episode,
    EpisodeExtractor,
    EpisodeQualityReport,
    Sample,
    Writer,
)
from dimos.memory.store.base import Store
from dimos.memory.store.mcap import McapStore
from dimos.memory.store.sqlite import SqliteStore
from dimos.utils.logging_config import setup_logger

logger = setup_logger()
_SIDECAR_SUFFIX = ".dimos_meta.json"


def _open_recording(path: str | Path) -> Store:
    """Open a native collection artifact through its read-only Store interface."""
    source = Path(path)
    if source.suffix == ".db":
        return SqliteStore(path=str(source), read_only=True)
    if source.suffix == ".mcap":
        return McapStore(path=str(source), decode_metadata=True)
    raise ValueError(f"Unsupported recording {str(source)!r}: expected a .db or .mcap artifact")


def _sidecar_path(dataset_path: Path) -> Path:
    if dataset_path.is_dir():
        return dataset_path / "dimos_meta.json"
    return dataset_path.with_suffix(_SIDECAR_SUFFIX)


def _write_dimos_meta(
    dataset_path: Path,
    config: DataPrepConfig,
    episodes: list[Episode],
    quality_reports: list[EpisodeQualityReport],
) -> None:
    """Sidecar describing how this dataset was built, recording the obs/action
    schema alongside the dataset."""
    meta = {
        "source": config.source,
        "observation": {k: v.model_dump() for k, v in config.recording_schema.observation.items()},
        "action": {k: v.model_dump() for k, v in config.recording_schema.action.items()},
        "sync": config.recording_schema.sync.model_dump(),
        "quality": config.recording_schema.quality.model_dump(),
        "quality_reports": [report.model_dump() for report in quality_reports],
        "episodes": [
            {
                "id": e.id,
                "start_ts": e.start_ts,
                "end_ts": e.end_ts,
                "task_label": e.task_label,
                "success": e.success,
            }
            for e in episodes
        ],
        "format": config.output.format,
        "metadata": config.output.metadata,
    }
    if config.output.format == "lerobot":
        meta["feature_names"] = canonical_feature_names(
            {key: spec.dtype for key, spec in config.recording_schema.observation.items()},
            config.recording_schema.action.keys(),
        )
    with open(_sidecar_path(dataset_path), "w") as meta_file:
        json.dump(meta, meta_file, indent=2, default=str)


def _still_staged(path: Path) -> bool:
    """Return whether a staged file remains in staging; False only on ENOENT."""
    try:
        path.stat()
    except FileNotFoundError:
        return False
    return True


_BackupOutcome = Literal["rollback_unverified", "restore_failed", "restore_unverified"]


def _retain_backup(
    publication: hdf5.StagedWrite,
    backup: Path,
    meta: Path,
    error: BaseException,
    *,
    outcome: _BackupOutcome,
) -> None:
    """Keep any remaining private sidecar backup and report it without losing the cause."""
    publication.retain(backup)
    if outcome == "restore_unverified":
        action = "Could not verify restoration of previous metadata"
        location = f"check {meta} and possible backup at {backup}"
    else:
        action = (
            "Failed to restore previous metadata"
            if outcome == "restore_failed"
            else "Could not verify rollback for"
        )
        location = f"previous metadata kept at {backup}"
    message = (
        f"{action} {meta}; {publication.destination} and {meta} may no longer match; {location}"
    )
    if isinstance(error, Exception):
        raise OSError(message) from error
    logger.error("[dataprep] %s", message)


def _publish_hdf5(publication: hdf5.StagedWrite) -> None:
    """Publish the sidecar first and commit the pair with the dataset rename.

    Each replace is atomic on its own. The pair is not crash-atomic.
    """
    staged = publication.staged
    destination = publication.destination
    staged_meta = _sidecar_path(staged)
    meta = destination.parent / staged_meta.name
    previous = staged.parent / "previous.json"
    backup: Path | None = None
    if meta in publication.existing_outputs and not meta.is_symlink() and meta.is_file():
        shutil.copy2(meta, previous)
        backup = previous
    # Either file's permissions can change while serializing or copying the sidecar.
    new_meta = publication.prepare_replacement(staged_meta, meta, backup=previous)
    if new_meta is not None:
        backup = None
    new_dataset = publication.prepare_replacement(staged, destination)
    publication.check_before_publish(new_meta, new_dataset)
    meta_moved = False
    dataset_moved = False
    try:
        staged_meta.replace(meta)
        meta_moved = True
        staged.replace(destination)
        dataset_moved = True
    except BaseException:
        if dataset_moved:
            raise
        restore_attempted = False
        try:
            # A rename can succeed before Python raises on return. Only check
            # the one rename whose outcome is not already known.
            only_meta_moved = (
                _still_staged(staged) if meta_moved else not _still_staged(staged_meta)
            )
            if only_meta_moved:
                if backup is not None:
                    restore_attempted = True
                    backup.replace(meta)
                else:
                    meta.unlink()
        except BaseException as rollback_error:
            if backup is not None:
                cause: BaseException = rollback_error
                outcome: _BackupOutcome = "rollback_unverified"
                still_present = True
                if restore_attempted:
                    try:
                        still_present = _still_staged(backup)
                    except BaseException as check_error:
                        outcome = "restore_unverified"
                        if not isinstance(check_error, Exception):
                            _retain_backup(publication, backup, meta, check_error, outcome=outcome)
                            raise
                        if isinstance(rollback_error, Exception):
                            cause = check_error
                    else:
                        outcome = "restore_failed"
                if still_present:
                    _retain_backup(publication, backup, meta, cause, outcome=outcome)
            raise
        raise


def run_dataprep(config: DataPrepConfig, *, writer: Writer | None = None) -> Path:
    """Build a dataset from a recording and return the dataset path.

    Opens the source store, extracts episodes, streams samples through the
    configured format writer, and writes `dimos_meta.json`. Synchronous —
    raises on failure so the caller owns the exit code.
    """
    shared = set(config.recording_schema.observation) & set(config.recording_schema.action)
    if shared:
        raise ValueError(
            f"observation and action share feature name(s) {sorted(shared)}; "
            f"give each a distinct key (they may still map to the same stream)."
        )

    logger.info(
        "[dataprep] starting build  source=%s  extractor=%s  output=%s",
        config.source,
        config.recording_schema.episodes.extractor,
        config.output.path,
    )
    store = _open_recording(config.source)
    try:
        stream_names = store.list_streams()
        logger.info("[dataprep] streams in source: %s", stream_names)
        episode_config = config.recording_schema.episodes
        if (
            episode_config.extractor == "episode_status"
            and episode_config.status_stream not in stream_names
        ):
            raise RuntimeError(
                f"No saved episodes in {config.source!r}. "
                f"Episode status stream {episode_config.status_stream!r} is missing."
            )
        episode_report = inspect_episodes(store, episode_config)
        all_eps = episode_report.episodes
        successful = [e for e in all_eps if e.success]
        logger.info(
            "[dataprep] episodes extracted: %d total / %d successful",
            len(all_eps),
            len(successful),
        )

        if not successful:
            if episode_config.extractor == "episode_status":
                raise RuntimeError(
                    f"No saved episodes in {config.source!r}. "
                    f"0 saved, {len(all_eps)} discarded, {len(episode_report.incomplete)} incomplete. "
                    "Finish and save at least one episode before preparing the dataset."
                )
            raise RuntimeError(
                f"No successful episodes extracted from {config.source!r} "
                f"using extractor={episode_config.extractor!r}. "
                "No episode ranges were configured."
            )

        obs_keys = set(config.recording_schema.observation)
        action_keys = set(config.recording_schema.action)
        streams = {**config.recording_schema.observation, **config.recording_schema.action}
        logger.info(
            "[dataprep] obs streams=%s  action streams=%s  sync=%s",
            sorted(obs_keys),
            sorted(action_keys),
            config.recording_schema.sync.model_dump(),
        )
        selected_writer = writer or get_writer(config.output.format)
        quality_reports = [
            inspect_episode_quality(
                store,
                episode,
                streams,
                config.recording_schema.sync,
                config.recording_schema.quality,
            )
            for episode in successful
        ]
        valid_ids = {report.episode_id for report in quality_reports if report.valid}
        valid_episodes = [episode for episode in successful if episode.id in valid_ids]
        for report in quality_reports:
            if not report.valid:
                logger.warning(
                    "[dataprep] excluding episode %s: %s",
                    report.episode_id,
                    "; ".join(report.rejection_reasons),
                )
        if not valid_episodes:
            reasons = {report.episode_id: report.rejection_reasons for report in quality_reports}
            raise RuntimeError(f"All saved episodes failed dataset validation: {reasons}")
        # fps drives written timestamps + video rate, so tie it to the resample
        # rate; an explicit metadata.fps still wins.
        feature_schema = {
            **{
                key: value.model_dump()
                for key, value in config.recording_schema.observation.items()
            },
            **{key: value.model_dump() for key, value in config.recording_schema.action.items()},
            "complementary_info.is_filled": {
                "dtype": "bool",
                "shape": [1],
                "names": ["is_filled"],
            },
        }
        output = config.output.model_copy(
            update={
                "metadata": {
                    **config.output.metadata,
                    "feature_schema": feature_schema,
                }
            }
        )
        if config.recording_schema.sync.rate_hz > 0 and "fps" not in output.metadata:
            output = output.model_copy(
                update={
                    "metadata": {**output.metadata, "fps": config.recording_schema.sync.rate_hz}
                }
            )
        logger.info("[dataprep] writing %s dataset to %s", config.output.format, output.path)

        samples_seen = 0
        episodes_done = 0
        total = len(valid_episodes)
        produced: list[Episode] = []  # episodes that yielded ≥1 sample

        def _all_samples() -> Iterator[Sample]:
            nonlocal samples_seen, episodes_done
            for ep in valid_episodes:
                before = samples_seen
                for sample in iter_episode_samples(
                    store=store,
                    episode=ep,
                    streams=streams,
                    sync=config.recording_schema.sync,
                    quality=config.recording_schema.quality,
                    obs_keys=obs_keys,
                    action_keys=action_keys,
                ):
                    samples_seen += 1
                    if samples_seen % 50 == 0:
                        logger.info(
                            "[dataprep] %.1f%%  samples=%d  ep %d/%d",
                            100.0 * episodes_done / total,
                            samples_seen,
                            episodes_done,
                            total,
                        )
                    yield sample
                if samples_seen > before:
                    produced.append(ep)
                episodes_done += 1

            if not samples_seen:
                recorded_streams = sorted({ref.stream for ref in streams.values()})
                counts = ", ".join(
                    f"{stream_name}={store.stream(stream_name).count()}"
                    for stream_name in recorded_streams
                )
                raise RuntimeError(
                    f"No synchronized samples were produced from {total} successful episode(s). "
                    f"Recorded stream counts: {counts}. Check that every configured stream records "
                    "data during each episode before changing the synchronization contract."
                )

        def write_metadata(path: Path) -> None:
            written = [
                episode.model_copy(update={"id": f"ep_{index:06d}"})
                for index, episode in enumerate(produced)
            ]
            _write_dimos_meta(path, config, written, quality_reports)

        stream = _all_samples()
        # Built-in HDF5 checks both destinations before pulling the first sample.
        # Other writers still require a nonempty stream before they are called.
        builtin_hdf5 = output.format == "hdf5" and selected_writer is hdf5.write
        if not builtin_hdf5:
            stream = chain((next(stream),), stream)
        if output.format == "lerobot":
            with staged_dataset(output.path) as staged_path:
                staged_output = output.model_copy(update={"path": staged_path})
                write_metadata(Path(selected_writer(stream, staged_output)))
            dataset_path = output.path
        elif builtin_hdf5:
            with hdf5.staged_write(stream, output, sidecar_suffix=_SIDECAR_SUFFIX) as publication:
                write_metadata(publication.staged)
                _publish_hdf5(publication)
                dataset_path = publication.requested
        else:
            # Custom writers can return their own file or directory.
            dataset_path = Path(selected_writer(stream, output))
            write_metadata(dataset_path)
        logger.info(
            "[dataprep] succeeded — wrote %d samples across %d episodes to %s",
            samples_seen,
            len(produced),
            dataset_path,
        )
        return dataset_path
    finally:
        store.stop()


def inspect_recording(
    path: Path | str,
    status_stream: str = "status",
    config: DataPrepConfig | None = None,
) -> dict[str, Any]:
    """Summarize a source recording, including an episode left open at EOF."""
    p = Path(path)
    store = _open_recording(p)
    try:
        stream_names = store.list_streams()
        stream_counts = {name: store.stream(name).count() for name in stream_names}
        if status_stream in stream_names:
            report = inspect_episodes(store, EpisodeExtractor(status_stream=status_stream))
        else:
            report = None
        episodes = report.episodes if report is not None else []
        incomplete = report.incomplete if report is not None else []
        result: dict[str, Any] = {
            "format": "recording",
            "path": str(p),
            "streams": stream_counts,
            "status_stream": status_stream if status_stream in stream_names else None,
            "episodes": len(episodes),
            "saved_episodes": sum(episode.success for episode in episodes),
            "discarded_episodes": sum(not episode.success for episode in episodes),
            "incomplete_episodes": [episode.model_dump() for episode in incomplete],
        }
        if config is not None:
            streams = {**config.recording_schema.observation, **config.recording_schema.action}
            result["quality"] = [
                inspect_episode_quality(
                    store,
                    episode,
                    streams,
                    config.recording_schema.sync,
                    config.recording_schema.quality,
                ).model_dump()
                for episode in episodes
                if episode.success
            ]
        return result
    finally:
        store.stop()


def inspect_dataset(path: Path | str) -> dict[str, Any]:
    """Summarize a source recording or built dataset.

    Recordings report stream and episode counts plus any episode left open at
    EOF. Built datasets report feature shapes/dtypes, frame counts, and shape
    uniformity. The format is detected from the path.
    """
    p = Path(path)
    if p.suffix in {".db", ".mcap"}:
        return inspect_recording(p)
    if p.suffix in (".h5", ".hdf5"):
        from dimos.imitation.dataprep.formats.hdf5.reader import inspect

        return inspect(p)
    if (p / "meta" / "info.json").exists():
        from dimos.imitation.dataprep.formats.lerobot.adapter import inspect_lerobot_dataset

        return inspect_lerobot_dataset(p)
    raise ValueError(
        f"Cannot detect data format at {p}: expected a recording .db/.mcap, "
        "a .hdf5 file, or a lerobot directory with meta/info.json."
    )
