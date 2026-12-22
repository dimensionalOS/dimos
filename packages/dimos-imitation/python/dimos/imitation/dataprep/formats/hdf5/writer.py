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

"""HDF5 dataset writer.

Single ``.hdf5`` file with one group per episode plus a stats group.
Layout::

    <output.path>.hdf5            (or output.path.<format> if a dir was given)
        /                         attrs: codebase_version, robot, fps,
                                         num_episodes, num_frames, num_tasks
        /tasks                    attrs: task_<i> = "<description>"
        /stats/<feature>          attrs: count + datasets mean/std/min/max[/q01/q99]
        /episodes/episode_NNNNNN
            timestamp             (T,)            float32
            <obs_key>             (T, ...)        as recorded
            <action_key>          (T, ...)        as recorded
            complementary_info/<key> (T, ...)    conversion metadata
                                  attrs: length, start_ts, task_index

This is the ACT-original style adapted to one file with multiple episodes.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass, field
import enum
import errno
import os
from pathlib import Path
import shutil
import stat
import sys
from tempfile import mkdtemp
from typing import TYPE_CHECKING, Any, Literal
from uuid import uuid4

import numpy as np
from numpy.typing import NDArray

from dimos.imitation.dataprep.formats._stats import stats_from_metadata
from dimos.imitation.dataprep.schema import (
    DEFAULT_FPS,
    OutputConfig,
    Sample,
)

if TYPE_CHECKING:
    import h5py

if os.name == "posix":
    import fcntl

if sys.platform == "darwin":
    import ctypes
    import grp
    import pwd

    # Darwin <sys/acl.h>
    _ACL_LAST_ENTRY = -2
    _ACL_EXTENDED_ALLOW = 1
    _ACL_EXTENDED_DENY = 2
    _ACL_ENTRY_FILE_INHERIT = 0x20
    _ACL_ENTRY_DIRECTORY_INHERIT = 0x40
    _ACL_ENTRY_LIMIT_INHERIT = 0x80
    _ACL_ENTRY_ONLY_INHERIT = 0x100
    _ACL_DELETE_CHILD = 0x40
    # Cleaning the staging directory also needs list, search, delete, readattr and readsecurity.
    _ACL_CLEANUP = _ACL_DELETE_CHILD | 0x02 | 0x08 | 0x10 | 0x80 | 0x800
    # Darwin <membership.h> and well-known contextual ACL group IDs/UUIDs.
    _ID_TYPE_UID = 0
    _ID_TYPE_GID = 1
    _DARWIN_CONTEXT_GIDS = frozenset((10, 12, 16))  # owner, everyone, group
    _DARWIN_CONTEXT_UUIDS = frozenset(
        (
            bytes.fromhex("abcdefabcdefabcdefabcdef0000000a"),  # owner
            bytes.fromhex("abcdefabcdefabcdefabcdef0000000c"),  # everyone
            bytes.fromhex("abcdefabcdefabcdefabcdef00000010"),  # group
        )
    )
    _QUARANTINE_XATTR = b"com.apple.quarantine"

    _APPEND_ONLY_FLAGS = stat.UF_APPEND | stat.SF_APPEND

    _libc = ctypes.CDLL(None, use_errno=True)
    _libc.acl_get_fd.restype = ctypes.c_void_p
    _libc.acl_get_qualifier.restype = ctypes.c_void_p
    _libc.fgetxattr.argtypes = [
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.c_uint32,
        ctypes.c_int,
    ]
    _libc.fgetxattr.restype = ctypes.c_ssize_t
    _libc.fsetxattr.argtypes = [
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.c_uint32,
        ctypes.c_int,
    ]
    _libc.fsetxattr.restype = ctypes.c_int
    _libc.fremovexattr.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
    _libc.fremovexattr.restype = ctypes.c_int
    _libc.mbr_uid_to_uuid.argtypes = [ctypes.c_uint32, ctypes.c_void_p]
    _libc.mbr_uid_to_uuid.restype = ctypes.c_int
    _libc.mbr_uuid_to_id.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint32),
        ctypes.POINTER(ctypes.c_int),
    ]
    _libc.mbr_uuid_to_id.restype = ctypes.c_int
    _libc.mbr_check_membership.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_int),
    ]
    _libc.mbr_check_membership.restype = ctypes.c_int

_ACCESS_ACL = "system.posix_acl_access"


class _XattrState(enum.Enum):
    UNSUPPORTED = "unsupported"


class _DarwinXattrSupport:
    """Track whether Darwin xattr queries uniformly report support or ENOTSUP."""

    def __init__(self) -> None:
        self.supported: bool | None = None
        self._unsupported_path: Path | None = None

    @property
    def allow_unsupported(self) -> bool:
        return self.supported is not True

    def record(self, path: Path, quarantine: bytes | _XattrState | None) -> None:
        if quarantine is _XattrState.UNSUPPORTED:
            if self.supported is True:
                raise OSError(errno.ENOTSUP, os.strerror(errno.ENOTSUP), path)
            self.supported = False
            if self._unsupported_path is None:
                self._unsupported_path = path
            return
        if self.supported is False:
            raise OSError(
                errno.ENOTSUP,
                os.strerror(errno.ENOTSUP),
                self._unsupported_path or path,
            )
        self.supported = True


class _Hdf5Writer:
    """Streaming writer for the single-file multi-episode HDF5 layout.

    Append each sample, flush at episode boundaries and at the end, then
    finalize the metadata before the caller closes the file.
    """

    def __init__(self, output: OutputConfig, h5: h5py.File) -> None:
        self.output = output
        self.stats = stats_from_metadata(output.metadata)
        self.fps = float(output.metadata.get("fps", DEFAULT_FPS))

        self.tasks_index: dict[str, int] = {}
        self.total_frames = 0

        # Per-episode buffers — flushed at episode boundary.
        self.cur_id: str | None = None
        self.cur_idx = 0
        self.cur_task: str | None = None
        self.cur_start_ts: float | None = None
        self.buf_ts: list[float] = []
        self.buf_obs: dict[str, list[NDArray[Any]]] = {}
        self.buf_act: dict[str, list[NDArray[Any]]] = {}
        self.buf_info: dict[str, list[NDArray[Any]]] = {}

        self._h5 = h5
        self._episodes_g = self._h5.create_group("episodes")

    def append(self, sample: Sample) -> None:
        """Ingest one sample: roll over the episode if needed, then buffer the
        timestamp + obs/action frames and update stats."""
        if sample.episode_id != self.cur_id:
            if self.flush_episode():
                self.cur_idx += 1
            self.cur_id = sample.episode_id
            self.cur_start_ts = float(sample.ts)
            task_label = sample.task_label or self.output.metadata.get("default_task_label", "task")
            if not isinstance(task_label, str) or not task_label.strip():
                raise ValueError("every HDF5 frame requires an episode task label")
            self.cur_task = task_label
            if self.cur_task not in self.tasks_index:
                self.tasks_index[self.cur_task] = len(self.tasks_index)

        self.buf_ts.append(float(sample.ts) - (self.cur_start_ts or 0.0))
        for k, v in sample.observation.items():
            a = np.asarray(v)
            self.buf_obs.setdefault(k, []).append(a)
            self.stats.update(f"observation.{k}", a)
        for k, v in sample.action.items():
            a = np.asarray(v)
            self.buf_act.setdefault(k, []).append(a)
            self.stats.update(f"action.{k}", a)
        for k, v in sample.complementary_info.items():
            self.buf_info.setdefault(k, []).append(np.asarray(v))
        self.total_frames += 1

    def flush_episode(self) -> bool:
        """Write the buffered episode as an ``episodes/episode_NNNNNN`` group.
        Returns False (and does nothing) when the buffer is empty."""
        if not self.buf_ts:
            return False
        ep = self._episodes_g.create_group(f"episode_{self.cur_idx:06d}")
        ep.attrs["length"] = len(self.buf_ts)
        ep.attrs["start_ts"] = float(self.cur_start_ts or 0.0)
        if self.cur_task is None:
            raise RuntimeError("buffered episode has no task")
        ep.attrs["task_index"] = self.tasks_index[self.cur_task]
        ep.create_dataset("timestamp", data=np.asarray(self.buf_ts, dtype=np.float32))
        for k, frames in self.buf_obs.items():
            arr = np.stack(frames, axis=0)
            # arr is time-stacked (T, …); an image is therefore ndim >= 3
            # here (2D grayscale → (T, H, W)), low-dim → (T, D).
            is_image = arr.ndim >= 3
            ep.create_dataset(
                f"observation/{k}",
                data=arr,
                compression="gzip" if is_image else None,
                compression_opts=4 if is_image else None,
            )
        for k, frames in self.buf_act.items():
            ep.create_dataset(f"action/{k}", data=np.stack(frames, axis=0))
        for k, frames in self.buf_info.items():
            ep.create_dataset(f"complementary_info/{k}", data=np.stack(frames, axis=0))
        self.buf_ts.clear()
        self.buf_obs.clear()
        self.buf_act.clear()
        self.buf_info.clear()
        return True

    def finalize(self) -> None:
        """Write the root attrs and tasks/stats groups."""
        h5 = self._h5
        h5.attrs["codebase_version"] = "dimos-v1"
        h5.attrs["robot"] = self.output.metadata.get("robot", "unknown")
        h5.attrs["fps"] = self.fps
        h5.attrs["num_episodes"] = len(self._episodes_g)
        h5.attrs["num_frames"] = self.total_frames
        h5.attrs["num_tasks"] = len(self.tasks_index)

        tasks_g = h5.create_group("tasks")
        for task, idx in self.tasks_index.items():
            tasks_g.attrs[f"task_{idx}"] = task

        stats_g = h5.create_group("stats")
        for name, entry in self.stats.finalize().items():
            g = stats_g.create_group(name)
            g.attrs["count"] = entry["count"]
            for k in ("mean", "std", "min", "max", "q01", "q99"):
                if k in entry and entry[k] is not None:
                    g.create_dataset(k, data=np.asarray(entry[k], dtype=np.float64))


def _is_open_in_hdf5(fd: int) -> bool:
    """Check live handles even when HDF5 file locking is disabled."""
    # Keep h5py optional for other formats.
    from h5py import h5f, h5fd, h5i, h5t

    # A dataset can outlive its File. Transient datatypes have no owning file.
    for obj in h5f.get_obj_ids():
        if isinstance(obj, h5t.TypeID) and not obj.committed():
            continue
        file_id = h5i.get_file_id(obj)
        # SEC2 returns a POSIX descriptor. Other drivers may return pointers.
        if file_id.get_access_plist().get_driver() != h5fd.SEC2:
            continue
        if os.path.sameopenfile(fd, file_id.get_vfd_handle()):
            return True
    return False


if sys.platform == "darwin":

    def _darwin_principal_applies(principal: bytes) -> bool:
        """Return False only when a Darwin ACL principal is demonstrably unrelated to the caller."""
        if len(principal) != 16 or principal in _DARWIN_CONTEXT_UUIDS:
            return True
        effective_uid = os.geteuid()
        try:
            pwd.getpwuid(effective_uid)
        except KeyError:
            return True
        caller = (ctypes.c_char * 16)()
        if _libc.mbr_uid_to_uuid(effective_uid & 0xFFFFFFFF, caller) != 0:
            return True
        if principal == caller.raw:
            return True
        target = (ctypes.c_char * 16).from_buffer_copy(principal)
        principal_id = ctypes.c_uint32()
        id_type = ctypes.c_int()
        if _libc.mbr_uuid_to_id(target, ctypes.byref(principal_id), ctypes.byref(id_type)) != 0:
            return True
        if id_type.value == _ID_TYPE_UID:
            if principal_id.value in {effective_uid & 0xFFFFFFFF, os.getuid() & 0xFFFFFFFF}:
                return True
            try:
                pwd.getpwuid(principal_id.value)
            except KeyError:
                return True
        elif id_type.value == _ID_TYPE_GID:
            caller_gids = {gid & 0xFFFFFFFF for gid in (os.getgid(), os.getegid(), *os.getgroups())}
            if principal_id.value in caller_gids or principal_id.value in _DARWIN_CONTEXT_GIDS:
                return True
            try:
                grp.getgrgid(principal_id.value)
            except KeyError:
                return True
        else:
            return True
        is_member = ctypes.c_int(1)
        if _libc.mbr_check_membership(caller, target, ctypes.byref(is_member)) != 0:
            return True
        return bool(is_member.value)

    def _darwin_quarantine(
        path: Path,
        *,
        fd: int | None = None,
        allow_unsupported: bool = False,
    ) -> bytes | _XattrState | None:
        """Read com.apple.quarantine without following symlinks, or None if absent."""
        owned = fd is None
        target = os.open(path, os.O_EVTONLY | os.O_NOFOLLOW) if fd is None else fd
        try:
            for attempt in range(8):
                ctypes.set_errno(0)
                size = _libc.fgetxattr(target, _QUARANTINE_XATTR, None, 0, 0, 0)
                if size < 0:
                    error_number = ctypes.get_errno()
                    if error_number == errno.ENOATTR:
                        return None
                    if allow_unsupported and attempt == 0 and error_number == errno.ENOTSUP:
                        return _XattrState.UNSUPPORTED
                    raise OSError(error_number, os.strerror(error_number), path)
                if size == 0:
                    return b""
                buffer = ctypes.create_string_buffer(size)
                ctypes.set_errno(0)
                read = _libc.fgetxattr(target, _QUARANTINE_XATTR, buffer, size, 0, 0)
                if read >= 0:
                    return buffer.raw[:read]
                error_number = ctypes.get_errno()
                if error_number == errno.ERANGE:
                    continue
                if error_number == errno.ENOATTR:
                    return None
                raise OSError(error_number, os.strerror(error_number), path)
            raise OSError(errno.ERANGE, os.strerror(errno.ERANGE), path)
        finally:
            if owned:
                os.close(target)

    def _set_darwin_quarantine(path: Path, value: bytes | None) -> None:
        """Apply or remove com.apple.quarantine without copying unrelated extended attributes."""
        fd = os.open(path, os.O_EVTONLY | os.O_NOFOLLOW)
        try:
            ctypes.set_errno(0)
            if value is None:
                if _libc.fremovexattr(fd, _QUARANTINE_XATTR, 0) < 0:
                    error_number = ctypes.get_errno()
                    if error_number != errno.ENOATTR:
                        raise OSError(error_number, os.strerror(error_number), path)
            elif _libc.fsetxattr(fd, _QUARANTINE_XATTR, value, len(value), 0, 0) < 0:
                error_number = ctypes.get_errno()
                raise OSError(error_number, os.strerror(error_number), path)
        finally:
            os.close(fd)

    def _check_darwin_acl(
        path: Path, role: Literal["file", "parent", "staging", "new"]
    ) -> dict[bytes, int]:
        """Check access and collect denied file permissions by principal UUID."""
        # COPYFILE_CHECK also reports quarantine. Query the open object's ACL directly
        # so ENOENT means no ACL and cannot mask a missing path.
        fd = os.open(path, os.O_EVTONLY | os.O_NOFOLLOW)
        try:
            if role == "staging" and os.fstat(fd).st_mode & 0o077:
                raise PermissionError(f"Staging directory is not private: {path}")
            if role == "parent" and os.fstat(fd).st_flags & _APPEND_ONLY_FLAGS:
                raise PermissionError(
                    f"Append-only directory {path} may prevent rollback or staging cleanup"
                )
            ctypes.set_errno(0)
            acl = ctypes.c_void_p(_libc.acl_get_fd(fd))
        finally:
            os.close(fd)
        if not acl:
            error_number = ctypes.get_errno()
            if error_number == errno.ENOENT:
                return {}
            raise OSError(error_number, os.strerror(error_number), path)

        try:
            if role == "file":
                raise PermissionError(f"Cannot preserve the extended ACL on {path}")
            # Darwin reports EINVAL both at the end and for invalid entries.
            last = ctypes.c_void_p()
            if _libc.acl_get_entry(acl, _ACL_LAST_ENTRY, ctypes.byref(last)) or not last:
                raise PermissionError(f"Cannot read the ACL on {path}")
            denied: dict[bytes, int] = {}
            entry = ctypes.c_void_p()
            tag = ctypes.c_int()
            index = 0
            while entry.value != last.value:
                if (
                    _libc.acl_get_entry(acl, index, ctypes.byref(entry))
                    or not entry
                    or _libc.acl_get_tag_type(entry, ctypes.byref(tag))
                ):
                    raise PermissionError(f"Cannot read the ACL on {path}")
                index += 1
                if role == "parent" and tag.value == _ACL_EXTENDED_ALLOW:
                    continue
                if tag.value != _ACL_EXTENDED_DENY:
                    raise PermissionError(f"Cannot stage privately under the ACL on {path}")
                if role == "staging":
                    continue
                qualifier = ctypes.c_void_p(_libc.acl_get_qualifier(entry))
                if not qualifier:
                    raise PermissionError(f"Cannot read the ACL on {path}")
                try:
                    principal = ctypes.string_at(qualifier, 16)
                finally:
                    _libc.acl_free(qualifier)
                mask = _file_deny_mask(path, entry, principal, role)
                if not mask:
                    continue
                denied[principal] = denied.get(principal, 0) | mask
            return denied
        finally:
            _libc.acl_free(acl)

    def _file_deny_mask(
        path: Path, entry: ctypes.c_void_p, principal: bytes, role: Literal["parent", "new"]
    ) -> int:
        """Return the rights denied to a new file, checking rollback and cleanup on its parent."""
        flags = ctypes.c_void_p()
        permissions = ctypes.c_uint64()
        if (
            _libc.acl_get_flagset_np(entry, ctypes.byref(flags))
            or not flags
            or _libc.acl_get_permset_mask_np(entry, ctypes.byref(permissions))
        ):
            raise PermissionError(f"Cannot read the ACL on {path}")
        if role == "new":
            if _libc.acl_get_flag_np(flags, _ACL_ENTRY_ONLY_INHERIT):
                raise PermissionError(f"Cannot verify an active deny in the ACL on {path}")
            return permissions.value

        files = _libc.acl_get_flag_np(flags, _ACL_ENTRY_FILE_INHERIT)
        directories = _libc.acl_get_flag_np(flags, _ACL_ENTRY_DIRECTORY_INHERIT)
        if files < 0 or directories < 0:
            raise PermissionError(f"Cannot read the ACL on {path}")
        if files and (not directories or _libc.acl_get_flag_np(flags, _ACL_ENTRY_LIMIT_INHERIT)):
            raise PermissionError(f"Staging would bypass a file ACL on {path}")
        # Even a non-inheriting deny can prevent removing a new sidecar or staging directory.
        required = _ACL_CLEANUP if directories else _ACL_DELETE_CHILD
        if permissions.value & required and _darwin_principal_applies(principal):
            raise PermissionError(f"ACL on {path} may prevent rollback or staging cleanup")
        return permissions.value if files else 0


def check_output_directory(parent: Path, *new_files: Path | None) -> None:
    """Check before staging and again before the first rename, as caller code can change access."""
    if sys.platform == "darwin":
        required = _check_darwin_acl(parent, "parent")
        for staged in new_files:
            if staged is None:
                continue
            # Rename doesn't inherit rules added after the staging directory was created.
            actual = _check_darwin_acl(staged, "new")
            if any(mask & ~actual.get(principal, 0) for principal, mask in required.items()):
                raise PermissionError(f"Staging would bypass a file ACL on {parent}")
    staged_files = [staged for staged in new_files if staged is not None]
    if not staged_files:
        return
    # Rename keeps the staged group. Setgid, mount options and later changes decide which group a
    # new file gets here, so create an entry to see.
    probe = Path(mkdtemp(prefix=".hdf5-", dir=parent))
    try:
        expected_gid = probe.lstat().st_gid
    finally:
        probe.rmdir()
    for staged in staged_files:
        actual_gid = staged.lstat().st_gid
        if actual_gid != expected_gid:
            raise PermissionError(
                f"Cannot preserve expected group {expected_gid} "
                f"for new file {parent / staged.name} (got {actual_gid})"
            )


def _access_acl(path: Path) -> bytes | None:
    """Read Linux POSIX ACLs. Refuse ACLs we can't reproduce on replacement and rollback."""
    if sys.platform == "darwin":
        _check_darwin_acl(path, "file")
        return None
    if sys.platform != "linux" or not hasattr(os, "getxattr"):
        raise PermissionError(f"Cannot check access ACLs on {path}")
    try:
        return os.getxattr(path, _ACCESS_ACL)
    except OSError as error:
        if error.errno != errno.ENODATA:
            raise
        return None


def _new_file_access(path: Path) -> tuple[int, bytes | _XattrState | None]:
    """Keep unsupported ACLs distinct from a supported filesystem reporting no ACL."""
    mode = path.lstat().st_mode
    if not hasattr(os, "getxattr"):
        return mode, _XattrState.UNSUPPORTED
    try:
        return mode, _access_acl(path)
    except OSError as error:
        if error.errno not in (errno.ENOTSUP, errno.EOPNOTSUPP):
            raise
        return mode, _XattrState.UNSUPPORTED


def _probe_linux_access(parent: Path) -> tuple[int, bytes | _XattrState | None]:
    # HDF5 and open(..., "w") both request 0666. Let creation apply the current default
    # ACL or umask. Rename keeps the staging directory's inheritance instead.
    probe = parent / f".hdf5-{uuid4().hex}"
    with probe.open("xb") as empty:
        access = None
        try:
            access = _new_file_access(probe)
            return access
        finally:
            # Retry cleanup once, retaining the open file's identity across close.
            # A failed access check takes precedence over any cleanup failure.
            identity = None
            first_error = None
            for attempt in range(2):
                try:
                    if identity is None:
                        identity = os.fstat(empty.fileno())
                    empty.close()  # Some mounts refuse to unlink an open file.
                    if not os.path.samestat(probe.lstat(), identity):
                        raise FileExistsError(f"Permission probe was replaced: {probe}")
                    probe.unlink()
                    break
                except BaseException as error:
                    if attempt == 0:
                        first_error = error
                    if isinstance(error, (FileExistsError, FileNotFoundError)):
                        break
            if access is not None and first_error is not None:
                raise first_error


def _check_destination(
    destination: Path, *, xattr_support: _DarwinXattrSupport, new_only: bool = False
) -> tuple[os.stat_result, bytes | None, bytes | _XattrState | None] | None:
    """Return the access metadata of a writable regular file, or None for a new output."""
    try:
        metadata = destination.lstat()
    except FileNotFoundError:
        return None
    if new_only:
        raise FileExistsError(f"Refusing to replace {destination}: path appeared during export")
    mode = metadata.st_mode
    if not stat.S_ISREG(mode):
        raise FileExistsError(f"Refusing to replace {destination}: expected a regular file")
    if not mode & 0o222:
        raise PermissionError(f"Refusing to replace read-only file {destination}")
    # Check access and locks without parsing a potentially damaged export.
    with destination.open("r+b") as existing:
        if _is_open_in_hdf5(existing.fileno()):
            raise OSError(f"Refusing to replace {destination}: file is already open")
        if os.name == "posix":
            fcntl.flock(existing, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if metadata.st_uid != os.geteuid():
                raise PermissionError(f"Refusing to change the owner of {destination}")
            if mode & (stat.S_ISUID | stat.S_ISGID):
                raise PermissionError(f"Refusing to replace set-ID file {destination}")
        acl = _access_acl(destination)
        quarantine: bytes | _XattrState | None = None
        if sys.platform == "darwin":
            quarantine = _darwin_quarantine(
                destination,
                fd=existing.fileno(),
                allow_unsupported=xattr_support.allow_unsupported,
            )
            xattr_support.record(destination, quarantine)
        return metadata, acl, quarantine


@dataclass(frozen=True)
class StagedWrite:
    """Staged HDF5 path and its destination, carrying xattr support observations."""

    staged: Path
    destination: Path
    requested: Path
    existing_outputs: frozenset[Path]
    _xattr_support: _DarwinXattrSupport
    _retained: list[Path] = field(default_factory=list)

    def retain(self, path: Path) -> None:
        """Keep one file inside the private staging directory after a failed rollback."""
        if path.parent != self.staged.parent or path.name in ("", ".", ".."):
            raise ValueError(f"Cannot retain path outside staging directory: {path}")
        if path not in self._retained:
            self._retained.append(path)

    def prepare_replacement(
        self, staged: Path, destination: Path, *, backup: Path | None = None
    ) -> Path | None:
        """Preserve access for replacements and backups, or return a new file to check inheritance."""
        access = _check_destination(
            destination,
            xattr_support=self._xattr_support,
            new_only=destination not in self.existing_outputs,
        )
        if access is None:
            if sys.platform == "darwin" and self._xattr_support.supported is False:
                observed = _darwin_quarantine(staged, allow_unsupported=True)
                self._xattr_support.record(staged, observed)
            return staged
        metadata, acl, quarantine = access
        for path in (staged, backup):
            if path is None:
                continue
            if path.stat().st_gid != metadata.st_gid:
                os.chown(path, -1, metadata.st_gid)
            path.chmod(stat.S_IMODE(metadata.st_mode))
            # A default ACL on the parent can grant access absent from the original.
            if sys.platform == "linux" and _access_acl(path) != acl:
                if acl is None:
                    os.removexattr(path, _ACCESS_ACL)
                else:
                    os.setxattr(path, _ACCESS_ACL, acl)
            if sys.platform == "darwin":
                observed = _darwin_quarantine(
                    path, allow_unsupported=self._xattr_support.allow_unsupported
                )
                self._xattr_support.record(path, observed)
                if quarantine is not _XattrState.UNSUPPORTED and observed != quarantine:
                    _set_darwin_quarantine(path, quarantine)
                    if _darwin_quarantine(path) != quarantine:
                        raise PermissionError(f"Cannot preserve access to {destination}")
            current = path.stat()
            if (
                current.st_uid != metadata.st_uid
                or current.st_gid != metadata.st_gid
                or current.st_mode != metadata.st_mode
                or _access_acl(path) != acl
            ):
                raise PermissionError(f"Cannot preserve access to {destination}")
        return None

    def check_before_publish(self, *new_files: Path | None) -> None:
        """Check inheritance, then reject outputs that appeared during the probes."""
        parent = self.destination.parent
        check_output_directory(parent, *new_files)
        if sys.platform == "linux" and any(new_files):
            expected = _probe_linux_access(parent)
            for staged in new_files:
                if staged is not None and _new_file_access(staged) != expected:
                    raise PermissionError(f"Unexpected mode or ACL for {parent / staged.name}")
        for staged in new_files:
            if staged is not None:
                target = parent / staged.name
                _check_destination(target, xattr_support=self._xattr_support, new_only=True)


def _cleanup_staging(staging: Path, retained: list[Path]) -> None:
    """Remove the staging directory, or only disposable entries when keeping a recovery file."""
    if not retained:
        shutil.rmtree(staging)
        return
    keep = {path.name for path in retained}
    try:
        entries = list(staging.iterdir())
    except OSError:
        return
    kept = False
    for entry in entries:
        if entry.name in keep:
            kept = True
            continue
        try:
            entry.unlink()
        except (IsADirectoryError, PermissionError):
            try:
                if entry.is_dir() and not entry.is_symlink():
                    shutil.rmtree(entry)
            except OSError:
                pass
        except OSError:
            pass
    if not kept:
        try:
            staging.rmdir()
        except OSError:
            pass


@contextmanager
def staged_write(
    samples: Iterator[Sample], output: OutputConfig, *, sidecar_suffix: str | None = None
) -> Iterator[StagedWrite]:
    """Yield the closed staged file, its fixed destination and the caller's logical path."""
    # h5py is optional for recording inspection and other formats.
    try:
        import h5py
    except ImportError as import_error:
        raise RuntimeError(
            "HDF5 writer requires h5py. Install with `pip install h5py`"
        ) from import_error

    requested = Path(output.path)
    if requested.suffix not in (".h5", ".hdf5"):
        requested = requested.with_suffix(".hdf5")
    # Iteration can change cwd. Resolve the parent once but never follow a final symlink.
    destination = requested.parent.resolve() / requested.name
    # The stream may close its input on exhaustion. Check before consuming it.
    xattr_support = _DarwinXattrSupport()
    outputs = {destination: _check_destination(destination, xattr_support=xattr_support)}
    if sidecar_suffix is not None:
        sidecar = destination.with_suffix(sidecar_suffix)
        outputs[sidecar] = _check_destination(sidecar, xattr_support=xattr_support)
    existing_outputs = frozenset(path for path, access in outputs.items() if access is not None)

    requested.parent.mkdir(parents=True, exist_ok=True)
    check_output_directory(destination.parent)
    # Remove directly rather than via TemporaryDirectory: CPython 3.10's onerror recurses
    # when the parent denies removing the empty staging directory.
    temporary = Path(mkdtemp(prefix=".hdf5-", dir=destination.parent))
    try:
        mode = stat.S_IMODE(temporary.lstat().st_mode)
        shared = bool(mode & 0o077)
        if shared and (sys.platform != "linux" or existing_outputs):
            raise PermissionError(f"Staging directory is not private: {temporary}")
        if mode & stat.S_IRWXU != stat.S_IRWXU:
            # A restrictive umask or default ACL can leave a private staging dir unlistable.
            expected_mode = mode | stat.S_IRWXU
            temporary.chmod(expected_mode)
            actual_mode = stat.S_IMODE(temporary.lstat().st_mode)
            # Linux clears a foreign group's setgid here. Each output's group is checked below.
            if actual_mode | (mode & stat.S_ISGID) != expected_mode:
                raise PermissionError(
                    f"Cannot set staging directory mode to {expected_mode:#o} "
                    f"(got {actual_mode:#o}): {temporary}"
                )
        if sys.platform == "darwin":
            # Inherited allow entries can override the staging directory's 0700 mode.
            _check_darwin_acl(temporary, "staging")
    except BaseException:
        try:
            temporary.rmdir()
        except OSError:
            pass
        raise
    retained: list[Path] = []
    try:
        # Samples may only be readable once, so first try each output's group on an empty file.
        for target, access in outputs.items():
            trial = temporary / target.name
            # A fixed-mode mount overrides both mkdir(0700) and file creation modes. Request
            # no permissions on the empty trial to distinguish it from ordinary shared staging.
            trial.touch(mode=0 if shared else 0o666, exist_ok=False)
            if shared:
                trial_mode = trial.lstat().st_mode
                if not stat.S_ISREG(trial_mode) or not stat.S_IMODE(trial_mode):
                    raise PermissionError(f"Staging directory is not private: {temporary}")
            if access is None:
                check_output_directory(target.parent, trial)
            elif trial.lstat().st_gid != access[0].st_gid:
                try:
                    os.chown(trial, -1, access[0].st_gid)
                except OSError as error:
                    raise PermissionError(
                        f"Cannot preserve expected group {access[0].st_gid} for {target}"
                    ) from error
            trial.unlink()
        staged = temporary / destination.name
        with h5py.File(staged, "w") as h5:
            writer = _Hdf5Writer(output, h5)
            for sample in samples:
                writer.append(sample)
            writer.flush_episode()
            writer.finalize()
        yield StagedWrite(
            staged=staged,
            destination=destination,
            requested=requested,
            existing_outputs=existing_outputs,
            _xattr_support=xattr_support,
            _retained=retained,
        )
    finally:
        _cleanup_staging(temporary, retained)


def write(samples: Iterator[Sample], output: OutputConfig) -> Path:
    """Drain `samples` into a single .hdf5 file. Returns the file path."""
    with staged_write(samples, output) as publication:
        new_dataset = publication.prepare_replacement(publication.staged, publication.destination)
        publication.check_before_publish(new_dataset)
        publication.staged.replace(publication.destination)
        return publication.requested
