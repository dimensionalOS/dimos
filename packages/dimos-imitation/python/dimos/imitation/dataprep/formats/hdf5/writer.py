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
from contextlib import contextmanager, suppress
from dataclasses import dataclass
import errno
import os
from pathlib import Path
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
    _libc.fsetxattr.argtypes = _libc.fgetxattr.argtypes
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

SIDECAR_SUFFIX = ".dimos_meta.json"
_ACCESS_ACL = "system.posix_acl_access"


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
    from h5py._objects import phil

    # Hold h5py's lock from enumeration through lookup so a concurrent close
    # cannot invalidate a listed object or its file descriptor.
    with phil:
        for obj in h5f.get_obj_ids():
            # A dataset can outlive its File. Transient datatypes have no owning file.
            if isinstance(obj, h5t.TypeID) and not obj.committed():
                continue
            file_id = obj if isinstance(obj, h5f.FileID) else h5i.get_file_id(obj)
            driver = file_id.get_access_plist().get_driver()
            if driver == h5fd.fileobj_driver:
                # h5py exposes only a display name, not the underlying descriptor.
                raise OSError(
                    "Cannot verify the path of an open HDF5 file object. "
                    "Close it or export to a new path."
                )
            if driver == h5fd.SEC2:
                if os.path.sameopenfile(fd, file_id.get_vfd_handle()):
                    return True
            else:
                # Other drivers may return pointers. Compare backing paths when present.
                with suppress(FileNotFoundError, NotADirectoryError):
                    if os.path.samestat(os.fstat(fd), os.stat(h5f.get_name(file_id))):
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

    def _darwin_quarantine(path: Path, support: set[bool]) -> bytes | None:
        """Allow ENOTSUP only if every file on this export reports it consistently."""
        fd = os.open(path, os.O_EVTONLY | os.O_NOFOLLOW)
        try:
            for _ in range(2):
                size = _libc.fgetxattr(fd, _QUARANTINE_XATTR, None, 0, 0, 0)
                error = ctypes.get_errno() if size < 0 else 0
                if error not in (0, errno.ENOATTR, errno.ENOTSUP):
                    raise OSError(error, os.strerror(error), path)
                support.add(error != errno.ENOTSUP)
                if len(support) > 1:
                    raise OSError(errno.ENOTSUP, "Inconsistent xattr support", path)
                if size < 0:
                    return None
                if not size:
                    return b""
                buffer = ctypes.create_string_buffer(size)
                read = _libc.fgetxattr(fd, _QUARANTINE_XATTR, buffer, size, 0, 0)
                if read >= 0:
                    return buffer.raw[:read]
                error = ctypes.get_errno()
                if error != errno.ERANGE:
                    raise OSError(error, os.strerror(error), path)
            raise OSError(errno.ERANGE, os.strerror(errno.ERANGE), path)
        finally:
            os.close(fd)

    def _set_darwin_quarantine(path: Path, value: bytes | None) -> None:
        fd = os.open(path, os.O_EVTONLY | os.O_NOFOLLOW)
        try:
            if value is None:
                result = _libc.fremovexattr(fd, _QUARANTINE_XATTR, 0)
            else:
                result = _libc.fsetxattr(fd, _QUARANTINE_XATTR, value, len(value), 0, 0)
            if result < 0:
                error = ctypes.get_errno()
                raise OSError(error, os.strerror(error), path)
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


def _check_directory(parent: Path, *new_files: Path) -> None:
    """Check before staging and again before the first rename, as caller code can change access."""
    if sys.platform == "darwin":
        required = _check_darwin_acl(parent, "parent")
        for staged in new_files:
            # Rename doesn't inherit rules added after the staging directory was created.
            actual = _check_darwin_acl(staged, "new")
            if any(mask & ~actual.get(principal, 0) for principal, mask in required.items()):
                raise PermissionError(f"Staging would bypass a file ACL on {parent}")
    if not new_files:
        return
    # Rename keeps the staged group. Setgid, mount options and later changes decide which group a
    # new file gets here, so create an entry to see.
    probe = Path(mkdtemp(prefix=".hdf5-", dir=parent))
    try:
        expected_gid = probe.lstat().st_gid
    finally:
        probe.rmdir()
    for staged in new_files:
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


def _new_file_access(path: Path) -> tuple[int, bytes | Literal[False] | None]:
    """Keep unsupported ACLs distinct from a supported filesystem reporting no ACL."""
    mode = path.lstat().st_mode
    if not hasattr(os, "getxattr"):
        return mode, False
    try:
        return mode, _access_acl(path)
    except OSError as error:
        if error.errno not in (errno.ENOTSUP, errno.EOPNOTSUPP):
            raise
        return mode, False


def _probe_linux_access(parent: Path) -> tuple[int, bytes | Literal[False] | None]:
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


def _existing(path: Path) -> os.stat_result | None:
    """A failed access check does not mean a file is missing."""
    try:
        return path.lstat()
    except FileNotFoundError:
        return None


def _check_destination(
    path: Path, support: set[bool], staged: Path | None = None
) -> os.stat_result | None:
    """Check before reading, then preserve the file's access on its replacement."""
    info = _existing(path)
    if info is None:
        return None
    mode = info.st_mode
    if not stat.S_ISREG(mode) or info.st_nlink != 1:
        raise FileExistsError(f"Expected an unaliased regular file: {path}")
    if not mode & 0o222:
        raise PermissionError(f"Refusing to replace read-only file {path}")
    if os.name != "posix" or info.st_uid != os.geteuid() or mode & (stat.S_ISUID | stat.S_ISGID):
        raise PermissionError(f"Cannot preserve ownership of {path}")
    if sys.platform == "darwin" and info.st_flags & _APPEND_ONLY_FLAGS:
        raise PermissionError(f"Append-only file: {path}")

    # Never parse a possibly truncated old export. HDF5 can disable its own locking.
    with path.open("r+b") as existing:
        if _is_open_in_hdf5(existing.fileno()):
            raise OSError(f"Refusing to replace {path}: file is already open")
        fcntl.flock(existing, fcntl.LOCK_EX | fcntl.LOCK_NB)
        acl = _access_acl(path)
        if sys.platform == "darwin":
            label = _darwin_quarantine(path, support)
        if staged is None:
            return info

        if staged.lstat().st_gid != info.st_gid:
            os.chown(staged, -1, info.st_gid)
        staged.chmod(stat.S_IMODE(mode))
        if sys.platform == "linux" and _access_acl(staged) != acl:
            if acl is None:
                os.removexattr(staged, _ACCESS_ACL)
            else:
                os.setxattr(staged, _ACCESS_ACL, acl)
        if sys.platform == "darwin" and _darwin_quarantine(staged, support) != label:
            _set_darwin_quarantine(staged, label)
            if _darwin_quarantine(staged, support) != label:
                raise PermissionError(f"Cannot preserve quarantine on {path}")
        current = staged.lstat()
        if (current.st_uid, current.st_gid, current.st_mode) != (
            info.st_uid,
            info.st_gid,
            mode,
        ) or _access_acl(staged) != acl:
            raise PermissionError(f"Cannot preserve access to {path}")
    return info


@dataclass
class StagedWrite:
    """Closed HDF5 file and the outputs checked before consuming its input."""

    requested: Path
    destination: Path
    staged: Path
    originals: dict[Path, os.stat_result | None]
    support: set[bool]
    closed: os.stat_result
    keep_backup: bool = False

    def prepare(self) -> None:
        """Validate both files before the first rename, including late changes in access."""
        parent = self.destination.parent
        if any(self.originals.values()):
            if self.staged.parent.lstat().st_mode & 0o077:
                raise PermissionError(f"Staging directory is not private: {self.staged.parent}")
            if sys.platform == "darwin":
                _check_darwin_acl(self.staged.parent, "staging")
        if self.staged.lstat() != self.closed:
            raise OSError(f"Staged dataset changed after close: {self.staged}")
        new = []
        for target, original in self.originals.items():
            path = self.staged.parent / target.name
            info = path.lstat()
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1 or not info.st_size:
                raise OSError(f"Incomplete or aliased staged output: {path}")
            if original is None or _check_destination(target, self.support, path) is None:
                new.append(path)
                if sys.platform == "darwin" and self.support:
                    _darwin_quarantine(path, self.support)
        _check_directory(parent, *new)
        if new and sys.platform == "linux":
            expected = _probe_linux_access(parent)
            for path in new:
                if _new_file_access(path) != expected:
                    raise PermissionError(f"Unexpected mode or ACL for {parent / path.name}")
        for target in self.originals:
            self.check_unchanged(target)

    def check_unchanged(self, target: Path) -> None:
        original = self.originals[target]
        current = _existing(target)
        if current is None and original is None:
            return
        if (
            current is None
            or original is None
            or not os.path.samestat(current, original)
            or current.st_mtime_ns != original.st_mtime_ns
            or current.st_size != original.st_size
        ):
            raise FileExistsError(f"Output changed during export: {target}")


def _prepare_staging(directory: Path, outputs: dict[Path, os.stat_result | None]) -> None:
    mode = stat.S_IMODE(directory.lstat().st_mode)
    shared = bool(mode & 0o077)
    if shared and (sys.platform != "linux" or any(outputs.values())):
        raise PermissionError(f"Staging directory is not private: {directory}")
    if mode & stat.S_IRWXU != stat.S_IRWXU:
        # chmod can clear a foreign group's setgid. Check each file's actual group below.
        expected = mode | stat.S_IRWXU
        directory.chmod(expected)
        if stat.S_IMODE(directory.lstat().st_mode) | (mode & stat.S_ISGID) != expected:
            raise PermissionError(
                f"Cannot set staging directory mode to {expected:#o}: {directory}"
            )
    if sys.platform == "darwin":
        _check_darwin_acl(directory, "staging")

    # Try the group on an empty file before consuming a one-shot iterator.
    for target, original in outputs.items():
        trial = directory / target.name
        trial.touch(mode=0 if shared else 0o666, exist_ok=False)
        info = trial.lstat()
        # Fixed-mode Linux mounts ignore both mkdir(0700) and file mode 0.
        if shared and (not stat.S_ISREG(info.st_mode) or not stat.S_IMODE(info.st_mode)):
            raise PermissionError(f"Staging directory is not private: {directory}")
        if original is None:
            _check_directory(target.parent, trial)
        elif info.st_gid != original.st_gid:
            try:
                os.chown(trial, -1, original.st_gid)
            except OSError as error:
                raise PermissionError(
                    f"Cannot preserve expected group {original.st_gid} for {target}"
                ) from error
        trial.unlink()


@contextmanager
def staged_write(
    samples: Iterator[Sample], output: OutputConfig, *, source: Path | None = None
) -> Iterator[StagedWrite]:
    """Stage a standalone dataset or a DataPrep export with its recording and sidecar."""
    try:
        import h5py
    except ImportError as error:
        raise RuntimeError("HDF5 writer requires h5py — install with `pip install h5py`") from error

    requested = Path(output.path)
    if requested.suffix not in (".h5", ".hdf5"):
        requested = requested.with_suffix(".hdf5")
    # Iteration can change cwd. Resolve the parent once but never follow a final symlink.
    destination = requested.parent.resolve() / requested.name
    targets = [destination]
    if source is not None:
        targets.insert(0, destination.with_suffix(SIDECAR_SUFFIX))
        recording = source.stat()
        for target in targets:
            existing = _existing(target)
            if existing is not None and os.path.samestat(existing, recording):
                raise FileExistsError(f"Refusing to overwrite recording {source} via {target}")
    support: set[bool] = set()
    originals = {path: _check_destination(path, support) for path in targets}
    requested.parent.mkdir(parents=True, exist_ok=True)
    _check_directory(destination.parent)
    directory = Path(mkdtemp(prefix=".hdf5-", dir=destination.parent))
    staged = directory / destination.name
    publication = None
    try:
        _prepare_staging(directory, originals)
        with h5py.File(staged, "x") as h5:
            opened = staged.lstat()
            writer = _Hdf5Writer(output, h5)
            # Standalone inputs can open the destination lazily and close it on
            # exhaustion. Recheck while suspended at yield, only for new handles.
            watch_inputs = source is None and originals[destination] is not None
            kinds = h5py.h5f.OBJ_FILE | h5py.h5f.OBJ_GROUP | h5py.h5f.OBJ_DATASET
            known_ids: set[int] = set()
            for sample in samples:
                if watch_inputs:
                    current_ids = {obj.id for obj in h5py.h5f.get_obj_ids(types=kinds)}
                    if not current_ids.issubset(known_ids):
                        _check_destination(destination, support)
                    known_ids = current_ids
                writer.append(sample)
            if not writer.total_frames:
                raise ValueError("Cannot export an empty HDF5 dataset")
            writer.flush_episode()
            writer.finalize()
        closed = staged.lstat()
        if not os.path.samestat(opened, closed):
            raise OSError(f"Staged dataset was replaced: {staged}")
        publication = StagedWrite(requested, destination, staged, originals, support, closed)
        yield publication
    except BaseException:
        # Only remove our files. A chmod failure can leave the directory unlistable.
        # During recovery, a second failure must not hide the original exception.
        for target in targets:
            with suppress(OSError):
                (directory / target.name).unlink()
        if publication is None or not publication.keep_backup:
            with suppress(OSError):
                (directory / "previous.json").unlink()
        with suppress(OSError):
            directory.rmdir()
        raise
    else:
        (directory / "previous.json").unlink(missing_ok=True)
        directory.rmdir()


def write(samples: Iterator[Sample], output: OutputConfig) -> Path:
    """Drain `samples` into a single .hdf5 file. Returns the file path."""
    with staged_write(samples, output) as publication:
        publication.prepare()
        publication.staged.replace(publication.destination)
        return publication.requested
