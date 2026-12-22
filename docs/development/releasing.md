# Releasing

How to cut a dimos release.

A release publishes the public packages to PyPI: `dimos-core` and the other folders
`packages/dimos-*/`. They share one version. The application in `packages/app/` is never
published. The whole system ships as a checkout or as the AppImage. The `dimos` project on
PyPI stays at 0.0.16.post1, its last release. Never publish a `dimos` that requires the new
packages: `pip install -U dimos` would then install `dimos-core` and delete its files with
the uninstall of the old `dimos`.

Throughout this document, replace `X.Y.Z` with the version you are releasing (e.g. `0.1.1`).

## 1. Preparing for a release

1. Check for an existing `release/*` branch on the remote (`git ls-remote --heads origin 'release/*'`, or the Branches page). If one is still around from a previous release, complete section 3 for that branch before continuing.
2. Set the version on `main` with `bin/set-version X.Y.Z`. It writes the version and the pins between the packages into every `pyproject.toml` below `packages/`, into `server.json` and into `uv.lock`. It takes only the normal form of a version, such as `0.2.0rc1` and not `0.2.0-rc.1`. Open a PR, squash-merge.
3. Check that every public package has its [publisher](#a-new-package-needs-a-publisher). A package that was never released has none.
4. Create the temporary release branch from the version-bump commit (need CI to complete on main before push will succeed):

   ```bash
   git fetch origin
   git checkout -b release/X.Y.Z origin/main
   git push -u origin release/X.Y.Z
   ```

5. Create a backport label for this release. Repo → Issues → Labels (in left sidebar) → New label, named `backport release/X.Y.Z`. (Or `gh label create "backport release/X.Y.Z" --repo dimensionalOS/dimos`.) The backport bot only runs when this label exists.
6. To backport a fix from `main`: add the `backport release/X.Y.Z` label to a PR targeting `main` (before or after merging). The backport bot will open a cherry-pick PR onto the release branch; review it and squash-merge.

## 2. Creating the release

1. Run the [release testing plan](/release/testing/README.md) on `release/X.Y.Z`. Fix the bugs it finds, or file tickets for the ones that can wait.

2. [Run](https://docs.github.com/en/actions/how-tos/manage-workflow-runs/manually-run-a-workflow#running-a-workflow) the `release` workflow on the `release/X.Y.Z` branch.
3. Monitor the CI run. When it reaches the publish job, you'll need other team members to approve the release.
4. After completion, the bot will have pushed a signed merge-back commit directly to `main`. Confirm with `git log --first-parent main -1`. The tip should be `Merge release/X.Y.Z back to main`. Then verify `vX.Y.Z` shows on https://github.com/dimensionalOS/dimos/releases and on https://pypi.org/project/dimos-core/.
5. The bot also force-pushes the `latest` branch to the release commit. Pre-releases (`a`, `b`, `rc` or `dev` versions) leave it unchanged.
6. Publishing the release starts the `appimage` workflow on the `vX.Y.Z` tag. It builds the [AppImage](/packaging/appimage/README.md) and keeps it as an artifact of its run for 14 days. A failure there does not affect the release. The workflow can be started again by hand, on the tag or on the release branch.

### What the workflow does

1. `validate` reads the version from `dimos-core` and checks that every package has it. No package of that version may be on PyPI, and the tag `vX.Y.Z` may not exist.
2. `build-packages` runs [`bin/check-packages`](/bin/check-packages). It builds the sdist and the wheel of every public package and installs each one with pip as a user does, see [what a pip user gets](/docs/development/packages.md#what-a-pip-user-gets). It also compares the wheels with the file lists of the last release, as CI does.
3. `build-astar-wheels` builds the wheels of `dimos-astar` with cibuildwheel, the only package with compiled code. One wheel per Python version for Linux x86_64, Linux aarch64 and macOS arm64. Any other platform installs from the sdist and needs a C++ compiler.
4. `publish` uploads to PyPI, one project after the other. A package comes after the packages it requires, so what is on PyPI can be installed when the upload stops half way. A test fails on another order.
5. `tag-and-release` creates the signed tag and the GitHub release. The release holds the files that are on PyPI and `wheel-files.json`, the files of each wheel. The `packages` job of CI compares the wheels of a pull request with that list.

The workflow has three options:

- `dry-run` publishes to TestPyPI and stops there. It tests the workflow. Do not install from TestPyPI. `validate` then asks TestPyPI, which keeps the files of an earlier rehearsal of the same version. A second rehearsal of that version needs `resume` and uploads only the files that are missing there.
- `build-only` builds and checks the files and publishes nothing. It runs on any branch, so it also tests a change to the build jobs.
- `resume` is for an upload that stopped half way, see below.

### When the upload stops half way

The projects are uploaded one after the other, so a failure can leave some of them on PyPI. PyPI never takes the same file twice, and a published version cannot be replaced.

- If the commit is still right, use "Re-run failed jobs" on the same run. The publish job uploads the same files and skips the ones that PyPI holds.
- If that run cannot be used again, start a new run on the same commit with `resume`. Without it `validate` stops, because packages of the version are on PyPI. The new run builds every file again, and a second build of a commit does not give the same bytes. So for a file that PyPI holds, the run takes the one from PyPI, and the GitHub release gets that one.
- If the code has to change, do not resume. The packages that are on PyPI came from the old commit. Set the next patch version and release that one.

### A new package needs a publisher

The upload uses [trusted publishing](https://docs.pypi.org/trusted-publishers/), and PyPI grants it per project. The publisher of one project gives no right to upload another. So before the first release of a package, add a publisher for its name, on PyPI and on TestPyPI:

| Field | PyPI | TestPyPI |
|---|---|---|
| Owner | `dimensionalOS` | `dimensionalOS` |
| Repository | `dimos` | `dimos` |
| Workflow | `release.yml` | `release.yml` |
| Environment | `pypi` | `testpypi` |

For a name that is not on the index yet, this is a [pending publisher](https://docs.pypi.org/trusted-publishers/creating-a-project-through-oidc/). It does not reserve the name, so add it shortly before the release. A package without a publisher fails at its upload step, after the packages before it went out.

### What a pip user does not get

The workspace resolves with settings that a wheel cannot carry. `[tool.uv]` in the root `pyproject.toml` holds them, and `uv.lock` holds the result. A pip user gets neither:

- No lock and no `exclude-newer`. pip takes the newest versions that the ranges of the packages allow.
- No `override-dependencies`. The SDK that `dimos-unitree` requires asks for `opencv-python`, which writes the same `cv2` folder as the `opencv-contrib-python` of `dimos-core`. When the plain build lands on top, the contrib modules are gone. Put them back with `pip install --force-reinstall --no-deps 'opencv-contrib-python>=4.8,<5'`. The README of a package names the repair that its users may need.
- No torch index. pip takes the default build of PyTorch from PyPI, which is a CUDA build on Linux. For another build, install torch from the index of PyTorch first.

`bin/check-packages` installs every package with pip and without these settings, so a package that cannot be installed that way fails there.

### After the upload

- An installed dimos that needs the repository, for a native module or a robot package, clones the tag `vX.Y.Z`. The tag is created after the upload. Until then such an install falls back to a clone of `main`.
- Datasets need no release step. The code names each archive by its hash, and the bucket never replaces one.
- dimOS Desktop shows the version of `dimos-core` of the checkout it serves.

## 3. Cleanup

At this point, you can leave the branch around for potential patch releases, or cleanup immediately (recreating the branch from the tag if needed).

When ready to cleanup the branch, follow these steps:

1. Delete the release branch (only release-approvers can delete):

   ```bash
   git push origin --delete release/X.Y.Z
   ```

2. Delete the `backport release/X.Y.Z` label from the Labels page (or `gh label delete "backport release/X.Y.Z"`).

## Patch fix on a released version

When you need to ship a patch fix:

1. If the release branch has already been deleted, re-cut from the tag and recreate the label (step 1.5):

   ```bash
   git fetch --no-tags origin refs/tags/vX.Y.Z
   git checkout -b release/X.Y.Z FETCH_HEAD
   git push -u origin release/X.Y.Z
   ```

2. Set the patch version: `bin/set-version X.Y.Z`
3. Apply any fixes and follow sections 2 and 3 as before.

### Verifying a release tag

```bash
gpg --import docs/release-signing-key.asc
git fetch --no-tags origin refs/tags/vX.Y.Z
git verify-tag -v FETCH_HEAD
```

The fetch puts only that tag into `FETCH_HEAD` and leaves local tags alone, so a stale local tag with the same name does not get in the way. `git verify-tag` exits 0 and reports a good signature from `dimos-release-bot` when the tag is valid. GitHub's web UI shows "Unverified" because the GPG key isn't bound to a GitHub user account. This is expected.

### Rotating the App private key

Rotate immediately on suspected compromise.

1. App settings → **Private keys → Generate a private key** → download the new `.pem`.
2. Update the `RELEASE_BOT_APP_PRIVATE_KEY` secret in the `release-tag` environment with the new key contents.
3. App settings → **Private keys** → delete the old key.

### Rotating the GPG signing key

Rotate immediately on suspected compromise.
Sam/Stash have revocation certificates which can be published to revoke the old key.

Regenerate the key in memory on Linux (private material never touches persistent storage, because `/dev/shm` is always `tmpfs`):

```bash
export GNUPGHOME=/dev/shm/gnupg-release-bot
mkdir -p "$GNUPGHOME" && chmod 700 "$GNUPGHOME"

gpg --batch --pinentry-mode loopback --passphrase '' \
    --quick-generate-key 'dimos-release-bot <build@dimensionalOS.com>' ed25519 sign 2y

KEY_ID=$(gpg --list-secret-keys --keyid-format=long --with-colons dimos-release-bot \
         | awk -F: '/^sec/{print $5; exit}')
echo "RELEASE_BOT_GPG_KEY_ID: $KEY_ID"

# Wayland uses `wl-copy`; on X11 replace with `xclip -i -selection clipboard`
# (and `wl-copy --clear` with `echo -n | xclip -i -selection clipboard`).
gpg --armor --export-secret-keys "$KEY_ID" | wl-copy   # paste into RELEASE_BOT_GPG_PRIVATE_KEY secret
wl-copy --clear
gpg --armor --export "$KEY_ID" | wl-copy               # paste into docs/release-signing-key.asc
wl-copy --clear

rm -rf "$GNUPGHOME"
unset GNUPGHOME
```

Then update the `RELEASE_BOT_GPG_PRIVATE_KEY` secret in the `release-tag` environment, repo variable `RELEASE_BOT_GPG_KEY_ID`, and commit the replacement `docs/release-signing-key.asc`.
