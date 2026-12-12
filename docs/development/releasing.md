# Releasing

How to cut a dimos release.

Throughout this document, replace `X.Y.Z` with the version you are releasing (e.g. `0.0.13`).

## 1. Preparing for a release

1. Check for an existing `release/*` branch on the remote (`git ls-remote --heads origin 'release/*'`, or the Branches page). If one is still around from a previous release, complete section 3 for that branch before continuing.
2. Bump the version on `main`. `uv version --bump patch` (or `minor` / `major`). Set the top-level `version` in `dimos.yaml` to the same value. The nested `provides.info.version` tracks the gateway API. Open a PR, squash-merge.
3. Create the temporary release branch from the version-bump commit (need CI to complete on main before push will succeed):

   ```bash
   git fetch origin
   git checkout -b release/X.Y.Z origin/main
   git push -u origin release/X.Y.Z
   ```

4. Create a backport label for this release. Repo → Issues → Labels (in left sidebar) → New label, named `backport release/X.Y.Z`. (Or `gh label create "backport release/X.Y.Z" --repo dimensionalOS/dimos`.) The backport bot only runs when this label exists.
5. To backport a fix from `main`: add the `backport release/X.Y.Z` label to a PR targeting `main` (before or after merging). The backport bot will open a cherry-pick PR onto the release branch; review it and squash-merge.

## 2. Creating the release

1. Run the [release testing plan](/release/testing/README.md) on `release/X.Y.Z`. Fix the bugs it finds, or file tickets for the ones that can wait.

2. [Run](https://docs.github.com/en/actions/how-tos/manage-workflow-runs/manually-run-a-workflow#running-a-workflow) the `release` workflow on the `release/X.Y.Z` branch.
3. Monitor the CI run. When it reaches the publish-pypi step, you'll need other team members to approve the release.
4. After completion, the bot will have pushed a signed merge-back commit directly to `main`. Confirm with `git log --first-parent main -1`. The tip should be `Merge release/X.Y.Z back to main`. Then verify `vX.Y.Z` shows on https://github.com/dimensionalOS/dimos/releases and on https://pypi.org/project/dimos/.
5. The bot also force-pushes the `latest` branch to the release commit. Pre-releases (`a`, `b`, `rc` or `dev` versions) leave it unchanged.
6. Publishing the release starts the `appimage` workflow on the `vX.Y.Z` tag. It builds the [AppImage](/packaging/appimage/README.md) and keeps it as an artifact of its run for 14 days. A failure there does not affect the release. The workflow can be started again by hand, on the tag or on the release branch.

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

1. If the release branch has already been deleted, re-cut from the tag and recreate the label (step 1.4):

   ```bash
   git fetch --no-tags origin refs/tags/vX.Y.Z
   git checkout -b release/X.Y.Z FETCH_HEAD
   git push -u origin release/X.Y.Z
   ```

2. Run `uv version --bump patch` and set the top-level `version` in `dimos.yaml` to the same value.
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
