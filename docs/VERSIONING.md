# Versioning and releases

## Version numbers

Parallax3D uses `MAJOR.MINOR.PATCH` (Semantic Versioning).

| Part | Change it when |
| --- | --- |
| MAJOR | A change breaks old projects or settings |
| MINOR | A new feature is added in a compatible way |
| PATCH | Only bug fixes |

The version lives in two files that must always match:

- `VERSION` (read by the installer and the app)
- `version.json` (read by installed apps on GitHub to find updates)

Do not edit them by hand. Run `python tools/bump_version.py 1.2.0`.

## Branches

- `main` always holds the latest releasable code.
- Work on a short branch: `feature/<topic>` or `fix/<topic>`, then open a pull request into `main`.
- Keep one topic per branch and write commit messages that say what changed and why.

## Tags

Every release has a tag `vMAJOR.MINOR.PATCH` (for example `v1.1.0`) on the exact commit the installer was built from. Never move a tag after the release is public.

## Release steps (order matters)

1. Finish the work on `main`. Update `CHANGELOG.md` (move items from "Unreleased").
2. Run `python tools/bump_version.py X.Y.Z "short release notes"`, then commit.
3. Tag that commit: `git tag -a vX.Y.Z -m "Parallax3D X.Y.Z"`.
4. Build the installer from this tagged commit only (`packaging\windows\2----build_updated_installer.bat`), and test it on a clean Windows PC.
5. Publish the GitHub Release for the tag with the installer attached. Mention the license and the source.
6. Only now push `main` and the tag. Installed apps read `version.json` on `main`, so pushing it earlier shows "update available" with nothing to download.
7. If the update needs the server-side rule (minimum app version), change it after the release is public.

## Forced and gentle updates

By default an announced update is mandatory at once: installed apps that see the new `version.json` stop starting new processing jobs until the user updates. To allow a grace period for one release, add `"grace_days": 7` (or another number) to `version.json` before pushing it.

For approved users, the server-side `min_app_version` rule in the account service also blocks older apps immediately, whether or not they have seen `version.json`.

## Why the installer must match the tag

Parallax3D is AGPL-3.0 software. The source in the repository at the tag must be the source of the installer people download.
