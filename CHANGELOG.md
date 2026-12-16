# Changelog

All notable changes to Parallax3D are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/) (see [docs/VERSIONING.md](docs/VERSIONING.md)).

## [Unreleased]

## [1.1.0] - 2026-12-16

### Added
- Source code published under the GNU Affero General Public License v3 or later.
- Third-party notices and license texts (`licenses/`), architecture guide and user guide (`docs/`).
- Updated Terms and Conditions (version 1.1). After updating, users read and accept them before using the app.
- Update-first rule: approved users first update to the latest version, then accept the current Terms.
- `NOTICE`, full JavaScript package list and license texts for GDAL, PROJ, ExifTool, COLMAP, laspy, lazrs, fast-simplification and Inter.
- `tools/fetch_third_party.py` downloads RTKLIB, the IGS antenna file, the EGM2008 geoid grid and the native-engine libraries.

### Changed
- "Commercial use" is now called "Organisation use" in sign-up, limits and Terms.
- Updates are required as soon as they are announced (a release can allow a grace period with `grace_days` in `version.json`).
- The drone model in GPS-PPK is shown as "Drone".
- Files that come from OpenDroneMap now say so in their header, with the original ODM file name.
- New interface icons and dashboard banner.
- Sign-in stays; license keys are removed.

### Removed
- License-key system, earlier end-user license agreement and internal build and test material.

## [1.0.0]

First public build. Withdrawn; replaced by 1.1.0.

[Unreleased]: https://github.com/droneparallax3d/Parallax3D/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/droneparallax3d/Parallax3D/releases/tag/v1.1.0
