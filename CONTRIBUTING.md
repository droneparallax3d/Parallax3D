# Contributing to Parallax3D

Thank you for helping. Bug reports, fixes and improvements are welcome.

## Reporting a problem

Open an issue on GitHub with:

- what you did, what you expected, and what happened;
- the Parallax3D version (Help screen or the `VERSION` file);
- the processing log (Log console, or `processing.log` in the project folder);
- your Windows version, CPU, RAM and graphics card.

Do not attach photos or survey data that you are not allowed to share.

## Sending a change

1. Fork the repository and create a branch.
2. Keep each pull request to one topic.
3. Run the backend tests (`backend\venv\Scripts\python.exe -m pytest backend\tests`) and the frontend build (`npm run build` in `frontend`).
4. New files start with the Parallax3D license header:

   ```
   # Parallax3D - drone photogrammetry for Windows
   # Copyright (C) 2026 Parallax3D Team, IIT Roorkee
   # SPDX-License-Identifier: AGPL-3.0-or-later
   ```

5. Keep third-party license headers. When you change a file that came from OpenDroneMap, leave its header in place.

By sending a pull request you agree that your contribution is licensed under the AGPL-3.0-or-later.

## Contact

droneparallax3d@gmail.com
