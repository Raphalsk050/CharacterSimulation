# Agent notes

Rules that the code does not show. How to run, levels, controls and layout are in the README.

## Build and environment

- Build with `scripts\build.ps1` from pwsh. It picks MSVC 14.44, which the Vulkan SDK's glslang
  needs.
- The engine is read from the `Monster-Engine-dev` worktree (branch `dev`). The run folder holds a
  build-time copy of the engine shaders: after editing one, copy it or rebuild.
- Copy `loco_lab.exe`, `assets` and the shaders together. An exe with shaders from another version
  draws a blue scene.
- PowerShell 7.7 keeps `env:X=""` set, and the game reads an empty `LOCO_*` as 0. Clear a switch
  with `Remove-Item env:X`.
- Python that writes files opens them with `newline=''`; otherwise it writes CRLF.

## Tests

- Every fixed defect gets a check in `tests/Scenarios*.cpp`, so it cannot come back.
- Every feature tests the happy path and the off paths: threshold, switched off, interrupted,
  timeout, deaths.
- Bound every run (`LOCO_TEST_LIMIT`). Run builds and long suites in the background.
- Read motion with `loco_tests audit`, `clips` or `balance` before looking at any image.
- Render checks run on a dedicated test level, never on the city.

## Do not touch

- Character materials.
- The test level. Realism work goes in `LOCO_LEVEL=city`.
- Third-party packs (`assets/packs`, `assets/source`, `assets/characters`): never commit them, for
  licence reasons.
- Animation sets: change one thing at a time. A new clip gets `"hinges": false`.

## Git

- Everything in the repo is in English: code, comments, README, BACKLOG, scripts, test output.
- Commit messages in English: short imperative subject, no trailers.
- No mention of AI tools or model names in tracked files.
- Push only when asked.

## Code

- ImGui: `PushID` per section and per loop row; `##x` for repeated labels.
- Windows from scripted runs open on monitor 2, unfocused, without mouse capture. Keep it so in
  any new tool.
