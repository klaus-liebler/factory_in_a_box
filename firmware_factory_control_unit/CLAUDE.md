# Project rules – Factory Control Unit firmware

The firmware runs on rto5s (submodule `rto5s/`); its rules (`rto5s/CLAUDE.md`) apply here too.

## Where work happens (binding)
- Only in the main checkout `C:\repos\factory_in_a_box`, on `master` (rto5s: on `main`). No additional git worktrees, no feature or backup branches: finished, tested steps are committed to master directly. Pushing needs Klaus's yes.

## Which tests run (binding)
- Changed packages run all their tests, unchanged ones only basic tests; everything runs only when the user asks for a full test.
- Firmware builds and board tests: only the rev3 preset (Klaus, 2026-12-16); rev1, rev2 and nucleoH563 are no longer built or tested.
- rto5s: `python rto5s/tools/test.py` selects them. Web: `npm run typecheck` for all workspaces, `npm test -w <workspace>` for the changed ones. `src/`: the host tests in `tests/host` (seconds).

## Regression tests (binding)
- A fix that is not obvious, because the bug came from a combination of individual causes, always gets an automated regression test. The test must fail without the fix (check this once) and pass with it.
- Firmware and driver bugs: a test in rto5s (host test or emulator self-test). Bugs in the application code (`src/`): a host test in `tests/host` (simulated hardware such as the SD card, see its README). Web UI bugs: a test in the npm workspace that has the bug - `web/`, `web_sim/` or `web_packages/plc` (`npm test` in `firmware_factory_control_unit/` runs them all); for the shell, a test in rto5s `web/packages/ui-shell` (`@rto5s/ui-shell`, shared with sensact and labathome, `npm test` there).
