# Agent notes

The repo docs are the source of truth: read `readme.md` first (build/flash
commands, compilation targets) and the design docs in `docs/`
(`ctrl_protocol.md`, `button_logic.md`, `profile_lifecycle.md`). Add durable
project knowledge to the readme or `docs/`, not to this file — keep this file
limited to workflow hints that don't belong in user-facing docs.

- This firmware pairs with the Ctrl web app fork, which is usually also
  checked out on the same machine (directory name `ctrl-app`). Locate it or
  ask for its path before making protocol changes.
- Protocol changes must land in lockstep across both repos — see the "Ctrl
  protocol" section of the readme for the exact files, and update
  `docs/ctrl_protocol.md` in the same change. Never change an enum index on
  one side only.
- `deps/` and `build/` are vendored/generated — never edit them.
- Verify changes with `DEVICE=alpakka_lite BOARD=pico2 CFG_TICK_FREQUENCY=1000
  make` (or `make rebuild` for incremental builds), the default build per the
  readme. Flashing and runtime behavior need real hardware (`make load`,
  `make session`) — say so instead of guessing when a change can only be
  verified on-device.
- After every firmware change, once it builds, archive it for both boards
  (Pico 2 and RP2350-Zero, 1000 Hz) with `sh scripts/archive_builds.sh
  <label> "<summary>"`, where `<label>` is a short kebab-case tag naming the
  feature/work (e.g. `turn-buttons`). Builds land in
  `$ARCHIVE/{pico2,pico2-zero}/` (default `~/alpakka-lite-firmware-builds`; see
  "Archiving builds" in the readme). Report the archived paths.
