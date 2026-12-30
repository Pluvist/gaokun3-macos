# Gaokun3 R2

Experimental macOS 26C62 integration for the Huawei MateBook E Go (SC8280XP).
This is a source export for testing an existing D39 installation. Hardware
support is incomplete. Keep a known working boot option.

* [Driver tree](driver/README.md) contains the code, pin files, patches, tests,
  and upstream attribution. Each component retains its own license.
* [Manifest](r2/source.json) identifies the integration commit, base commit
  of [gaokun3/macos](https://github.com/gaokun3/macos), file modes and SHA-256
  digests. On a fresh checkout, run `python3.12 -B r2/source.py` once to verify
  the tree and fetch unchanged firmware and media fixtures from the pinned base.
* [Workflow](.github/workflows/r2.yml) is manual and owner-only. The four
  macOS arm64 jobs exercise the kernel and EFI export, audio HAL pair,
  command-line tools and Python regression suite independently. The Bluetooth TTY kernel is a separate
  development build. It is never installed by the daily updater.

The upgrade tools check a particular reference manifest and volume layout.
Rebuilding that candidate requires the matching installation-specific files.
The checkout contains no disk image, account backup or private reference kit.
Compact inputs, outputs and logs use authenticated, revision-bound transfers.
No public Actions artifact is a flashable image. Do not install the results
on a different volume layout.
