# WCN6855 development transport for Gaokun3

This is an optional kernel-side H4/IBS transport for D39, 26C62. A standard
build leaves it out. The original survey remains separate. The transport
uses a GENI FIFO, a single protocol worker and a generation-checked TTY.
A connected macOS Bluetooth service, pairing, audio and sleep recovery
still require device validation. The opt-in [version probe](../../tools/bt/README.md) owns a single
diagnostic session. It does not provide a macOS Bluetooth service. Do not replace a known-good boot slot with this experiment.

## Reproduce the host checks

Run from the repository root with Python 3, Clang, Clang++, AddressSanitizer
and UndefinedBehaviorSanitizer available.

```sh
python3 -B tests/check_rework.py --bluetooth
python3 -B tests/bt_standby/test_adapter.py
```

The tests cover the build selection, firmware input checks, UART sequencing,
power rollback, duplicate opens, cancellation, short reads and writes,
handover, saturation and timeouts. IOKit, the TTY endpoints and the board
registers are simulated. The worker keeps polling every millisecond because
there is no confirmed receive wake interrupt. The idle optimization skips
unneeded protocol work within each poll.

## Build an isolated candidate

Use the normal board build prerequisites on an Apple Silicon Mac with
full Xcode. From a dedicated working copy run

```sh
GK3_BT_TTY=1 python3 tools/build_kernel.py
```

The build validates the transport symbols before updating `candidate-bt`.
The daily `candidate` marker remains unchanged. The experiment cannot be
combined with package-only, other variants, Iris VT or the system Keychain
development build. The routine incremental upgrade path excludes this flag.

## Prepare a private device tree

Use the ADT belonging to this candidate. Supply both unmodified files from
the [Linux firmware qca directory](https://gitlab.com/kernel-firmware/linux-firmware/-/tree/9a2a3333228a853a6e1f0fbb4ce0176335c337df/qca)
in a local directory. Keep that directory and the resulting ADT private.

| Input | Bytes | SHA-256 |
| --- | ---: | --- |
| wcnhpbtfw21.tlv | 152784 | `77d8979da5c613c85550549dcef8fb8ec6fe2e5576942855ea03179a11597c1f` |
| wcnhpnv21g.bin | 6450 | `75229ef38873a51f711c2a38f3d6adcb80e8105e8e1d5e8570aea94b33441fe0` |

```sh
python3 tools/gaokun_bt_adt.py /path/to/candidate.adt /path/to/qca /path/to/private-bt.adt
```

The new output must be on a filesystem supporting hard links on POSIX.
The tool rejects existing outputs or duplicate Bluetooth properties.
It constructs a 115200-baud UART profile in memory from the verified NVM.
The staged profile has SHA-256
`4d15f357b41dc8306d0404dd1a068c668549f1b83d3294934ab2ffb4090779c1`.
The source files remain unchanged. The board rechecks both sizes and
digests under `/chosen` before publishing the service.

## Activation and limits

The desktop path requires a zero or absent `gaokun-bt-survey` value and all
five explicit settings `gaokun-bt-power=1`, `gaokun-bt-bootstrap=1`,
`gaokun-bt-live=1`, `gaokun-bt-core=1` and `bt-transport-override=1`.
These allow publication of the transport. A controller owner must still
claim and arm the control device and coordinate the TTY lifetime.
Publication alone does not prove HCI communication or connectivity.

The integration is based on [the upstream experiment](https://github.com/gaokun3/macos/tree/e400ce8fa2e0266fa44c6a560a3d8b4e4e7b4a0e).
See [NOTICE](../../NOTICE) and [the core license](native/qbt/COPYING)
before considering redistribution. The source tree carries no Bluetooth firmware.

## Build the experimental user-space components

The [bootstrap work in PR 43](https://github.com/gaokun3/macos/pull/43)
is included at revision `3792b9bfaddc778b29545008867b9eb887c9e75e`
with local changes for partial writes, ownership and startup checks.
Build from the repository root on the target Mac.

```sh
mkdir -p .build/bt-dev
xcrun --sdk macosx clang -arch arm64 -O2 -Wall -Wextra -Werror -fblocks board/gaokun3/bluetooth/BlueTool.c -o .build/bt-dev/BlueTool
xcrun --sdk macosx clang -arch arm64 -O2 -Wall -Wextra -Werror tools/bt/hbt.c -o .build/bt-dev/hbt
python3 -B tests/test_gaokun_bt_job.py
```

`BlueTool --check` checks the boot profile and device nodes. It leaves
the controller unopened. `tools/check_gaokun_bt_job.py` reads a supplied
plist and checks the expected job layout offline. Neither check proves
that a service is active. The probe and the adapter must never own the
controller together. The adapter requires an appropriately provisioned
XPC endpoint and a compatible service on the target. Building these files
does not install a job, replace a system program or enable pairing.

While BlueTool holds an active, unparked controller, repeated `boot` and
`init` scripts check the controller phase, boot result and firmware label.
They can succeed even when `--check` would fail because the TTY path is
missing. The system client may still hold the exclusive descriptor.
A successful replay says nothing about whether a new client can open the
TTY. Parking and waking require an actual TTY open. A missing or busy
TTY then fails that request and preserves the owner for a later script.
