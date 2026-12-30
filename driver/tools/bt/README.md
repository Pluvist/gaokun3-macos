# WCN6855 local version diagnostic

This is an opt-in, one-shot client of the experimental Gaokun3 transport.
It has no install step, launch job or default build integration. The tool
requires the private candidate and existing device access described in
[BLUETOOTH.md](../../board/gaokun3/BLUETOOTH.md). Keep the system Bluetooth
client disconnected. A busy owner or TTY is an error.

Build the diagnostic on macOS from the repository root with
`clang -std=gnu11 -Wall -Wextra -Werror tools/bt/hbt.c -o hbt`.
Only `./hbt --read-local-version` opens a device. This consumes the
experimental power cycle for this boot, even if startup subsequently
fails. The kernel runs its normal firmware and power sequence. The sole
user H4 command is Read Local Version Information (0x1001).

The control descriptor stays open across arm, power-on, the exclusive
nonblocking TTY session and shutdown. The transport already supplies raw
H4 bytes and owns the line rate. The startup budget is 25 seconds, including
the owner claim and interruptible power sysctl. Writes, event headers and
payloads share one 2.5-second deadline. On a matched Qualcomm reply the
client closes the TTY, requests quiescence, then waits up to 8 seconds for
Off and checks the offline boot result before reporting the version.
An error or interruption requests cancellation and releases the owner.
The worker may still be unwinding on error. Do not retry within that boot.

Exit codes are 0 for a completed session, 1 for a runtime error and 2 for
usage. This does not validate pairing, audio or the system Bluetooth stack.

## Host-only test

From the repository root, compile and run the fake backend with

```sh
clang -std=c11 -Wall -Wextra -Werror -O2 tests/hbt_host.c -o hbt_host
./hbt_host
```

The test covers split and joined events, partial writes, signal races during
claim, continuous traffic, timeouts and cleanup. It replaces Darwin calls,
signal delivery and the clock. It opens no devices. The version printed by
that binary is synthetic.
