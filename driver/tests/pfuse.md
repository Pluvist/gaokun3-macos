# Pen fusion host fixture

The candidate in `board/gaokun3/native/GaokunPenFusion.h` has no driver hook.
All inputs here are synthetic. No SPI decoding, pen detection, IF0 sample
selection, HID encoding or delivery is exercised.

## Input contract

Serialize calls. Start a session with a strictly increasing nonzero generation,
its monotonic start time in microseconds, two nonzero maximum ages in
microseconds and the verified raw pressure maximum for that pen. Tag samples
at capture. Keep capture and dispatch times on the same clock. Call `poll`
while inputs are silent so timeouts can release a stroke. The age limits are
inclusive and apply at dispatch, including to any reused pressure.

EGoTouchRev at `6365e32`, `docs/linux_port_status.md` sections 3.3 and 3.5,
reports 120 Hz master frames, alternating slave intervals of about 3040 and
5290 us, and a separate IF0 pressure channel. The slave rate does not establish
a solved pen rate. Under `EGoTouchService`, `Device/runtime/DeviceRuntime.cpp`
ingests BT pressure independently and `Solvers/StylusSolver/StylusPipeline.cpp`
reads the latest snapshot per frame. The fixture uses a synthetic IF0 update
every 16660 us on both motion schedules. Neither that interval nor the test
age limits are measurements of IF0. A second trace uses 10 and 17 ms
spacing followed by 50 ms of silence, based on the observations in
`gaokun3-drivers` at `fd2599b`, `stylus/gk3pend.c` lines 110 and 1548.
The synthetic 17 ms budget expires at 17001 us even if motion continues.

## Output contract

Consume `points[0..count)` in order. A call yields zero to two points.
Expiry can precede a fresh observation in the same call. XY is unchanged and
pressure is scaled linearly to 0..65535 with nearest-integer rounding.

| Output | Meaning |
| --- | --- |
| In range, positive pressure | Verified position with fresh pressure captured at or before that position |
| In range, zero pressure | Hover or tip up, including immediate lift on zero, out-of-bounds pressure or pressure timeout |
| Out of range, zero pressure | End at last verified XY on proximity loss, invalid geometry, XY timeout, disconnect, restart or clock regression |

Positive pressure alone never emits motion or starts contact. A newer IF0
sample may overtake a queued position. One previous eligible sample is
retained to cover that case. Otherwise the position reports hover. A lift
clears both pressure slots. Disconnect and clock regression require a newer
generation. A late callback from an old generation cannot affect the new one.
Within one stream an equal capture timestamp can revoke an active sample
once. Duplicate positives cannot undo a lift. Strictly older samples are ignored.

## Example call order

Keep one instance per pen. Each callback passes its original generation.
Here `consume` handles every point in order, including releases from restart.

```cpp
gkpen::PenFusion f{};
consume(f.restart(id, startUs, {xyAgeUs, forceAgeUs, modelMax}));
consume(f.pressure({id, if0Us, dispatchUs}, selectedPressure));
consume(f.position({id, spiUs, laterUs}, {x, y, inRange, verified}));
consume(f.poll(id, timerUs));
consume(f.disconnect(id));
```

Validate packet lengths before extraction. Keep the selected pressure and
maximum in the same units. For the existing PHID fixture, convert the
known model's samples to 0..4095 before fusion and use 4095 for the maximum.
See `tests/phid_fusion_host.cpp` for `PenSample::setNormalizedPressure16` and
the separate tip confirmation required by `PenReport`. A TX1 peak alone
does not verify geometry, proximity or tip. Delivery retries, physical
calibration, clock alignment and measured age budgets remain caller tasks.

## Run

From the repository root, build `tests/pfuse_host.cpp` with Clang C++17 and
assertions enabled, then run the executable. The fixture checks 131072 motion
samples with stale replays, 2000 positions delayed by 100 us relative to IF0,
all raw values up to three different maxima, and lifecycle boundaries. The
delayed trace must yield one initial hover and 1999 contacts with the
preceding pressure value. A passing run prints the counts and state size.

PowerShell example with LLVM MinGW on PATH and an existing scratch folder
in `$build`.

```powershell
foreach ($test in 'pfuse_host','phid_fusion_host','pen_input_host','pframe_host','ppeak_host') {
    clang++ -std=c++17 -O1 -g '-fsanitize=address,undefined' -fno-sanitize-recover=all "tests/$test.cpp" -o "$build/${test}_asan.exe"
    if ($LASTEXITCODE) { throw "compile failed for $test" }
    & "$build/${test}_asan.exe"
    if ($LASTEXITCODE) { throw "test failed for $test" }
}
```
