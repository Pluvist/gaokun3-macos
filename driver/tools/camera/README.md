# Gaokun3 camera work

The host pipeline consumes already authorized, independently identified hardware.
It does not add camera nodes to a device tree or publish simulated devices.
Running the checks cannot power on a sensor or change a camera preference.

## Bring-up contract

* Run `python3 tools/camera/board.py <original-Apple-DT>` to check the
  SC8280XP declarations. A zero exit means the audit ran. Inspect its JSON.
  Confirm resource ownership, clocks, rails, interconnect, pins, PHY,
  IOMMU, interrupt routing and GPIO34 separately before binding a backend.
* Use an authorized board detector and a confirmed CCI route. Front is
  Hi846 or S5K4H7 on PHY3. Rear is OV13B10 or S5K3L6 on PHY0.
  A failed front request must never open the rear camera. startHud accepts
  a completed GaokunCamera detector snapshot from this boot only. An absent
  alternate address may NACK, but a timeout cannot prove its absence.
  The optional HUD translation unit requires the real detector symbol.
  It is compiled into the tests only and does not perform discovery itself.
  Select a validated mode, including lane rate and actual sensor flips.
  The catalogue contains alternatives, not capability promises.
* Keep one CameraPipeline per shared engine on a serialized queue.
  Keep a non-repeating generation across rebuilds. Monitor authorization,
  lease, LED and disconnect independently of frame arrival. On revocation,
  stop immediately. Retry deferred drains until id() returns zero.
  A frame must carry its original generation and host-clock exposure time.
  Retain DMA storage through a synchronous delivery or take an independent
  reference. Interlock permission and LED with final delivery.
* Only pass completed, coherent, linear full-range BT.601 NV12 from IFE.
  Unrotated frames may be borrowed. Provide disjoint planes when transforming.
  Hardware-corrected rear images need no second rotation. Mirroring is
  optional for the front preview only. Scrub padding before sharing storage.
* Supply linear post-BLS pre-WB statistics associated with that capture.
  Filtered plans apply to future IFE requests for that generation only.
  Never apply them to rendered NV12. A missing or rejected observation
  produces no plan. An alternative GridCapture must describe the applied
  sensor geometry and both completed stripes. Its statistics are reduced
  directly into 11 histogram bins. Supplying both inputs disables the plan.
  A large, almost neutral coloured object can still bias
  this estimator. Validate mixed light, dark scenes and skin tones on device.

## RAW capture and colour

`CameraPipeline::startRawHud` requires a completed detector result for a
HI846 front or OV13B10 rear. The broker must verify CSI-2 RAW10 and sample
the starting sequence and uptime after obtaining exclusive access and
before arming the first buffer. It is responsible for the capture clock,
coherency and ownership of the original slot through both snapshots and
the copy. A matching frame number on the legacy page alone is insufficient.
Pass an owned publication to `submitRaw` and stop on loss of permission,
indicator or lease. Keep all calls on a single serialized camera loop.

The software ISP measures 768 small Bayer patches before rendering.
It rejects clipped patches and uses the sensor-specific neutral history,
black level, gains and correction matrix. A missing neutral estimate skips
colour correction. It never applies a second white balance to IFE output.
The rear 180-degree transform is fused into output packing. A test chart
can verify arithmetic but cannot establish colour fidelity on this tablet.

## macOS

The selection tool expects a signed and user-approved provider with the
exact IDs and model strings in CameraSelection.h. A virtual transport may
publish both cameras as external devices. Never misreport a USB transport.
The front endpoint may also be a genuine built-in wide-angle device.
The identifiers are routing hints and are not an authorization mechanism.
CameraProvider.swift supplies CMIO sources. CameraNative.swift implements
GKCaptureBroker for a host-supplied GKNativeEngine. The signed host, hardware
callbacks, sensor programming and actual CMIO registration remain external.

Use CameraNative.h as the production bridging header and link CameraNative.cpp.
Keep one engine and one broker for the shared route. Supply the last generation
on reconstruction. The engine owner must retain the backend and attest the
current boot, power, connection and supported RAW detector result. Its lock
must validate every borrowed CMIO client with the host authority. Never treat
the object address as proof. No clients at start means no activation.
The lock spans native start or the final synchronous CMIO send. A nested
stop closes admission immediately. During send, teardown follows unlock.
No callback may reacquire the host lock or begin a second capture.

On the provider queue call refresh on discovery changes, revokeNative with
the original generation on any loss, and checkNativeAccess on policy changes.
The timer also checks silent streams and retries pending cleanup. Use
GKVideoProvider.withNativeSink to call the authorized producer synchronously.
For a held RawPublication create a local GKNativeFrame frame{publication} and
call sink.receive(sink.context, &frame, uptimeNs) using current host uptime.
For loss call sink.revoke(sink.context, generation). Keep the original copy,
receipt and wrapper alive until return. Never store the borrowed sink.
Call shutdownNative until it
succeeds before destroying the owner. No test fixture belongs in the service.

For raw captures the broker returns the native generation at begin.
Use GKVideoProvider.deliverRaw on its client queue. Its render closure
passes the two locked planes to submitRawToSurface for that generation.
The private three-surface pool drops input when exhausted and clears row
padding before publication. The broker must revalidate ownership and
permission on the native side and again during withPublication. The
provider rejects stale identifiers and out-of-order timestamps. An IFE
stream uses the processed path. Neither path may synthesize devices.

Build on Apple Silicon with `bash tools/camera/build-mac.sh <new-directory>`.
The default and `--audit` only inspect discovery and selection.
The front endpoint can report built-in transport or a virtual external
transport. The rear endpoint must report virtual external transport.
An audit describes the matched AVFoundation endpoints. Use a separate
authorized capture test to verify sensor identity and frame delivery.
`--prefer-front` requests the front endpoint once and journals the
previous preference for `--restore`. The tool refuses ambiguous devices
or intervening preference changes. Applications may choose their own camera.

## Reproduce

Run `python3 -B tests/check_rework.py --camera` with Python and Clang.
The Darwin phase compiles the selector and runs isolated journal, CMIO,
and pixel buffer pool tests. The native and provider test binaries use the
synthetic C++ fixture. The selector and production sources exclude it.
The optional source checks use adjacent public reference checkouts.
Run tests/camera_sensor_sources.py with the pinned UniXNU source staged,
tests/camisp_extract.py for the CC0 tables and tests/camisp_oracle.py with a
compiled tests/camisp_probe.cpp executable for independent comparisons.

Board routes and clocks follow gaokun-android docs/dev/camera.md,
gaokun3-dev/linux-patches camera and dts series, the GaokunR3Support
detector and android_device_huawei_gaokun3 camera implementation.
The older linux-gaokun camera overlay differs from the patched board.
