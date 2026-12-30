# SC8280XP compute experiments

The target is the Gaokun3 application CDSP, not the audio ADSP. The existing
IPCC handler must stay under a single owner. No boot or device submission
path is installed by these sources.

Run the inventory on the original Apple device tree with
`python3 tools/npu/board.py path/to/kernel-d31.macho.adt`. Exit zero means
that parsing completed. A missing node does not prove absent silicon.
The current build has no confirmed ordinary endpoint or IOMMU ownership.
Do not use X Elite addresses, streams, firmware, voltage tables or modules.

`python3 -B tests/check_rework.py --compute` exercises the board parser, the
FastRPC lifecycle, the CPU arithmetic reference and the CheckedDot verifier.
The verifier uses one monotonic generation and request ticket per operation,
freezes expectations before dispatch and never returns computed output.
A verified result means equality, not proof of where execution happened.
The endpoint owner must durably reserve generations before use and abandon
in-flight tickets on loss of the producer. The optional dual oracle
tests/gaokun_fastrpc_host.cpp needs the two host cores from
sqlsec/Snapdragon-Hackintosh commit 287888cab4aa6b9285dd2ace34a462cb0f1e3ffe,
tools/stage1-kc/native-cdsp/X1ECdspCore.c and
tools/stage1-kc/native-display/X1EFastRpcCore.c, and their include directories.
The FastRPC codec adapts their BSD-2-Clause-Patent inline SMQ representation.
Its offsets are zero based. They are not device addresses. A reply alone
cannot establish execution on a particular device.

`python3 -B tests/run_dnk_dot4.py --out <new-folder>` also builds relocatable
v68 scalar and HVX128 objects with a Clang Hexagon frontend and Rust's
LLVM linker. The instruction checks target LLVM 23 output. The HVX variant
needs independently reported HVX v68, width 128 and signed VRMPY support.
The scalar and vector objects are not loadable application modules.
Real execution requires verified ordinary context ownership, the board's
firmware ABI, transport and buffer lifecycle, an authorized application
module, and independent completion and numerical checks on the tablet.

## Checked application session

DotSession.h connects the inline FastRPC codec to CheckedDot.h. A trusted
backend must attest to an owned, ordinary local application module and its
exact input and output contract. The session does not infer an ordinal from
the X Elite reference. Each reply must match the caller's epoch, invocation
and actual written lengths. A short response is rejected even if its unwritten
tail should have been zero. Timed out calls keep control storage reserved
until the backend confirms every writer and callback has drained.

Only fully verified response bytes are returned to the caller. The host
computes an independent reference for checking. It never substitutes those
values for the returned buffer. The host test exercises this contract with
a scripted transport, including cancellation and late callbacks.

## Ordinary application GLINK adapter

`GlinkSmqPort.h` uses the existing QcomGlink API. Supply its include directory
and link the C implementation from `tools/stage1-kc/native-display` in the
pinned reference above. The port adds no boot entry point or interrupt handler.
It requires an initialized NSP0 link and independent platform attestations from
`GlinkResources`. Never select the edge by the FastRPC service name alone.

1. The exclusive link owner constructs a long-lived `GlinkSmqPort(link, owner)`
   and calls `registerChannel()` once. The owner must authorize that exact link,
   application module and reserved epoch. Before registration, durably reserve
   an inclusive, nonzero 48-bit sequence range shared by this producer's
   slots. Persist the entire high-water mark before exposing any context.
   The SMQ reply carries no epoch. A new producer must start above every
   earlier reservation, including unused values from interrupted processes.
   An exhausted range stops publication before pinning. Registration starts
   an asynchronous open. Failure leaves other consumers untouched.
2. Pass `port.channel()` to one `DotSession`. The existing owner continues
   calling `qcom_glink_poll` on its own serialized event loop. Attach after
   the channel comes up. Supply an exclusive control buffer to `begin`.
3. Run the link owner's poll before polling the session on progress and at
   the deadline. Only session polling retries an unsent packet. The port
   waits for visible RX traffic, partial messages on this endpoint and
   deferred GLINK returns or ACKs to clear
   before publishing the image or sending the envelope. A pinned image can
   still be awaiting its first publish when a call is cancelled. A published
   image can be waiting for a remote intent or enough FIFO space for TX.
   Keep polling both layers. Sustained traffic or an unfinished fragment can
   delay a send until its original deadline. This check uses a FIFO snapshot.
   It cannot authenticate the peer or order concurrent remote writes.
4. Disconnect and drain before teardown. The C link retains its client and
   receive buffers. Stop polling and retire the link before destroying the port.
   On closure, link failure or range exhaustion, retire the old registration
   and obtain a new binding, epoch and sequence reservation. Never reset the
   process-wide counter or wrap past its 48-bit limit.

Keep the mapping stable from pin through synchronized retirement or confirmed
drain. Publish the relocated image once, even across retries. The optional
`GlinkResources::cancelUnsent` hook distinguishes calls that never put
TX_DATA in the FIFO, including failed pin and publish attempts. It defaults to
`cancel`. After a successful send, even before peer receipt, the owner gets
`cancel` and must account for possible remote writers. Both paths require
`quiet` to confirm all writers and callbacks have stopped and CPU ownership
is synchronized before reuse. A GLINK intent return establishes neither DMA
quiescence nor output lengths.

Run `python3 -B tests/icdsp.py --reference <local-Snapdragon-Hackintosh>`
for the host replay. Add `--sanitize` for ASan and UBSan on both the C transport
and C++ replay. It builds the pinned C transport from local Git objects
and connects two instances through in-memory FIFOs. It also passes an old
reply between two fresh processes with distinct fixture reservations and
splits messages across TX_DATA and TX_DATA_CONT on a reused receive intent.
It tests pre-send replies, channel reopen, cancellation with separate
simulated memory views and FIFO pressure with and without intent reuse.
The application evidence, mapping token and response bytes are synthetic.
No device is accessed.
