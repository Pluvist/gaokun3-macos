// SPDX-License-Identifier: BSD-2-Clause-Patent
// Single-threaded replay. Pause either a reader after its origin load or
// a writer after its origin store, then run the other callback to completion.
#include <assert.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "ShengAudioAbi.h"

typedef void *AudioServerPlugInDriverRef;
typedef int OSStatus;
typedef uint32_t AudioObjectID, UInt32;
typedef uint64_t UInt64;
typedef double Float64;
typedef float Float32;
typedef struct { struct { double mSampleTime; } mCurrentTime, mOutputTime; } AudioServerPlugInIOCycleInfo;
enum { KERN_SUCCESS, kAudioHardwareBadObjectError, kAudioHardwareNotRunningError,
       kAudioHardwareIllegalOperationError, kAudioServerPlugInIOOperationWriteMix,
       kDevice, kOutStream, ticks = 400 };
static uint64_t now, switches;
static unsigned starts, stops;
static bool reject;
static uint64_t mach_absolute_time(void) { return now; }
static int connectService(void) { return 0; }
static int call(unsigned op) {
    if (op == ShengAudioStartOutput) {
        if (reject) return 1;
        ++starts;
    } else {
        assert(op == ShengAudioStopOutput);
        ++stops;
    }
    return KERN_SUCCESS;
}
#define pthread_mutex_lock(lock) ((void)0)
#define pthread_mutex_unlock(lock) ((void)0)
static Float32 gain(void) { return 1; }
static void noteThread(ShengAudioDiag *diag) { (void)diag; }
static uint64_t observedOrigin(void);
static void probePublication(void);
#include "restart.inc"

static uint64_t observedOrigin(void) {
    const uint64_t saved = gZeroOrigin;
    if (switches) {
        --switches;
        assert(!StopIO(NULL, kDevice, 1));
        now += 37 * ticks;
        assert(!StartIO(NULL, kDevice, 1));
    }
    return saved;
}

typedef struct { Float64 frame; UInt64 host, seed; } Stamp;
static bool probe;
static Stamp pending = {-1, 0, 0};
static OSStatus pendingStatus;

static void probePublication(void) {
    if (!probe) return;
    probe = false;
    pendingStatus = GetZeroTimeStamp(NULL, kDevice, 1, &pending.frame, &pending.host, &pending.seed);
}

static Stamp readStamp(void) {
    Stamp s;
    assert(!GetZeroTimeStamp(NULL, kDevice, 1, &s.frame, &s.host, &s.seed));
    return s;
}

int main(void) {
    static _Alignas(16) unsigned char page[16384];
    static int16_t pcm[2 * SHENG_AUDIO_RING_FRAMES];
    const uint64_t anchor = (1ull << 54) + 17, start = 171;
    gControl = (void *)page;
    gControl->state = ShengAudioOutputReady;
    gControl->out_anchor_host = anchor;
    gHostTicksPerFrame = ticks;
    gOut = pcm;
    now = anchor + start * ticks;
    assert(!StartIO(NULL, kDevice, 1));
    const Stamp initial = readStamp();
    assert(initial.frame == start && initial.host == now && initial.seed);

    // A paused host clock, a sparse month of ticks, then irregular callbacks.
    const uint64_t month = 30ull * 86400 * SHENG_AUDIO_RATE;
    const uint64_t jumps[] = {0, month * ticks + 3, 1, 17, 977, 70000031, 5, 0};
    const UInt32 sizes[] = {128, 1024, 64, 480, 511, 256, 1, 0};
    Float32 data[2048];
    for (unsigned i = 0; i < 2048; ++i) data[i] = 0.25f;
    uint64_t cursor = 0;
    for (unsigned i = 0; i < sizeof(jumps)/sizeof(*jumps); ++i) {
        now += jumps[i];
        const uint64_t frame = (now - anchor) / ticks;
        const uint64_t expected = start + (frame - start) / kZeroPeriod * kZeroPeriod;
        Stamp s = readStamp();
        assert(s.seed == initial.seed && s.frame == expected && s.host == anchor + expected * ticks);
        if (cursor < frame) cursor = frame + 14400;
        AudioServerPlugInIOCycleInfo cycle = {{(double)frame}, {(double)cursor}};
        const uint64_t prior = gControl->out_written_host;
        assert(!DoIOOperation(NULL, kDevice, kOutStream, 1, kAudioServerPlugInIOOperationWriteMix,
                              sizes[i], &cycle, data, NULL));
        cursor += sizes[i];
        assert(gControl->out_written == cursor && gControl->out_written_host == (sizes[i] ? now : prior));
        assert(pcm[2 * ((cursor - 1) % SHENG_AUDIO_RING_FRAMES)] == 8191);
    }
    for (unsigned i = 0; i < 128; ++i) {
        Stamp old = readStamp();
        assert(!StartIO(NULL, kDevice, 2) && !StopIO(NULL, kDevice, 2));
        assert(readStamp().seed == old.seed);
        assert(!StopIO(NULL, kDevice, 1));
        reject = true;
        assert(StartIO(NULL, kDevice, 1) && !gIoUsers);
        reject = false;
        now += (i % 7) * ticks;
        assert(!StartIO(NULL, kDevice, 1));
        Stamp next = readStamp();
        assert(next.seed == old.seed + 1 && next.frame == (now - anchor) / ticks);
        assert(next.frame >= old.frame && next.host >= old.host && gControl->out_written == cursor);
    }
    assert(starts == 129 && stops == 128);
    puts("PASS paused clock, 30-day gap, jitter, variable frame counts, 128 restart cycles");

    now += (3ull * kZeroPeriod + 11) * ticks;
    const Stamp prior = readStamp();
    switches = 1;
    const Stamp raced = readStamp();
    const Stamp after = readStamp();
    assert(!switches && after.seed == prior.seed + 1);
    printf("interleaved frame=%.0f seed=%" PRIu64 " next=%.0f seed=%" PRIu64 "\n",
           raced.frame, raced.seed, after.frame, after.seed);
    if (raced.frame != after.frame || raced.host != after.host || raced.seed != after.seed) {
        puts("FAIL restart split the timestamp snapshot");
        return 1;
    }
    // Every attempted snapshot races another restart. Bound the callback's
    // work, leave all outputs untouched, and recover on the next stable read.
    switches = 64;
    Stamp invalid = {-1, 0, 0};
    assert(GetZeroTimeStamp(NULL, kDevice, 1, &invalid.frame, &invalid.host, &invalid.seed)
           == kAudioHardwareNotRunningError);
    assert(switches == 48 && invalid.frame == -1 && !invalid.host && !invalid.seed);
    switches = 0;
    const Stamp recovered = readStamp();
    assert(recovered.seed == after.seed + 16);
    puts("PASS coherent restart, bounded retries and recovery");

    // The writer is suspended after storing a new frame, so both generation
    // reads agree even though the frame is not yet committed. An equality
    // check alone would publish the new sample with the previous seed.
    assert(!StopIO(NULL, kDevice, 1));
    now += (kZeroPeriod + 53ull) * ticks;
    probe = true;
    assert(!StartIO(NULL, kDevice, 1) && !probe);
    const Stamp committed = readStamp();
    assert(committed.seed == recovered.seed + 1 && committed.frame == (now - anchor) / ticks);
    assert(committed.host == anchor + (uint64_t)committed.frame * ticks);
    if (pendingStatus != kAudioHardwareNotRunningError ||
        pending.frame != -1 || pending.host || pending.seed) {
        printf("FAIL partial restart status=%d frame=%.0f seed=%" PRIu64
               " committed=%.0f seed=%" PRIu64 "\n", pendingStatus, pending.frame,
               pending.seed, committed.frame, committed.seed);
        return 2;
    }
    // Verify the last permitted attempt can still return a coherent stamp.
    switches = 15;
    const Stamp last = readStamp();
    assert(!switches && last.seed == committed.seed + 15 && last.frame == (now - anchor) / ticks);
    assert(last.host == anchor + (uint64_t)last.frame * ticks);
    assert(!StopIO(NULL, kDevice, 1) && starts == stops);
    puts("PASS partial publication rejected, recovery and success on attempt 16");
}
