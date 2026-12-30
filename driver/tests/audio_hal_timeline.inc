// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included only by the output host test. Drive the HAL with synthetic Mach
// ticks; the oracle uses integer ticks from the anchor, never a rounded step.
enum { kTestOrigin = 12345 };
static UInt64 checkStamp(uint64_t frame, uint64_t hz, UInt64 expectedSeed, uint64_t *worst,
                         UInt64 *startHost) {
    Float64 sample = -1;
    UInt64 host = 0, seed = 0;
    assert(!(*driver)->GetZeroTimeStamp(driver,kDevice,1,&sample,&host,&seed));
    assert(sample == (Float64)frame && seed && (!expectedSeed || seed == expectedSeed));
    const uint64_t ideal = ctl->out_anchor_host + frame * hz / SHENG_AUDIO_RATE;
    const uint64_t error = host > ideal ? host - ideal : ideal - host;
    // Origin and elapsed ticks are truncated separately. Check the initial
    // offset and subsequent elapsed time independently to catch accumulation.
    if (!expectedSeed && !*startHost) {
        assert(error <= 1);
        *startHost = host;
    }
    const uint64_t elapsed = (frame - kTestOrigin) * hz / SHENG_AUDIO_RATE;
    const uint64_t delta = host - *startHost;
    assert(host <= simulatedHost && error <= 2);
    assert(delta + 1 >= elapsed && delta <= elapsed + 1);
    if (hz % SHENG_AUDIO_RATE == 0) assert(!error);
    if (error > *worst) *worst = error;
    Float64 repeated = -1;
    UInt64 again = 0, sameSeed = 0;
    assert(!(*driver)->GetZeroTimeStamp(driver,kDevice,1,&repeated,&again,&sameSeed));
    assert(repeated == sample && again == host && sameSeed == seed);
    return seed;
}

static void testClock(uint64_t hz) {
    const uint64_t origin = kTestOrigin, period = SHENG_AUDIO_RING_FRAMES;
    const uint64_t duration = 48ull * 3600 * SHENG_AUDIO_RATE;
    // Keep the clock monotone across runs, above double's exact integer range.
    const uint64_t anchor = (simulatedHost ? simulatedHost : (1ull << 54)) + 37;
    ctl->out_anchor_host = anchor;
    ctl->ticks_per_frame_q32 = (hz << 32) / SHENG_AUDIO_RATE;
    gHostTicksPerFrame = (Float64)hz / SHENG_AUDIO_RATE;
    simulatedHost = anchor + origin * hz / SHENG_AUDIO_RATE + 2;
    assert(!(*driver)->StartIO(driver,kDevice,1));
    uint64_t worst = 0;
    UInt64 startHost = 0;
    const UInt64 seed = checkStamp(origin,hz,0,&worst,&startHost);
    uint64_t frame = origin;
    while (frame + period <= origin + duration) {
        const uint64_t boundary = anchor + (frame + period) * hz / SHENG_AUDIO_RATE;
        simulatedHost = boundary - 2;
        checkStamp(frame,hz,seed,&worst,&startHost);
        frame += period;
        simulatedHost = boundary + 2;
        checkStamp(frame,hz,seed,&worst,&startHost);
    }
    simulatedHost = anchor + (origin + duration) * hz / SHENG_AUDIO_RATE;
    checkStamp(frame,hz,seed,&worst,&startHost);
    Float64 sample = -1;
    UInt64 host = 0, invalidSeed = 0;
    ++ctl->out_seq;
    assert((*driver)->GetZeroTimeStamp(driver,kDevice,1,&sample,&host,&invalidSeed));
    assert(sample == -1 && !host && !invalidSeed);
    ++ctl->out_seq;
    assert(checkStamp(frame,hz,0,&worst,&startHost) != seed);
    assert(!(*driver)->StopIO(driver,kDevice,1));
    printf("PASS 48h hz=%llu boundaries=%llu max_tick_error=%llu\n",
           (unsigned long long)hz,(unsigned long long)(duration/period),(unsigned long long)worst);
}

static void checkPeriod(uint64_t n, int16_t left, int16_t right) {
    enum { kPeriodFrames=SHENG_AUDIO_PERIOD_FRAMES, kChannels=SHENG_AUDIO_OUT_CHANNELS,
           kRingFrames=SHENG_AUDIO_RING_FRAMES };
    int16_t *g_outRing = pcm;
    int16_t dst[kPeriodFrames*kChannels] = {0};
    assert(ctl->out_written >= (n+1)*kPeriodFrames && ctl->out_written-n*kPeriodFrames <= kRingFrames);
    #include "R35Period.inc"
    for (unsigned i=0; i<kPeriodFrames; ++i) {
        assert(dst[2*i] == left && dst[2*i+1] == right);
        const unsigned slot = (n*kPeriodFrames+i) % kRingFrames;
        assert(!pcm[2*slot] && !pcm[2*slot+1]);
    }
}

// A finite timestamp can still move the writer beyond the reader's capacity.
// The legal end is exclusive, so exactly one ring must remain playable.
static void testOutputWindow(uint64_t n, Float32 *quiet, Float32 *silence) {
    enum { period=SHENG_AUDIO_PERIOD_FRAMES, ring=SHENG_AUDIO_RING_FRAMES };
    const uint64_t now = n*period;
    simulatedHost = ctl->out_anchor_host + now*400;
    assert(!writeFrames(now,quiet,period));
    assert(!writeFrames(now+ring-period,silence,period));
    const uint64_t published = ctl->out_written_host;
    assert(ctl->out_written == now+ring && published == simulatedHost);
    unsigned char previous[sizeof(ShengAudioDiag)];
    memcpy(previous,page+SHENG_AUDIO_DIAG_OFFSET,sizeof(previous));
    ++simulatedHost; // same frame, distinct host timestamp
    const OSStatus far = writeFrames(0x1p53,silence,period);
    const OSStatus over = writeFrames(now+ring-period+1,silence,period);
    assert(far == kAudioHardwareIllegalOperationError && over == kAudioHardwareIllegalOperationError);
    assert(ctl->out_written == now+ring && ctl->out_written_host == published);
    assert(!memcmp(previous,page+SHENG_AUDIO_DIAG_OFFSET,sizeof(previous)));
    checkPeriod(n,4095,-4095);
    assert(!writeFrames(now+period,quiet,period));
    checkPeriod(n+1,4095,-4095);
    puts("PASS exact ring end, one frame over, 2^53 and next valid mix");
}

static void testOutputTimeline(void) {
    const Float64 saved = gHostTicksPerFrame;
    testClock(1000000000);
    testClock(19198080);
    testClock(19201920);
    testClock(19200000);
    enum { period=SHENG_AUDIO_PERIOD_FRAMES, ring=SHENG_AUDIO_RING_FRAMES };
    // This period straddles both 2^32 frames and the end of the PCM ring.
    const uint64_t n = (1ull << 32) / period, t = n * period;
    const uint64_t lead = ctl->lead_frames + 2*period;
    Float32 loud[2*period], quiet[2*period], silence[2*period] = {0};
    for (unsigned i=0; i<2*period; ++i) {
        loud[i] = i%2 ? -1.f : 1.f;
        quiet[i] = i%2 ? -0.125f : 0.125f;
    }
    ctl->out_anchor_host = simulatedHost + 1;
    simulatedHost = ctl->out_anchor_host + (t-ring-period-lead)*400;
    assert(!(*driver)->StartIO(driver,kDevice,1));
    assert(!writeFrames(t-ring-period,loud,period));
    assert(!writeFrames(t-ring,loud,period));
    // Stop before the service takes either period. Do not clear the ring.
    assert(!(*driver)->StopIO(driver,kDevice,1));
    simulatedHost = ctl->out_anchor_host + (t-lead)*400;
    assert(!(*driver)->StartIO(driver,kDevice,1));
    assert(!(*driver)->StartIO(driver,kDevice,2));
    assert(!writeFrames(t,quiet,period));
    const unsigned at = 2*(t%ring);
    printf("recovery first=(%d,%d), gap=%d\n",pcm[at],pcm[at+1],pcm[at-2]);
    assert(pcm[at] == 4095 && pcm[at+1] == -4095);
    checkPeriod(n-1,0,0);
    // A simultaneous mix is legitimate. Silence must preserve the first
    // context, a second mix adds, and an obsolete lap cannot add again.
    assert(!writeFrames(t,silence,period) && pcm[at] == 4095);
    // Invalid input from one context must not erase another one's mix.
    Float32 invalid[] = {NAN, 0, 0, INFINITY};
    assert(!writeFrames(t,invalid,2));
    assert(pcm[at] == 4095 && pcm[at+1] == -4095);
    assert(pcm[at+2] == 4095 && pcm[at+3] == -4095);
    AudioServerPlugInIOCycleInfo cycle = {0};
    cycle.mOutputTime.mSampleTime = (Float64)t;
    assert(!(*driver)->DoIOOperation(driver,kDevice,kOutStream,2,kAudioServerPlugInIOOperationWriteMix,
                                    period,&cycle,quiet,NULL));
    assert(!writeFrames(t-ring,loud,period));
    assert(!writeFrames(t+ring,loud,0));
    assert(ctl->out_written == t+period);
    // Clip only the obsolete prefix. Its slot aliases the final live frame.
    Float32 pair[] = {1,-1,0.25f,-0.25f};
    const unsigned tail = 2*((t+period)%ring);
    assert(!writeFrames(t+period-ring-1,pair,2));
    assert(pcm[tail] == 8191 && pcm[tail+1] == -8191);
    assert(ctl->out_written == t+period);
    checkPeriod(n,8190,-8190);
    // Reusing that oldest slot must discard the preceding lap, even when
    // there is no gap and the previous write ended exactly at the slot.
    assert(!writeFrames(t+period,quiet,period));
    checkPeriod(n+1,4095,-4095);
    testOutputWindow(n+2,quiet,silence);
    // Fifteen laps later, a mix starts inside the first period and extends
    // beyond the published end. Preserve the overlap and initialize the tail.
    const uint64_t later = t+15ull*ring;
    simulatedHost = ctl->out_anchor_host+(later-lead)*400;
    assert(!writeFrames(later,quiet,period));
    assert(!writeFrames(later+period/2,quiet,period));
    assert(!writeFrames(later+period,quiet,period));
    assert(!writeFrames(later,quiet,period/2));
    assert(!writeFrames(later+period+period/2,quiet,period/2));
    assert(ctl->out_written == later+2*period);
    checkPeriod(later/period,8190,-8190);
    checkPeriod(later/period+1,8190,-8190);
    puts("PASS interleaved half-period writes across ring wrap");
    assert(!(*driver)->StopIO(driver,kDevice,2));
    assert(!(*driver)->StopIO(driver,kDevice,1));
    simulatedHost = 0;
    gHostTicksPerFrame = saved;
    puts("PASS output recovery across wrap, silent gap, overlapping contexts and late replay");
}
