// SPDX-License-Identifier: BSD-2-Clause-Patent
// An independent CoreAudio input connection, with its own read-only control
// and sample mappings. The client cannot write positions or DMA addresses.
constexpr unsigned micBytes=kRingFrames*sizeof(int16_t);
IOBufferMemoryDescriptor *micControlPage=nullptr,*micSamplePages=nullptr;
ShengAudioControl *micControl=nullptr;
IOLock *micPublishLock=nullptr;
int16_t *micRing=nullptr;
uint32_t micReady=0,micOpens=0,micStops=0;

static int publishMic() {
    if (__atomic_load_n(&micReady,__ATOMIC_ACQUIRE) || !ctl || !anchor) return -EBUSY;
    const IOOptionBits opts=IOOptionBits(kIODirectionInOut)|kIOMemoryKernelUserShared;
    auto *cm=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,opts,16384,16384);
    auto *sm=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,opts,micBytes,16384);
    const bool c=cm && cm->getBytesNoCopy() && cm->prepare()==kIOReturnSuccess;
    const bool s=sm && sm->getBytesNoCopy() && sm->prepare()==kIOReturnSuccess;
    auto *lock=c && s ? IOLockAlloc() : nullptr;
    if (!lock) {
        if (c) cm->complete();
        if (s) sm->complete();
        OSSafeReleaseNULL(cm);OSSafeReleaseNULL(sm);
        return -ENOMEM;
    }
    bzero(cm->getBytesNoCopy(),16384);
    bzero(sm->getBytesNoCopy(),micBytes);
    micPublishLock=lock;
    micControlPage=cm;micSamplePages=sm;
    micControl=static_cast<ShengAudioControl *>(cm->getBytesNoCopy());
    micRing=static_cast<int16_t *>(sm->getBytesNoCopy());
    micControl->rate=48000;micControl->in_channels=1;
    micControl->period_frames=kPeriodFrames;micControl->ring_frames=kRingFrames;
    uint64_t ticks=0;
    nanoseconds_to_absolutetime(1000000000ULL,&ticks);
    micControl->ticks_per_frame_q32=(ticks<<32)/48000;
    micControl->in_anchor_host=anchor;
    micControl->state=ShengAudioInputReady;
    micControl->version=SHENG_AUDIO_VERSION;
    __atomic_store_n(&micControl->magic,SHENG_AUDIO_MAGIC,__ATOMIC_RELEASE);
    __atomic_store_n(&micReady,1u,__ATOMIC_RELEASE);
    return 0;
}
static void sendMicPeriod(MicTimeline &timeline,const int16_t *src,unsigned frames,uint32_t session) {
    const auto now=framesNow();
    if (session!=__atomic_load_n(&micWant,__ATOMIC_ACQUIRE)) return;
    // A poll timestamps the tail of the ready batch. Dating the head at
    // that time can turn three queued periods into a false clock jump.
    const auto previous=timeline.cursor;
    if (timeline.align(now,input.readyFrames())) {
        // HAL reads behind the writer. Preserve the still-valid history
        // and silence only the missing interval, including across wrap.
        const auto gap=timeline.cursor-previous;
        if (timeline.cursor<previous || gap>=kRingFrames) {
            __atomic_store_n(&micControl->in_written,0ULL,__ATOMIC_RELEASE);
            bzero(micRing,micBytes);
        } else {
            const unsigned offset=previous%kRingFrames;
            const unsigned head=gap<kRingFrames-offset?unsigned(gap):kRingFrames-offset;
            bzero(micRing+offset,head*sizeof(int16_t));
            if (gap>head) bzero(micRing,(gap-head)*sizeof(int16_t));
        }
    }
    const unsigned at=timeline.cursor%kRingFrames;
    const unsigned first=frames<kRingFrames-at?frames:kRingFrames-at;
    memcpy(micRing+at,src,first*sizeof(int16_t));
    if (frames>first) memcpy(micRing,src+first,(frames-first)*sizeof(int16_t));
    // Serialize only the final session check and publication with Stop.
    // The worker clears the ring before starting the next graph.
    IOLockLock(micPublishLock);
    if (session==__atomic_load_n(&micWant,__ATOMIC_ACQUIRE)) {
        timeline.cursor+=frames;
        micControl->in_frames+=frames;
        __atomic_store_n(&micControl->in_written,timeline.cursor,__ATOMIC_RELEASE);
        __atomic_or_fetch(&micControl->state,ShengAudioInputRunning,__ATOMIC_RELEASE);
    }
    IOLockUnlock(micPublishLock);
}

struct DuplexStats {
    uint32_t runs=0,reads=0,writes=0,overlap=0,signal=0;
    int result=0;
};
DuplexStats both{};
static int serveInput(bool together) {
    if (micFault || !micControl || audioMap.pending || audioMap.retained ||
        gGraph.uncertain() || gVotes.uncertain()) return -EBUSY;
    mic={};mic.mode=together?26:25;
    bias={};input={};audioMap={};
    streamSteps=streamAt=streamStatus=0;
    ++micOpens;
    int rc=runClocks(mic.mode);
    __atomic_and_fetch(&micControl->state,~uint32_t(ShengAudioInputRunning),__ATOMIC_RELEASE);
    __atomic_store_n(&micControl->in_written,0ULL,__ATOMIC_RELEASE);
    bzero(micRing,micBytes);
    micControl->in_frames=0;
    if (!mic.error) mic.error=rc;
    gState.stage=16;
    ++micStops;
    if (together) {
        ++both.runs;
        both.reads=input.done;both.writes=pcm.done;both.result=rc;
    }
    return rc;
}
