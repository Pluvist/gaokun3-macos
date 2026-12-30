// SPDX-License-Identifier: BSD-2-Clause-Patent
// R35 setupSharedRings and submitPeriod, output only. Immutable geometry
// and the clock origin are private; no caller-provided DMA addresses.
constexpr unsigned kRingFrames=SHENG_AUDIO_RING_FRAMES,kChannels=2,kPeriodFrames=480;
static_assert(kChannels==SHENG_AUDIO_OUT_CHANNELS && kPeriodFrames==SHENG_AUDIO_PERIOD_FRAMES &&
              SHENG_AUDIO_RATE==48000 && kRingFrames==65536);
IOBufferMemoryDescriptor *controlMemory=nullptr,*outputMemory=nullptr;
ShengAudioControl *ctl=nullptr;
int16_t *g_outRing=nullptr;
uint64_t anchor=0;
uint32_t serving=0,want=0,workerUp=0,starts=0,stops=0;
uint32_t peak=0,periods=0,sound=0,under=0;
int playbackError=0;
bool publishing=false;
unsigned sourceMode=0;
PaGuard amp{};
uint64_t timeUs() {
    uint64_t ns=0;
    absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
    return ns/1000;
}
static uint64_t framesNow() {
    uint64_t ns=0;
    const uint64_t now=mach_absolute_time();
    if (now<=anchor) return 0;
    absolutetime_to_nanoseconds(now-anchor,&ns);
    return (ns/1000)*48/1000;
}
static bool mixPeriod(uint64_t n,int16_t *dst,SpeakerLevel &level) {
    const auto written=__atomic_load_n(&ctl->out_written,__ATOMIC_ACQUIRE);
    if (written<(n+1)*kPeriodFrames || written-n*kPeriodFrames>kRingFrames) {
        ++under;
        bzero(dst,PcmQueue::bytes);
        return false;
    }
#include "R35Period.inc"
    level.apply(dst);
    return true;
}
// Wake hints only. Never skip a ring scan based on shared cursors:
// an overlapping write may leave out_written unchanged.
static uint64_t scannedEnd=0,scannedHost=0;
static bool outputUpdated() {
    const auto end=__atomic_load_n(&scannedEnd,__ATOMIC_RELAXED);
    const auto host=__atomic_load_n(&scannedHost,__ATOMIC_RELAXED);
    return end!=__atomic_load_n(&ctl->out_written,__ATOMIC_ACQUIRE) ||
           host!=__atomic_load_n(&ctl->out_written_host,__ATOMIC_RELAXED);
}
// Never wake the PA for a client that only holds the device open.
static bool recentOutput() {
    const auto host=__atomic_load_n(&ctl->out_written_host,__ATOMIC_RELAXED);
    const auto end=__atomic_load_n(&ctl->out_written,__ATOMIC_ACQUIRE);
    const bool playable=playableOutput<kPeriodFrames,kRingFrames>(g_outRing,framesNow(),end);
    __atomic_store_n(&scannedEnd,end,__ATOMIC_RELAXED);
    __atomic_store_n(&scannedHost,host,__ATOMIC_RELAXED);
    return playable;
}
static int runClocks(unsigned);
uint32_t micWant=0;
static bool requested(const uint32_t &flag) {return __atomic_load_n(&flag,__ATOMIC_ACQUIRE)!=0;}
static int serveInput(bool together);
// R35 uses one owner for GLINK and the shared APM address space. Re-evaluate
// both clients after every drain, including starts received during teardown.
static void audioWorker(void *,wait_result_t) {
    thread_set_thread_name(current_thread(),"gaokun-audio");
    for (;;) {
        if (requested(want) || requested(micWant)) {
            if (__atomic_exchange_n(&gBusy,true,__ATOMIC_ACQUIRE)) { IOSleep(5);continue; }
            // The request can change while we scan up to a full HAL ring.
            const bool playing=requested(want) && recentOutput() && requested(want);
            const auto recording=__atomic_load_n(&micWant,__ATOMIC_ACQUIRE);
            if (!recording && !playing) {
                __atomic_store_n(&gBusy,false,__ATOMIC_RELEASE);
                // No graph is active. Unrelated IPCC activity must not
                // trigger repeated scans of a silent HAL ring.
                if (requested(want)) IOSleep(10);
                continue;
            }
            if (playing) ++starts;
            gState.error=recording ? serveInput(playing) : runClocks(14);
            if (playing) ++stops;
            if (gState.error && (!recording || speakerFault || audioMap.retained || audioMap.pending)) {
                __atomic_store_n(&playbackError,gState.error,__ATOMIC_RELEASE);
                __atomic_store_n(&micWant,0u,__ATOMIC_RELEASE);
                __atomic_store_n(&want,0u,__ATOMIC_RELEASE);
                __atomic_and_fetch(&ctl->state,~uint32_t(ShengAudioOutputReady),__ATOMIC_RELEASE);
            } else if (gState.error) {
                // A recoverable timeout belongs to the old input request.
                // Leave a newer Start for the next worker iteration.
                auto expected=recording;
                __atomic_compare_exchange_n(&micWant,&expected,0u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
            }
            __atomic_store_n(&gBusy,false,__ATOMIC_RELEASE);
            continue;
        }
        if (retireAudioWorker(workerUp,[]{return requested(want) || requested(micWant);})) break;
    }
    thread_terminate(current_thread());
}
static void releaseOutputMemory() {
    ctl=nullptr;g_outRing=nullptr;
    outputMemory->complete();controlMemory->complete();
    OSSafeReleaseNULL(outputMemory);OSSafeReleaseNULL(controlMemory);
}
static int publishOutput(bool boot=false) {
    if (publishing || speakerFault || !spk.restored || audioMap.retained || audioMap.pending ||
        gGraph.uncertain() || gVotes.uncertain() || gState.error || pcm.count || pcm.failed ||
        !spk.dev[0] || !spk.dev[1] || spk.pa[0] || spk.pa[1]) return -EBUSY;
    // Boot only identifies the two powered-down speakers. No sound,
    // graph or PCM mapping until CoreAudio actually supplies samples.
    if (boot ? (spk.at!=7 || !routeStable || !AudioDma::available(audioRoute)) :
        (!audioMap.restored || amp.muted!=3 || amp.enabled!=3 || sourceMode!=12 || pcm.done!=88))
        return -EBUSY;
    const IOOptionBits opts=IOOptionBits(kIODirectionInOut)|kIOMemoryKernelUserShared;
    const unsigned ringBytes=kRingFrames*kChannels*sizeof(int16_t);
    auto *cm=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,opts,16384,16384);
    auto *om=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,opts,ringBytes,16384);
    const bool c=cm && cm->getBytesNoCopy() && cm->prepare()==kIOReturnSuccess;
    const bool o=om && om->getBytesNoCopy() && om->prepare()==kIOReturnSuccess;
    if (!c || !o) {
        if (c) cm->complete();
        if (o) om->complete();
        OSSafeReleaseNULL(cm);OSSafeReleaseNULL(om);
        return -ENOMEM;
    }
    bzero(cm->getBytesNoCopy(),16384);
    bzero(om->getBytesNoCopy(),ringBytes);
    ctl=static_cast<ShengAudioControl *>(cm->getBytesNoCopy());
    g_outRing=static_cast<int16_t *>(om->getBytesNoCopy());
    ctl->rate=48000;ctl->out_channels=kChannels;ctl->period_frames=kPeriodFrames;
    ctl->ring_frames=kRingFrames;ctl->lead_frames=30*kPeriodFrames;
    uint64_t ticks=0;
    nanoseconds_to_absolutetime(1000000000ULL,&ticks);
    ctl->ticks_per_frame_q32=(ticks<<32)/48000;
    ctl->out_anchor_host=anchor=mach_absolute_time();
    ctl->state=ShengAudioOutputReady;
    ctl->version=SHENG_AUDIO_VERSION;
    __atomic_store_n(&ctl->magic,SHENG_AUDIO_MAGIC,__ATOMIC_RELEASE);
    controlMemory=cm;outputMemory=om;
    publishing=true;
    void *handle=OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { releaseOutputMemory();return -92; }
    gaokun_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle)) { releaseOutputMemory();return -93; }
    __atomic_store_n(&serving,1u,__ATOMIC_RELEASE);
    sheng_audio_service_start();
    if (native_audio_service[0]!=1) {
        __atomic_store_n(&serving,0u,__ATOMIC_RELEASE);
        releaseOutputMemory();
        return -94;
    }
    return 0;
}
