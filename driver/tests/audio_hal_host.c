// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapted from UniXNU-tb710fu/tests/tb710fu_audio_output_test.c (4c507c15).
// Exercise Apple's interface, no installed audio device or sound output.
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <sys/mman.h>
#include <assert.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ShengAudioAbi.h"

static AudioServerPlugInDriverRef driver;
static UInt32 property(AudioObjectID obj, AudioObjectPropertySelector sel,
                       AudioObjectPropertyScope scope, void *out, UInt32 bytes) {
    const AudioObjectPropertyAddress address = {sel, scope, kAudioObjectPropertyElementMain};
    UInt32 n = 0, expected = 0;
    assert(!(*driver)->GetPropertyDataSize(driver,obj,0,&address,0,NULL,&expected));
    assert(!(*driver)->GetPropertyData(driver,obj,0,&address,0,NULL,bytes,&n,out));
    assert(n<=bytes && n==expected);
    return n;
}
static UInt32 deviceCount(void) {
    AudioObjectID device = kAudioObjectUnknown;
    return property(kAudioObjectPlugInObject,kAudioPlugInPropertyDeviceList,
                    kAudioObjectPropertyScopeGlobal,&device,sizeof(device))/sizeof(device);
}

#ifndef GK3_MIC_TEST
#define GK3_MIC_TEST 0
#endif
#if TEST_SIGNED_HAL
int main(int argc,char **argv) {
    assert(argc==2);
    void *image=dlopen(argv[1],RTLD_NOW|RTLD_LOCAL);
    if (!image) fprintf(stderr,"%s\n",dlerror());
    assert(image);
    void *(*create)(CFAllocatorRef,CFUUIDRef)=dlsym(image,GK3_MIC_TEST ? "GaokunMic_Create" : "GaokunAudio_Create");
    assert(create && !create(NULL,IUnknownUUID));
    driver=create(NULL,kAudioServerPlugInTypeUUID);
    assert(driver && *driver && !deviceCount());
    assert(!dlsym(image,"PipaAudio_Create"));
    assert(!dlclose(image));
    puts("PASS signed arm64e HAL factory, no device before readiness");
}
#else
#include "QcomGpr.h"
#include "QcomAudioReach.h"
static _Alignas(16384) unsigned char page[16384];
static _Alignas(16384) int16_t pcm[SHENG_AUDIO_RING_FRAMES*2];
static ShengAudioControl *const ctl=(void *)page;
static unsigned mode, maps, unmaps, opens, closes, starts, stops, notices;
static bool rejectStart;
static io_service_t fakeService(mach_port_t port,CFDictionaryRef match) {
    (void)port;
    CFRelease(match);
    return mode ? 1 : IO_OBJECT_NULL;
}
static kern_return_t connect(io_service_t obj,task_t task,uint32_t type,io_connect_t *out) {
    (void)task;
    assert(obj==1 && type==GK3_MIC_TEST);
    *out=1;++opens;
    return KERN_SUCCESS;
}
static kern_return_t disconnect(io_connect_t port) {
    assert(port==1);
    ++closes;
    return KERN_SUCCESS;
}
static kern_return_t map(io_connect_t port,uint32_t type,task_t task,mach_vm_address_t *addr,
                          mach_vm_size_t *size,IOOptionBits flags) {
    (void)task;(void)flags;
    assert(port==1 && (!type || type==(GK3_MIC_TEST?ShengAudioMemoryInput:ShengAudioMemoryOutput)));
    assert(!!(flags&kIOMapReadOnly)==GK3_MIC_TEST);
    *addr=(uintptr_t)(type ? (void *)pcm : page);
    *size=type ? sizeof(pcm) : sizeof(page);
    if ((mode==2 && !type) || (mode==3 && type)) *size=16;
    ++maps;
    return KERN_SUCCESS;
}
static kern_return_t unmap(io_connect_t port,uint32_t type,task_t task,mach_vm_address_t addr) {
    (void)task;
    assert(port==1 && addr==(uintptr_t)(type ? (void *)pcm : page));
    ++unmaps;
    return KERN_SUCCESS;
}
static kern_return_t recordCall(io_connect_t port,uint32_t selector,const uint64_t *in,
                                uint32_t n,uint64_t *out,uint32_t *nout) {
    assert(port==1 && !in && !n && !out && !nout);
#if GK3_MIC_TEST
    assert(selector==ShengAudioStartInput || selector==ShengAudioStopInput);
    if (selector==ShengAudioStartInput) {
        if (rejectStart) return kIOReturnError;
        ++starts;
        ctl->state|=ShengAudioInputRunning;
    } else {++stops;ctl->state&=~ShengAudioInputRunning;}
#else
    assert(selector<=ShengAudioStopOutput);
    if (selector==ShengAudioStartOutput) {
        if (rejectStart) return kIOReturnError;
        ++starts;
        ctl->state|=ShengAudioOutputRunning;
    } else {++stops;ctl->state&=~ShengAudioOutputRunning;}
#endif
    return KERN_SUCCESS;
}
static OSStatus changed(AudioServerPlugInHostRef host,AudioObjectID object,UInt32 count,
                        const AudioObjectPropertyAddress *list) {
    assert(host && object==5 && count==2 && list);
    ++notices;
    return 0;
}
#define IOServiceGetMatchingService fakeService
#define IOServiceOpen connect
#define IOObjectRelease(obj) ((void)(obj))
#define IOServiceClose disconnect
#define IOConnectMapMemory64 map
#define IOConnectUnmapMemory64 unmap
#define IOConnectCallScalarMethod recordCall
#define mlock(a,n) ((int)((void)(a),(void)(n),0))
#if !GK3_MIC_TEST
static uint64_t simulatedHost;
static uint64_t outputHost(void) {
    return simulatedHost ? simulatedHost : mach_absolute_time();
}
#define mach_absolute_time outputHost
#endif
#include "PipaAudioPlugIn.c"
#if !GK3_MIC_TEST
#undef mach_absolute_time
#endif

static OSStatus volume(float v) {
    const AudioObjectPropertyAddress a={kAudioLevelControlPropertyScalarValue,kAudioObjectPropertyScopeGlobal,0};
    return (*driver)->SetPropertyData(driver,kVolume,0,&a,0,NULL,sizeof(v),&v);
}
#if GK3_MIC_TEST
static OSStatus readFrames(double sample, Float32 *data, UInt32 count) {
    AudioServerPlugInIOCycleInfo cycle={0};
    cycle.mInputTime.mSampleTime=sample;
    return (*driver)->DoIOOperation(driver,kDevice,kInStream,1,kAudioServerPlugInIOOperationReadInput,
                                   count,&cycle,data,NULL);
}
int main(void) {
    driver=GaokunMic_Create(NULL,kAudioServerPlugInTypeUUID);
    AudioServerPlugInHostInterface host={.PropertiesChanged=changed};
    assert(driver && !(*driver)->Initialize(driver,&host));
    assert(!deviceCount());
    mode=1;
    *ctl=(ShengAudioControl){.magic=SHENG_AUDIO_MAGIC,.version=SHENG_AUDIO_VERSION,
        .rate=48000,.in_channels=1,.ring_frames=SHENG_AUDIO_RING_FRAMES,.period_frames=480,
        .ticks_per_frame_q32=(uint64_t)(gHostTicksPerFrame*4294967296.0),
        .in_anchor_host=mach_absolute_time(),.state=ShengAudioOutputReady};
    assert(connectService() && !deviceCount() && !starts);
    ctl->state|=ShengAudioInputReady;
    assert(!connectService() && deviceCount()==1 && !starts);
    AudioObjectID stream=0;
    assert(!property(kDevice,kAudioDevicePropertyStreams,kAudioObjectPropertyScopeOutput,&stream,4));
    assert(property(kDevice,kAudioDevicePropertyStreams,kAudioObjectPropertyScopeInput,&stream,4)==4);
    assert(stream==kInStream);
    AudioStreamBasicDescription fmt={0};
    property(stream,kAudioStreamPropertyVirtualFormat,kAudioObjectPropertyScopeGlobal,&fmt,sizeof(fmt));
    assert(fmt.mSampleRate==48000 && fmt.mChannelsPerFrame==1 && fmt.mBitsPerChannel==32);
    Boolean will=true, inPlace=false;
    assert(!(*driver)->WillDoIOOperation(driver,kDevice,1,kAudioServerPlugInIOOperationWriteMix,&will,&inPlace) && !will);
    rejectStart=true;
    assert((*driver)->StartIO(driver,kDevice,1) && !gIoUsers);
    rejectStart=false;
    assert(!(*driver)->StartIO(driver,kDevice,1) && !(*driver)->StartIO(driver,kDevice,2) && starts==1);
    pcm[0]=16384;pcm[1]=-8192;
    ctl->in_written=2;
    Float32 x[3]={};
    assert(!readFrames(0,x,3) && x[0]==0.5f && x[1]==-0.25f && x[2]==0);
    assert(!volume(0) && !readFrames(0,x,3) && !x[0] && !x[1]);
    assert(!volume(1) && !readFrames(0,x,3) && x[0]==1);
    assert(readFrames(NAN,x,1) && readFrames(-1,x,1));
    assert(!(*driver)->StopIO(driver,kDevice,1) && !stops);
    assert(!(*driver)->StopIO(driver,kDevice,2) && stops==1 && readFrames(0,x,1));
    puts("PASS input-only HAL, zero I/O at load, read-only mapping, mono read, gain, mute, stop");
}
#else
static OSStatus writeFrames(double sample, Float32 *data, UInt32 count) {
    AudioServerPlugInIOCycleInfo cycle={0};
    cycle.mOutputTime.mSampleTime=sample;
    return (*driver)->DoIOOperation(driver,kDevice,kOutStream,1,kAudioServerPlugInIOOperationWriteMix,
                                   count,&cycle,data,NULL);
}
#include "audio_hal_timeline.inc"
// R35 submitPeriod reads across the ring boundary, clears consumed
// samples, then passes a 10 ms packet to AudioReach. No SMMU or DSP here.
static void testPeriod(void) {
    enum {kPeriodFrames=SHENG_AUDIO_PERIOD_FRAMES,kChannels=SHENG_AUDIO_OUT_CHANNELS,
          kRingFrames=SHENG_AUDIO_RING_FRAMES};
    const uint64_t n=kRingFrames/kPeriodFrames;
    const uint64_t slot=n%8;
    const uint64_t addr=0x110200000ull+slot*4096;
    int16_t *g_outRing=pcm;
    int16_t dst[kPeriodFrames*kChannels]={0};
    #include "R35Period.inc"
    const unsigned last=(kRingFrames-1-n*kPeriodFrames)*kChannels;
    assert(dst[last]==32767 && dst[last+1]==-32767);
    assert(dst[last+2]==16383 && dst[last+3]==-8191 && !pcm[0] && !pcm[kRingFrames*2-1]);
    uint8_t message[GPR_MAX_PACKET]={0};
    const uint32_t token=(uint32_t)n, port=0x2002, handle=7;
    const uint32_t size=ar_write(message,sizeof(message),port,token,addr,handle,sizeof(dst));
    GprPacket cmd={0};
    assert(sizeof(dst)==1920 && size==68 && gpr_decode(message,size,&cmd)==GprOk);
    assert(cmd.opcode==AR_OP_WRITE && cmd.src_port==port && cmd.dst_port==AR_IID_PLAY_SHMEM && cmd.token==token);
    uint32_t data[4];
    memcpy(data,cmd.payload,sizeof(data));
    assert((data[0]|((uint64_t)data[1]<<32))==addr && data[2]==handle && data[3]==sizeof(dst));
    GprPacket ack={.src_domain=GPR_DOMAIN_ADSP,.dst_domain=GPR_DOMAIN_APPS,.src_port=cmd.dst_port,
                   .dst_port=port,.token=token,.opcode=AR_OP_WRITE_DONE};
    data[3]=0;
    const uint32_t bytes=gpr_encode(message,sizeof(message),&ack,data,sizeof(data));
    ArAnswer answer={0};
    assert(bytes==40 && ar_parse(message,bytes,&answer)==ArWriteDone);
    assert(!answer.status && answer.address==addr && answer.handle==handle && answer.token==token);
    puts("PASS CoreAudio mix -> R35 480-frame stereo period -> GPR WRITE and simulated WRITE_DONE");
}

int main(void) {
    driver=GaokunAudio_Create(NULL,kAudioServerPlugInTypeUUID);
    AudioServerPlugInHostInterface host={.PropertiesChanged=changed};
    assert(driver && !(*driver)->Initialize(driver,&host));
    assert(!deviceCount() && (*driver)->StartIO(driver,kDevice,1));
    mode=1;
    assert(connectService() && opens==closes && maps==unmaps);
    *ctl=(ShengAudioControl){.magic=SHENG_AUDIO_MAGIC,.version=SHENG_AUDIO_VERSION,
        .rate=48000,.out_channels=2,.ring_frames=SHENG_AUDIO_RING_FRAMES,.period_frames=480,
        .lead_frames=14400,.ticks_per_frame_q32=(uint64_t)(gHostTicksPerFrame*4294967296.0),
        .out_anchor_host=mach_absolute_time()};
    assert(connectService() && !deviceCount());
    ctl->state=ShengAudioOutputReady;
    ctl->rate=44100;
    assert(connectService() && !deviceCount());
    ctl->rate=48000;
    for (mode=2;mode<=3;++mode) assert(connectService() && !deviceCount() && maps==unmaps && opens==closes);
    mode=1;
    assert(!connectService() && deviceCount()==1 && maps==unmaps+2);
    AudioObjectID streams[2]={0};
    assert(!property(kDevice,kAudioDevicePropertyStreams,kAudioObjectPropertyScopeInput,streams,sizeof(streams)));
    assert(property(kDevice,kAudioDevicePropertyStreams,kAudioObjectPropertyScopeOutput,streams,sizeof(streams))==4);
    assert(streams[0]==kOutStream);
    AudioStreamBasicDescription fmt={0};
    property(kOutStream,kAudioStreamPropertyVirtualFormat,kAudioObjectPropertyScopeGlobal,&fmt,sizeof(fmt));
    assert(fmt.mSampleRate==48000 && fmt.mChannelsPerFrame==2 && fmt.mBitsPerChannel==32);
    Boolean will=true, inPlace=false;
    assert(!(*driver)->WillDoIOOperation(driver,kDevice,1,kAudioServerPlugInIOOperationReadInput,&will,&inPlace) && !will);
    // The three-frame write at ring-1 ends at ring+2. Fix the playhead
    // at frame 2 so the original wrap test uses exactly one ring of lead.
    simulatedHost = ctl->out_anchor_host + (uint64_t)ceil(2*gHostTicksPerFrame);
    rejectStart=true;
    assert((*driver)->StartIO(driver,kDevice,1) && !gIoUsers);
    rejectStart=false;
    assert(!(*driver)->StartIO(driver,kDevice,1) && !(*driver)->StartIO(driver,kDevice,2) && starts==1);
    Float64 time=0;UInt64 ticks=0,seed=0;
    assert(!(*driver)->GetZeroTimeStamp(driver,kDevice,1,&time,&ticks,&seed) && ticks && seed);
    ctl->out_seq=1;
    assert((*driver)->GetZeroTimeStamp(driver,kDevice,1,&time,&ticks,&seed));
    ctl->out_seq=2;
    const UInt32 n=SHENG_AUDIO_RING_FRAMES;
    Float32 values[]={1,-1,0.5f,-0.25f,NAN,INFINITY};
    assert(!writeFrames(n-1,values,3) && !pcm[0] && !pcm[n*2-1]);
    assert(volume(NAN) && !volume(1.0f) && notices==1);
    assert(writeFrames(NAN,values,3) && writeFrames(-1,values,3) && writeFrames(0,values,n+1));
    assert(!writeFrames(n-1,values,3));
    assert(pcm[2*n-2]==32767 && pcm[2*n-1]==-32767 && pcm[0]==16383 && pcm[1]==-8191);
    assert(!pcm[2] && !pcm[3] && ctl->out_written==n+2);
    testPeriod();
    assert(!(*driver)->StopIO(driver,kDevice,1) && !stops);
    assert(!(*driver)->StopIO(driver,kDevice,2) && stops==1 && writeFrames(n,values,3));
    simulatedHost = 0;
    testOutputTimeline();
    ctl->state=0;
    assert(!deviceCount() && (*driver)->StartIO(driver,kDevice,1));
    puts("PASS output-only HAL, no service, size guards, rate, stereo wrap, mute, timestamps and close");
}
#endif
#endif
