// SPDX-License-Identifier: BSD-2-Clause-Patent
// A short CoreAudio input test. Device UID is fixed. Never write PCM.
#import <AppKit/AppKit.h>
#import <AVFoundation/AVFoundation.h>
#import <CoreAudio/CoreAudio.h>
#include <stdatomic.h>
#include <math.h>
#include <stdio.h>
#include <unistd.h>

static _Atomic unsigned delivered, nonzero, peak, clipped, malformed;
static OSStatus sample(AudioObjectID self, const AudioTimeStamp *now, const AudioBufferList *input,
                       const AudioTimeStamp *it, AudioBufferList *out,const AudioTimeStamp *ot,void *ctx) {
    if (!input || input->mNumberBuffers!=1 || input->mBuffers[0].mNumberChannels!=1 ||
        !input->mBuffers[0].mData || input->mBuffers[0].mDataByteSize%4) {
        ++malformed;
        return 0;
    }
    const float *a=input->mBuffers[0].mData;
    unsigned count=input->mBuffers[0].mDataByteSize/4;
    unsigned nz=0,p=0,clip=0;
    for (unsigned i=0;i<count;++i) {
        if (!isfinite(a[i])) {++malformed;return 0;}
        float absval=fabsf(a[i]);
        if (absval>=1) ++clip;
        unsigned level=(unsigned)(fminf(1,absval)*32768);
        if (level) ++nz;
        if (level>p) p=level;
    }
    nonzero+=nz;clipped+=clip;
    if (p>peak) peak=p;
    delivered+=count;
    return 0;
}
static AudioDeviceID lookup(void) {
    AudioObjectPropertyAddress addr={kAudioHardwarePropertyTranslateUIDToDevice,kAudioObjectPropertyScopeGlobal,0};
    CFStringRef uid=CFSTR("Gaokun3Mic");
    UInt32 bytes=sizeof(AudioDeviceID);
    AudioDeviceID dev=0;
    OSStatus status=AudioObjectGetPropertyData(kAudioObjectSystemObject,&addr,sizeof(uid),&uid,&bytes,&dev);
    if (status || !dev) return 0;
    addr=(AudioObjectPropertyAddress){kAudioDevicePropertyNominalSampleRate,kAudioObjectPropertyScopeGlobal,0};
    Float64 rate=0;
    bytes=sizeof(rate);
    if (AudioObjectGetPropertyData(dev,&addr,0,NULL,&bytes,&rate) || rate!=48000) return 0;
    return dev;
}
static void measure(void) {
    AudioDeviceID dev=lookup();
    if (!dev) {puts("input device absent");return;}
    AudioDeviceIOProcID proc=NULL;
    OSStatus err=AudioDeviceCreateIOProcID(dev,sample,NULL,&proc);
    if (!err) {
        err=AudioDeviceStart(dev,proc);
        if (!err) {
            usleep(2200000);
            err=AudioDeviceStop(dev,proc);
        }
        AudioDeviceDestroyIOProcID(dev,proc);
    }
    printf("rate=48000 err=%d frames=%u nonzero=%u peak=%u clip=%u bad=%u\n",(int)err,
            delivered,nonzero,peak,clipped,malformed);
}
int main(int argc, char **argv) {
    @autoreleasepool {
        setbuf(stdout,NULL);
        if (argc>1 && !strcmp(argv[1],"--list")) {printf("device=%u\n",lookup());return 0;}
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyAccessory];
        if (!lookup()) {puts("no microphone endpoint");return 2;}
        puts("requesting CoreAudio input");
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeAudio completionHandler:^(BOOL allowed) {
            if (allowed) measure(); else puts("permission denied");
            dispatch_async(dispatch_get_main_queue(), ^{[NSApp terminate:nil];});
        }];
        [NSApp run];
        return 0;
    }
}
