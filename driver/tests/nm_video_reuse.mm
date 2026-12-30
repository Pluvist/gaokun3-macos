// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the two actual import branches from the staged A690 bundle.
// Real CoreVideo surfaces, with a counting backend and a checked lock.
#import <Foundation/Foundation.h>
#import <CoreVideo/CoreVideo.h>
#import <IOSurface/IOSurface.h>
#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>

static bool locked;
static int result, marks, dropped;
constexpr int NM_V2_OK=0, NM_COHERENCY_OWNED_COHERENT=1;
struct NmV2ResourceInfo {
    uint32_t coherency_mode, token_id, token_generation, token_kind, token_flags;
};
static int nm_v2_resource_mark_cpu_written(void *,uint32_t token,uint32_t gen,uint32_t kind,uint32_t flags) {
    assert(!locked && token==7 && gen==19 && kind==1 && flags==3);
    ++marks;
    return result;
}
@interface Gate:NSObject
-(void)unlock;
@end
@implementation Gate
-(void)unlock {assert(locked);locked=false;}
@end
@interface Root:NSObject {
@public
    NmV2ResourceInfo _res;
    uint32_t _refCount, _lastSyncedSeed;
    std::atomic<bool> _cpuMappedDirectly;
}
@end
@implementation Root
@end
@interface Import:NSObject
-(Root *)use:(IOSurfaceRef)iosurface active:(Root *)activeHit idle:(Root *)idleHit rc:(int32_t *)outRc;
@end
@implementation Import
-(void)_releaseIoSurfaceRoot:(Root *)r {assert(!locked && r->_refCount>0);--r->_refCount;++dropped;}
-(Root *)use:(IOSurfaceRef)iosurface active:(Root *)activeHit idle:(Root *)idleHit rc:(int32_t *)outRc {
    locked=true;
    Gate *_ioSurfaceRootCond=[Gate new];
    void *_dev=nullptr;
    [[maybe_unused]] unsigned long long _diagIoSurfaceActiveHits=0;
#include "ReuseActive.inc"
    assert(idleHit && locked);
#include "ReuseIdle.inc"
    [_ioSurfaceRootCond unlock];
    *outRc=needCpuSync ? 1 : 0;
    return idleHit;
}
@end

static void exercise(OSType format,bool video) {
    CVPixelBufferRef pb=nullptr;
    NSDictionary *attrs=@{(id)kCVPixelBufferIOSurfacePropertiesKey:@{}};
    assert(CVPixelBufferCreate(kCFAllocatorDefault,128,64,format,(__bridge CFDictionaryRef)attrs,&pb)==0);
    IOSurfaceRef surface=CVPixelBufferGetIOSurface(pb);
    assert(surface && (IOSurfaceGetPlaneCount(surface)==2)==video);
    assert(CVPixelBufferLockBaseAddress(pb,0)==0);
    memset(CVPixelBufferGetBaseAddress(pb),0x25,CVPixelBufferGetBytesPerRow(pb)*16);
    assert(CVPixelBufferUnlockBaseAddress(pb,0)==0);
    Import *owner=[Import new];
    Root *root=[Root new];
    root->_res={0,7,19,1,3};
    root->_refCount=1;
    root->_lastSyncedSeed=IOSurfaceGetSeed(surface);
    root->_cpuMappedDirectly=false;
    assert(root->_lastSyncedSeed);
    int32_t rc=0;
    result=marks=dropped=0;
    for (unsigned i=0;i<3;i++) {
        assert([owner use:surface active:root idle:nil rc:&rc]==root && !locked);
        assert(root->_refCount==2);
        --root->_refCount;
    }
    assert(marks==(video?3:0));
    assert([owner use:surface active:nil idle:root rc:&rc]==root && !locked);
    assert(rc==int(video));
    assert(IOSurfaceGetSeed(surface)==root->_lastSyncedSeed);
    result=-12;
    if (video) {
        assert(![owner use:surface active:root idle:nil rc:&rc] && rc==-12);
        assert(root->_refCount==1 && dropped==1 && !locked);
    }
    root->_res.coherency_mode=NM_COHERENCY_OWNED_COHERENT;
    const auto previous=marks;
    assert([owner use:surface active:root idle:nil rc:&rc]==root);
    assert([owner use:surface active:nil idle:root rc:&rc]==root && !rc);
    assert(marks==previous);
    CVPixelBufferRelease(pb);
}
int main() {
    @autoreleasepool {
        exercise(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange,true);
        exercise(kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange,true);
        exercise(kCVPixelFormatType_32BGRA,false);
    }
    puts("PASS real CoreVideo NV12/P010/BGRA surfaces with active/idle imports, stable seeds and error unwind");
}
