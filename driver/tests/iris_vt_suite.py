#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Test the real VT host and Gen1 driver against QcomIris's stub guest/kernel."""
import argparse
import platform
import re
import subprocess as sp
import sys
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools/_lib"))
from iris_decode import kit, edit
import iris
import iris_decode
import iris_vt


def firmware_client():
    """Keep the pinned guest and simulated IOKit. Replace only Gen2 device traffic."""
    s = kit("tests/vthost_host.cpp")
    s = s.replace('#include "QcomIrisHfi.h"', '#include "GaokunIrisLive.h"\n#include "iris_hfi_gen1_defines.h"')
    s = s.replace("static uint32_t gNextIova = 0x20000000u;", "static uint32_t gNextIova = 0x26000000u;")
    # Retain the test's H.264 and HEVC headers, heap-backed surface
    # handling, asynchronous worker, transport and teardown checks.
    s = (s[:s.index("static void fwDeliver(")] +
         s[s.index("static const uint8_t kH264Sps"):s.index("static void fwProcessPending")] +
         '#include "iris_vt_mock.inc"\n'+s[s.index("/* ---- Simulated guest"):])
    s = edit(s, "static IOLock gDeviceLock;", "#define gDeviceLock (*QcomIrisDeviceLock())")
    s = edit(s, "static struct qcom_iris_core gCore;", "#define gCore (*QcomIrisDeviceCore())")
    s = (s[:s.index("/* ---- Direct iris-encoder")] +
         s[s.index("/* ---- Full VtHost decode"):s.index("/* ---- Full VtHost encode")] +
         s[s.index("int main(void)"):])
    begin = s.index("/* Inspect firmware session invariants")
    s = s[:s.index('        if (codec == cc("av01")) {',begin)]+s[s.index("        IOLockUnlock(&gDeviceLock);",begin):]
    s = s.replace("    testDirectIrisEncoder();", "")
    s = edit(s, '        int v = 0;\n        memcpy(ptr, &v, 4);',
                '        int v = testFault==2 || testFault==3;\n        memcpy(ptr, &v, 4);')
    s = edit(s, '            if (h.type == cc("Dbuf") && (h.flags & FlagHostRequest)) {', '''
            if (h.type == cc("Dfub")) {
                Param ids;
                CHECK(param(bytes,size,cc(",uu+"),ids) && ids.size && !(ids.size%16));
                returnedSurfaces+=ids.size/16;
            }
            if (h.type == cc("Dbuf") && (h.flags & FlagHostRequest)) {''')
    s = edit(s, '    g.waitCondition([&] { return g.demtCount >= 1; });', '''
    if (testFault) {
        g.waitCondition([&] {return g.demtCount + g.demtDropCount > 0;});
        waitForFailedSession();
        CHECK(g.demtCount==(testFault==3) && g.demtDropCount==(testFault!=3));
        CHECK(returnedSurfaces+g.demtCount==g.dbufCount);
        g.sendSimple(cc("-dec"),uuid);
        return;
    }
    g.waitCondition([&] { return g.demtCount >= 1; });''')
    # Match Gen1's 128-byte NV12 stride for direct-mode fault injection.
    s = edit(s, 'const uint32_t stride = ((w * bpp) + 255u) & ~255u;',
                'const uint32_t stride = bpp==1 ? (w+127u)&~127u : (w*2+255u)&~255u;')
    # Use the upstream VP9 descriptors and raw frame fixtures. Resize
    # from 1080p like AVC/HEVC. Gen1 has no Gen2 NOSHOW injection.
    vp9 = s[s.index("    /* 2b. VP9 Decode"):s.index("    /* 2c. H.264 Decode")]
    vp9 = vp9.replace("1280, 720", "1920, 1080").replace("vp9Inter, true", "vp9Inter, false")
    vp9 = vp9.replace(" + NOSHOW recycle", "").replace(", NOSHOW recycle", "")
    i = s.index("    g.host = vt_host_client_open")
    s = (s[:s.index("    CHECK(g.host != nullptr);",i)]+"    CHECK(g.host!=nullptr);\n" +
         s[s.index("    /* 2c. H.264 Decode"):s.index("    /* 3a. H.264 Encode")] + "    if (!offerVp9) continue;\n" + vp9 + """
    vt_host_client_close(g.host);
    if (testFault) {
        CHECK(gIovaMap.empty() && gFwSessions.empty());
        destroyAllSurfaces();
        puts("PASS injected DMA sync failure, stream retirement and guest surface return");
        return 0;
    }
    const unsigned formats=offerVp9 ? 5 : offerHevc ? 3 : 1;
    CHECK(reconfigured==formats && resizedPools==formats);
    waitForRelease(formats);
    CHECK(gIovaMap.empty() && gFwSessions.empty());
    CHECK(vt_host_errors==0);
    puts("PASS simulated device, Gen1 session, IrisMedia, VT host, IOSurface events and cleanup");
}
""")
    s = s.replace("hvcC, HFI_PROP_TIER preserved", "hvcC").replace("static bool gNextLargeEnc = false;", "")
    s = edit(s, '            if (h.type == cc("Epba")) {', '''            if (h.type == cc("Dpba") && reconfigured.load()>resizedPools.load()) {
                self->poolWidth=1280;
                self->poolHeight=720;
                ++resizedPools;
            }
            if (h.type == cc("Epba")) {''')
    begin = s.index("    /* 2c. H.264 Decode")
    end = s.index("    vt_host_client_close(g.host);",begin)
    s = (s[:begin] + "    for (changeSize=0;changeSize<=1;++changeSize) {\n" +
         s[begin:end] + "    }\n" + s[end:])
    s = edit(s, '    sendDfrm(2, frame2);',
             '    resizeNext=changeSize;\n    sendDfrm(2, frame2);')
    s = edit(s, '    /* 2d. HEVC Decode', '    if (testFault) break;\n    if (!offerHevc) continue;\n    /* 2d. HEVC Decode')
    s = edit(s, 'int main(void) {', '''int main(int argc,char **argv) {
    using namespace gaokun::video::runtime;
    gk_test_vt_lifecycle();
    offerHevc=argc==1 || !strcmp(argv[1],"default");
    offerVp9=argc==1;
    if (argc>1 && argv[1][0]>='1' && argv[1][0]<='4') testFault=argv[1][0]-'0';
    record(13,0,12);
    if (offerHevc) {record(14,0,12);record(15,0,12);}
    if (offerHevc) CHECK(!publishAtBoot(offerVp9));
    else CHECK(!publish());''')
    s = edit(s, "#include <atomic>", "#include <atomic>\n#include <functional>\n#include <thread>\n#include <chrono>")
    return edit(s, "    CHECK(vt_host_available());", "    testCloseAndCapabilities();\n    CHECK(vt_host_available());")


def linux_stubs(vt):
    """Adapt Darwin-only declarations in the pinned test guest to Linux LP64."""
    host = vt/"VtHost.cpp"
    code = edit(host.read_text(), "thread_t worker = nullptr;", "thread_t worker{};")
    # int64_t and uint64_t log arguments use long here. Keep format checking.
    code = re.sub(r"%(#?)ll([dux])", r"%\1l\2", code)
    host.write_text("""#include <cstring>
static const char *strnstr(const char *s, const char *needle, size_t limit) {
    const size_t n = std::strlen(needle);
    if (!n) return s;
    const size_t size = strnlen(s, limit);
    for (size_t i = 0; i + n <= size; ++i)
        if (!std::memcmp(s + i, needle, n)) return s + i;
    return nullptr;
}
""" + code)
    media = vt/"IrisMedia.cpp"
    # Explicit zeros for Clang's designated-initializer checks on these queries.
    code = media.read_text()
    prefix = ".crop_width = 0, .crop_height = 0, .fw_min_count = 0, .output_min_count = 0, "
    suffix = (", .max_mbpf = 0, .stage = 0, .b_frames = 0, .ltr_count = 0, .rc_type = 0, "
              ".layer_type = 0, .layer_count = 0, .bitrate_mode = 0, .frame_rc = 0, "
              ".rotation = 0, .drap = 0};")
    pipe = ".num_vpp_pipe = m->iris.num_vpp_pipe"
    code = edit(code, pipe+"};", prefix+pipe+", .ten_bit = false"+suffix)
    height = ".dst_height = m->info.output_height, "
    code = edit(code, height+pipe, height+prefix+pipe)
    code = edit(code, ".ten_bit = tenBit(m)};", ".ten_bit = tenBit(m)"+suffix)
    media.write_text(code)


def run(work, *, tsan=False):
    native = ROOT/"board/gaokun3/native"
    vt = iris_vt.stage(work)
    if sys.platform == "linux":
        linux_stubs(vt)
    # Test the production vpcC parser in its own translation unit.
    with (vt/"VtHost.cpp").open("a") as out:
        out.write("""
bool testVp9Description(const uint8_t *data,uint32_t bytes) {
    return decodableFormat({vtwire::cc("vp09"),1920,1080,data,bytes});
}
""")
    for name in ("kern/thread.h", "pexpert/pexpert.h", "libkern/c++/OSString.h", *(
            "IOKit/"+h+".h" for h in ("IOBufferMemoryDescriptor","IOKitKeys","IOLib","IOLocks",
                                        "IOMemoryDescriptor","IOService","IOUserClient"))):
        p = vt/"stub"/name
        p.parent.mkdir(exist_ok=True, parents=True)
        stub = kit("tests/vt-stub/"+name)
        if name == "IOKit/IOLocks.h":
            stub = edit(stub, 'static inline int IOLockSleep(IOLock *l, void *, int) {',
                        'extern "C" void observeIrisSleep();\nstatic inline int IOLockSleep(IOLock *l, void *, int) {\n    observeIrisSleep();')
        if name == "IOKit/IOMemoryDescriptor.h":
            stub = edit(stub, "class IOMemoryDescriptor {", """
inline int testFault;
inline bool testSyncedPicture, testFailure;
inline unsigned returnedSurfaces;
class IOMemoryDescriptor {""")
            stub = edit(stub, "int performOperation(int, uint64_t, uint64_t bytes) { ++flushes; flushed += bytes; return 0; }",
                        """int performOperation(int, uint64_t offset, uint64_t bytes) {
        if (testFault && !testFailure) {
            const bool output = length >= 3*1024*1000 && offset==(1u<<20);
            const bool read = output && flushed>=length;
            if ((testFault==1 && !offset && bytes<1024) ||
                (testFault==2 && read && !ownsBacking) ||
                (testFault==3 && output && !ownsBacking && !read && testSyncedPicture) ||
                (testFault==4 && read && ownsBacking)) {
                testFailure=true;
                return -1;
            }
            if (read) testSyncedPicture=true;
        }
        ++flushes; flushed+=bytes;
        return 0;
    }""")
            stub = edit(stub, "IOReturn prepare() { return kIOReturnSuccess; }",
                        "unsigned prepared=0; IOReturn prepare(unsigned=0) { ++prepared; return kIOReturnSuccess; }")
            stub = edit(stub, "IOReturn complete() { return kIOReturnSuccess; }",
                        "IOReturn complete(unsigned=0) { if (!prepared) abort(); --prepared; return kIOReturnSuccess; }")
        p.write_text(stub)
    for name in ("kern/clock.h", "mach/mach_time.h","kern/task.h"):
        p = vt/"stub"/name
        p.parent.mkdir(exist_ok=True, parents=True)
        p.write_text("#include <IOKit/IOLib.h>\n")
    (vt/"stub/GaokunPinnedDma.h").write_text("""
#pragma once
#include <IOKit/IOBufferMemoryDescriptor.h>
#define IOMallocType(T) static_cast<T *>(calloc(1,sizeof(T)))
#define IOFreeType(ptr,T) free(ptr)
#define kIOMapWriteCombineCache 0x1000
#define kIOMemoryMapperNone 0x2000
#define thread_set_thread_name(t,n) ((void)0)
#ifndef PAGE_SIZE
#define PAGE_SIZE 16384
#endif
namespace gaokun {
struct PinnedDma {
    static bool verifyPages(IOBufferMemoryDescriptor *m,uint64_t n,unsigned,bool wc,unsigned &,unsigned &) {
        return m && m->prepared && m->getLength()>=n && wc;
    }
};
}
""")
    with (vt/"VtHost.cpp").open("a") as host:
        host.write('\n#include "iris_vt_lifecycle.inc"\n')
    (vt/"client.cpp").write_text('extern "C" void gk_test_vt_lifecycle();\n'+firmware_client())
    iris.common(work)
    iris.gen1(work)
    vcc_c = iris.clocks(work)
    sources = iris_decode.stage(work)+[native/"GaokunVideoPackets.c", work/"IrisQueues.c",
                                        work/"IrisVpu.c", vcc_c, vt/"IrisSessionBase.c",
                                        native/"iris/GaokunIrisSession.cpp"]
    sanitizer = "thread" if tsan else "address,undefined"
    flags = ["-O1", "-g", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
             "-Wno-unused-function", f"-fsanitize={sanitizer}", "-fno-sanitize-recover=all",
             "-DQCOM_IRIS_HEAP_TABLES=1", "-I", vt/"stub", "-I", vt, "-I", native/"iris",
             "-I", work, "-I", native, "-I", ROOT/"tests"]
    driver = ["xcrun"] if sys.platform == "darwin" else []
    runtime = native/"iris/GaokunIrisRuntime.cpp"
    if platform.machine().lower() not in ("arm64", "aarch64"):
        # The simulated guest only exchanges CPU-owned buffers. Use a host
        # fence in the disposable copies. This does not validate ARM DMA ordering.
        barrier = '__asm__ volatile("dsb sy" ::: "memory");'
        fence = '__atomic_thread_fence(__ATOMIC_SEQ_CST);'
        queues = work/"IrisQueues.c"
        queues.write_text(edit(queues.read_text(), barrier, fence))
        (vt/runtime.name).write_text(edit(runtime.read_text(), barrier, fence))
        runtime = vt/runtime.name
    objs = []
    for src in sources:
        obj = vt/(src.stem+".o")
        cc = ["clang","-std=gnu11"] if src.suffix==".c" else ["clang++","-std=gnu++20"]
        sp.run([*driver, *cc,*flags,"-c",src,"-o",obj],check=True)
        objs.append(obj)
    for name, files in (("session",[ROOT/"tests/iris_session_host.cpp"]),
                        ("runtime",[ROOT/"tests/iris_runtime_host.cpp"]),
                        ("host",[vt/"IrisMedia.cpp",vt/"VtHost.cpp",vt/"client.cpp",
                                 runtime])):
        sp.run([*driver,"clang++","-std=gnu++20",*flags,*files,*objs,"-pthread","-o",vt/name],check=True)
        if name=="runtime":
            sp.run([vt/name,"boot"],check=True,timeout=45)
            sp.run([vt/name,"thermal"],check=True,timeout=45)
            sp.run([vt/name,"rate-fault"],check=True,timeout=45)
            sp.run([vt/name,"pll-lock"],check=True,timeout=45)
        if name=="host":
            for mode in ("avc-only","default","1","2","3","4"):
                sp.run([vt/name,mode],check=True,timeout=45)
        sp.run([vt/name],check=True,timeout=45)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tsan", action="store_true", help="run a separate ThreadSanitizer pass")
    opts = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=ROOT/".build") as tmp:
        run(Path(tmp), tsan=opts.tsan)
