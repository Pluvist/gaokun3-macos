// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host IOKit boundary for the production wifi=5 user client and ioctl.
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>
#include <thread>

using UInt32 = uint32_t;
using IOOptionBits = unsigned;
using SInt32 = int32_t;
using IOReturn = int;
using task_t = void *;
struct OSObject {};
struct IOExternalMethodDispatch {};
struct IONetworkController {};
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnUnsupported, kIOReturnNoMemory,
       kIOReturnNotPrivileged, kIOReturnVMError, kIOReturnError, kIOClientPrivilegeAdministrator,
       IFNET_SUBFAMILY_WIFI, KEV_VENDOR_APPLE };
struct IOMemoryDescriptor {
    size_t room = 0;
    uint8_t *output = nullptr;
    unsigned attempts = 0, writes = 0, completed = 0;
    bool reject = false, ready = false, shortWrite = false;
    size_t getLength() const { return room; }
    int prepare() {
        assert(!ready);
        ++attempts;
        if (reject) return kIOReturnVMError;
        ready = true;
        return kIOReturnSuccess;
    }
    void complete() { assert(ready); ready = false; ++completed; }
    size_t readBytes(size_t, void *, size_t) { abort(); }
    size_t writeBytes(size_t start, void *in, size_t len) {
        assert(ready && !start && len && len <= room && output);
        ++writes;
        const size_t n = shortWrite ? len - 1 : len;
        memcpy(output, in, n);
        return n;
    }
};
struct IOExternalMethodArguments {
    void *structureInput, *structureOutput;
    unsigned structureInputSize, structureOutputSize, structureOutputDescriptorSize;
    IOMemoryDescriptor *structureInputDescriptor, *structureOutputDescriptor;
};
struct IOUserClient {
    virtual bool initWithTask(task_t, void *, UInt32) { return true; }
    virtual IOReturn clientClose() { return 0; }
    virtual IOReturn externalMethod(uint32_t, IOExternalMethodArguments *,
                                   IOExternalMethodDispatch *, OSObject *, void *) = 0;
    int clientHasPrivilege(void *, int) { return 0; }
    bool attach(void *) { return true; }
    bool start(void *) { return true; }
    void detach(void *) {}
    void terminate() {}
    void release() {}
};
struct IOEthernetInterface {
    virtual const char *getNamePrefix() const = 0;
    virtual SInt32 performCommand(IONetworkController *, unsigned long, void *, void *) { abort(); }
    virtual IOReturn newUserClient(task_t, void *, UInt32, IOUserClient **) { abort(); }
    virtual IOReturn attachToDataLinkLayer(IOOptionBits, void *) { abort(); }
    void setInterfaceSubType(int) {}
    void setProperty(const char *, const char *) {}
    unsigned getUnitNumber() { return 0; }
};
#define OSDeclareDefaultStructors(T)
#define OSDefineMetaClassAndStructors(T, B)
#define OSTypeAlloc(T) new T
#define OSSafeReleaseNULL(x) ((void)0)
#define SHENG_ETHERNET_INTERFACE_SIZE sizeof(void *)
#define IOMallocData(n) malloc(n)
#define IOFreeData(p,n) free(p)
#ifdef _WIN32
#define bzero(p,n) memset(p,0,n)
#else
#include <strings.h>
#endif
struct kev_msg {
    unsigned vendor_code, kev_class, kev_subclass, event_code;
    struct { unsigned data_length; void *data_ptr; } dv[2];
};
static uint64_t mach_continuous_time() { return 1; }
static void absolutetime_to_nanoseconds(uint64_t n, uint64_t *out) { *out = n; }
static int kauth_cred_get() { return 1; }
static bool kauth_cred_issuser(int) { return true; }
static int copyout(void *, uint64_t, unsigned) { abort(); }
static int copyin(uint64_t, void *, unsigned);
static bool gAth = true;
static int (*gWifiKernelRequest)(unsigned long, void *, void *, uint32_t);
static int (*gWifiRequest)(unsigned long, void *);
#include "GaokunWifiMenu.inc"
extern "C" int gkPostWifiEvent(kev_msg *) { abort(); }

using namespace gkwlan;
enum class Interleave { None, Reopen, Failed, Ioctl };
static Interleave action;
static bool failCopy;
static int kernelRequest(unsigned long cmd, void *arg, void *data, uint32_t cap) {
    const auto &q = *static_cast<Request *>(arg);
    assert(cmd == setCode && q.type == Power && cap >= 12 && q.len <= cap);
    uint32_t w[3];
    memcpy(w, data, sizeof(w));
    net::apple80211req rq{w[2], failCopy, q.len};
    return net::handle_power(rq);
}
static int liveIoctl(unsigned long cmd, void *arg) {
    const auto &q = *static_cast<Request *>(arg);
    return kernelRequest(cmd, arg, reinterpret_cast<void *>(q.data), q.len);
}

static int clientPower(GaokunWifiClient &client, unsigned sent, unsigned len, bool on) {
    uint8_t buf[inputSize]{};
    Request q{};
    q.type = Power;
    q.len = len;
    const uint32_t words[] = {setCode, sent, 1, 1, unsigned(on)};
    memcpy(buf, words, sizeof(words));
    memcpy(buf + requestAt, &q, sizeof(q));
    IOExternalMethodArguments args{};
    args.structureInput = buf;
    args.structureInputSize = sizeof(buf);
    return client.externalMethod(0, &args, nullptr, nullptr, nullptr);
}

// The older OFF ioctl already saw a null handler. Finish attachment while
// copyin can sleep, then let a new client complete an ON before OFF resumes.
static int copyin(uint64_t src, void *dst, unsigned n) {
    memcpy(dst, reinterpret_cast<void *>(src), n);
    __atomic_store_n(&gWifiRequest, liveIoctl, __ATOMIC_RELEASE);
    __atomic_store_n(&gWifiKernelRequest, kernelRequest, __ATOMIC_RELEASE);
    assert(gaokun_wifi_consume_preready_power() == -1);
    if (action == Interleave::Ioctl) {
        GaokunWifiInterface iface;
        uint32_t words[6] = {1, 1, 1};
        Request on{};
        on.type = Power;
        on.len = sizeof(words);
        on.data = reinterpret_cast<uintptr_t>(words);
        assert(iface.performCommand(nullptr, setCode, nullptr, &on) == 0);
    } else if (action != Interleave::None) {
        GaokunWifiClient reopened;
        assert(reopened.initWithTask(nullptr, nullptr, 0));
        failCopy = action == Interleave::Failed;
        assert(clientPower(reopened, 24, 24, true) == (failCopy ? EFAULT : 0));
        failCopy = false;
        assert(reopened.clientClose() == 0);
    }
    return 0;
}

static void raceFinalDrain() {
    constexpr unsigned count = 1024;
    PreReadyPower queue[count]{};
    int drain[count], writes[count];
    std::thread attach([&]() {
        for (unsigned i = count; i-- > 0;) drain[i] = queue[i].consume(true);
    });
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t words[] = {1, 1, i & 1};
        writes[i] = queue[i].record(reinterpret_cast<const uint8_t *>(words), sizeof(words));
    }
    attach.join();
    for (unsigned i = 0; i < count; ++i) {
        // A SET belongs to exactly one side of the handover.
        assert((writes[i] == 0 && drain[i] == int(i & 1)) ||
               (writes[i] == EAGAIN && drain[i] == -1));
        assert(queue[i].consume(true) == -1);
    }
}

static void nextDestination() {
    static unsigned calls;
    static bool failNext;
    static IOMemoryDescriptor *active;
    gWifiKernelRequest = [](unsigned long cmd, void *arg, void *data, uint32_t cap) {
        const auto &r = *static_cast<Request *>(arg);
        assert(cmd == getCode && r.type == Next && r.len == cap && cap == 141);
        ++calls;
        if (failNext) return EIO;
        if (active) assert(active->ready);
        memset(data, 0x45, cap);
        return 0;
    };
    GaokunWifiClient client;
    assert(client.initWithTask(nullptr, nullptr, 0));
    Request rq{};
    rq.type = Next;
    rq.len = sizeof(Result);
    uint8_t buf[inputSize]{}, output[142]{};
    memcpy(buf, &getCode, 4);
    memcpy(buf + requestAt, &rq, sizeof(rq));
    IOExternalMethodArguments args{};
    args.structureInput = buf;
    args.structureInputSize = sizeof(buf);
    auto request = [&]() { return client.externalMethod(0, &args, nullptr, nullptr, nullptr); };
    args.structureOutput = output;
    assert(request() == kIOReturnBadArgument && calls == 0);
    args.structureOutput = nullptr;
    args.structureOutputSize = 141;
    assert(request() == kIOReturnBadArgument && calls == 0);
    IOMemoryDescriptor stub;
    args.structureOutputDescriptor = &stub;
    args.structureOutputDescriptorSize = 141;
    assert(request() == kIOReturnVMError && calls == 0);
    assert(!stub.attempts && !stub.completed);
    stub.output = output;
    stub.room = 141;
    stub.reject = true;
    args.structureOutputDescriptorSize = 141;
    assert(request() == kIOReturnVMError && calls == 0 && stub.attempts == 1);
    assert(!stub.ready && !stub.writes && !stub.completed && output[0] == 0);
    stub.reject = false;
    active = &stub;
    args.structureOutputDescriptorSize = 141;
    assert(request() == 0 && calls == 1 && stub.attempts == 2 && stub.completed == 1);
    assert(!stub.ready && stub.writes == 1 && output[140] == 0x45 && output[141] == 0);
    failNext = true;
    assert(request() == EIO && calls == 2 && stub.attempts == 3 && stub.completed == 2);
    assert(!stub.ready && stub.writes == 1 && args.structureOutputDescriptorSize == 0);
    failNext = false;
    args.structureOutputDescriptorSize = 141;
    stub.shortWrite = true;
    assert(request() == kIOReturnVMError && calls == 3 && stub.attempts == 4);
    assert(!stub.ready && stub.writes == 2 && stub.completed == 3);
    active = nullptr;
    args.structureOutputDescriptor = nullptr;
    args.structureOutput = output;
    memset(output, 0, sizeof(output));
    args.structureOutputSize = 141;
    assert(request() == 0 && calls == 4);
    assert(args.structureOutputSize == 141 && output[140] == 0x45 && output[141] == 0);
    assert(client.clientClose() == 0);
}

// Run the real user-client dispatch against the generated menu handlers.
// The host adapter only carries the scan type and a frequency as the result.
static void reopenScans() {
    using namespace net;
    gWifiKernelRequest=[](unsigned long cmd,void *arg,void *data,uint32_t cap) {
        const auto &q=*static_cast<Request *>(arg);
        if(q.type==Power) return ::kernelRequest(cmd,arg,data,cap);
        if(q.type==Scan) {
            assert(cmd==setCode && cap==0x38);
            uint32_t type; memcpy(&type,static_cast<uint8_t *>(data)+0x34,4);
            return start_scan(type==3);
        }
        assert(cmd==getCode && q.type==Next && cap==sizeof(scan_result));
        apple80211req rq{0,false,cap};
        int rc=handle_scan_step(rq);
        if(!rc) memcpy(data,gCopyOutWords,cap);
        return rc;
    };
    uint32_t displayed=0;
    auto call=[&](bool scan) {
        GaokunWifiClient client;
        assert(client.initWithTask(nullptr,nullptr,0));
        uint8_t input[inputSize]{};
        Request q{}; q.type=scan?Scan:Next; q.len=scan?0x38:sizeof(displayed);
        const uint32_t hdr[]={scan?setCode:getCode,scan?q.len:0u}, type=3;
        memcpy(input,hdr,sizeof(hdr)); memcpy(input+requestAt,&q,sizeof(q));
        if(scan) memcpy(input+dataAt+0x34,&type,4);
        IOExternalMethodArguments a{};
        a.structureInput=input; a.structureInputSize=sizeof(input);
        a.structureOutput=&displayed; a.structureOutputSize=sizeof(displayed);
        int rc=client.externalMethod(0,&a,nullptr,nullptr,nullptr);
        assert(!client.clientClose());
        return rc;
    };
    gRawState=NW_STA_IDLE; gBssCount=1; gBss[0].freq_mhz=2412;
    scan_complete();
    assert(!call(true) && !call(false) && displayed==2412 && call(false)==EIO);
    GaokunWifiClient control;
    assert(control.initWithTask(nullptr,nullptr,0));
    assert(!clientPower(control,24,24,false)); displayed=0;
    assert(call(true)==ENETDOWN && call(false)==EIO);
    assert(!clientPower(control,24,24,true) && !control.clientClose());
    const unsigned marks=airMarks;
    const int before=gScanCacheEvents;
    for(unsigned i=0;i<32;++i) assert(!call(true));
    assert(gScanning && airMarks==marks+1);
    gBssCount=0; completion=gAirTicket; scan_complete();
    assert(call(false)==EIO && !displayed && gScanCacheEvents==before);
    for(unsigned i=0;i<32;++i) assert(!call(true));
    assert(gScanning && airMarks==marks+2);
    gBssCount=1; gBss[0].freq_mhz=5180; completion=gAirTicket; scan_complete();
    for(unsigned i=0;i<32;++i)
        assert(!call(true) && !call(false) && displayed==5180 && call(false)==EIO);
    assert(gScanCacheEvents==before+1 && airMarks==marks+2 && !gScanning);
    puts("user client reopen: 2412/empty/5180, 96 opens, 2 requests, 1 cache event");
}

int main(int argc, char **argv) {
    using namespace net;
    if (argc > 1) action = !strcmp(argv[1], "reopen") ? Interleave::Reopen :
                           !strcmp(argv[1], "ioctl") ? Interleave::Ioctl : Interleave::Failed;
    raceFinalDrain();
    GaokunWifiClient client;
    GaokunWifiInterface iface;
    assert(client.initWithTask(nullptr, nullptr, 0));
    gRawState = NW_STA_IDLE;
    assert(clientPower(client, 24, 24, false) == 0);
    assert(clientPower(client, 24, 24, true) == 0);
    assert(::gaokun_wifi_consume_preready_power() == 1 && !gWakes && !gEvents);
    assert(client.clientClose() == 0);
    uint32_t words[6] = {1, 1, 0};
    Request q{};
    q.type = Power;
    q.len = sizeof(words);
    q.data = reinterpret_cast<uintptr_t>(words);
    assert(iface.performCommand(nullptr, setCode, nullptr, &q) == 0);
    if (action == Interleave::Reopen || action == Interleave::Ioctl) {
        assert(gPower && gRawState == NW_STA_IDLE && !gDisconnects && !gWakes && !gPowerCalls);
    } else {
        assert(!gPower && gRawState == NW_STA_OFF && gDisconnects == 1 && gWakes == 1 && gPowerCalls == 1);
    }
    assert(gEvents == 1 && gLastEvent == kEvPowerChanged && ::gaokun_wifi_consume_preready_power() == -1);

    // The live client must never fill in a missing power word with zero.
    GaokunWifiClient next;
    assert(next.initWithTask(nullptr, nullptr, 0));
    assert(clientPower(next, 24, 24, true) == 0 && gPower && gRawState == NW_STA_IDLE);
    reset_counts();
    for (unsigned n = 0; n < 12; ++n) {
        assert(clientPower(next, n, 24, true) == EINVAL);
        if (n) assert(clientPower(next, 24, n, false) == EINVAL);
        q.len = n;
        assert(iface.performCommand(nullptr, setCode, nullptr, &q) == EINVAL);
    }
    assert(gPower && !gWakes && !gPowerCalls && !gEvents && !gDisconnects);
    // Quick OFF/ON before association, then menu reassertions during scan and once up.
    assert(clientPower(next, 24, 24, false) == 0 && !gPower && gRawState == NW_STA_OFF);
    assert(clientPower(next, 12, 24, true) == 0 && gPower && gRawState == NW_STA_IDLE);
    assert(next.clientClose() == 0);
    for (unsigned state : {NW_STA_IDLE, NW_STA_SCAN, NW_STA_UP}) {
        gRawState = state;
        GaokunWifiClient reopened;
        assert(reopened.initWithTask(nullptr, nullptr, 0));
        assert(clientPower(reopened, 24, 0, true) == 0 && gPower && gRawState == state);
        assert(reopened.clientClose() == 0);
    }
    assert(gPowerCalls == 2 && gWakes == 2 && gDisconnects == 1 && gEvents == 5);
    nextDestination();
    reopenScans();
    return 0;
}
