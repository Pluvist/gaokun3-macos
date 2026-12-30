// SPDX-License-Identifier: BSD-2-Clause-Patent
// One actual EPSS worker. Replace the fixture's bus, clock and wait hooks only.
#define main originalScenario
#define mock_perf_map originalMap
#define PE_parse_boot_argn originalArgs
#define IOSleep originalSleep
#define assert_wait_timeout originalWait
#define thread_block originalBlock
#include "perf_fixture.inc"
#undef thread_block
#undef assert_wait_timeout
#undef IOSleep
#undef PE_parse_boot_argn
#undef mock_perf_map
#undef main
#include "GaokunThermalMap.h"

using namespace gaokun::thermal;
extern "C" bool gaokun_tsens_snapshot_raw(TsensRaw46 *);
extern "C" unsigned gaokun_cpu_temperatures(int *);
extern "C" int gaokun_cpu8_online() { return 1; }
extern "C" void gaokun_dcvs_notify_input() {}
void mock_perf_published() {}
static uint32_t bank1[0x200/4];
static unsigned reads0, reads1, armedMs, attempts, failures;
static bool single, retry, expiredDuringScan, edges, pinned;
static constexpr unsigned base = kTsensStatusBase/4;
static constexpr uint32_t good(unsigned dC) { return kTsensValidBit | dC; }
static constexpr unsigned probe = 8;

void *mock_perf_map(uint64_t pa, uint64_t size) {
    if (pa == kTsens1TmBase) return single ? nullptr : bank1;
    return originalMap(pa,size);
}
bool PE_parse_boot_argn(const char *key, void *value, int size) {
    if (!strcmp(key,"gke") && size == 4) {
        *static_cast<unsigned *>(value) = unsigned(retry);
        return true;
    }
    return originalArgs(key,value,size);
}
// Instrument Region::read at the volatile load. The worker still performs
// its real validation, polling loops, votes and cache publication.
uint32_t traceRead(volatile uint32_t *bank, unsigned off) {
    if (bank == gTsensRegs) {
        ++reads0;
        if (!edges && off == kTsensStatusBase+4 && gStep == 15 && ++attempts < 3) return 0;
    } else if (bank == bank1) {
        if (!edges && !reads1 && gStep == 12) {
            TsensRaw46 raw{};
            gaokun_tsens_snapshot_raw(&raw);
            expiredDuringScan = !raw.m1;
        }
        ++reads1;
    }
    return bank[off/4];
}

static void check(bool condition, const char *what) {
    if (!condition) {
        printf("FAIL step=%d %s\n",gStep,what);
        ++failures;
    }
}
// A partial scan can force G0 while another valid probe crosses an entry
// threshold. On the next complete scan, 70.6 C still requires G1, even if
// the old hot probe recovered. Track both the votes and the scheduler edge.
struct Edge {
    unsigned a1, a8, b8, b9, expectedGear, expectedMs;
};
constexpr unsigned lost = UINT32_MAX;
constexpr Edge sequence[] = {
    // First vote starts at G5, B9 is outside the EPSS limit of 125 C.
    // At 20 ms the preceding G0 load window is not yet complete.
    {400,400,400,1251,0,20}, {400,400,400,400,4,20},
    // B9 drops out while A8 peaks, then A8 is in the release band.
    {400,400,400,610,4,20}, {400,730,400,lost,0,20},
    {400,706,400,400,1,20}, {400,705,400,400,2,20},
    {400,400,400,400,5,20},
    // Repeat with the valid peak on the second B probe instead.
    {400,400,400,610,4,20}, {400,400,730,lost,0,20},
    {400,400,706,400,1,20}, {400,400,706,lost,1,20},
    {400,400,705,400,2,20},
    // A1 fails. A different valid probe still raises the latent limit.
    {lost,400,730,400,0,50}, {400,400,706,400,1,20},
    {400,400,585,400,5,20},
    {lost,730,400,400,0,50}, {400,706,400,400,1,20},
    // Two hot B probes, independent cooling and repeated dropouts.
    {400,400,690,730,1,20}, {400,400,666,400,2,20},
    {400,400,lost,400,0,20}, {400,400,665,400,3,20},
    {400,400,586,400,4,20}, {400,400,0,400,0,20},
    {400,400,585,400,5,20}, {400,400,lost,400,5,20},
    {400,400,730,730,1,20}, {400,400,lost,400,0,20},
    // A real DCVS interval peak remains independent of CPU recovery.
    {400,400,400,400,1,20}, {400,400,400,400,2,20},
};
constexpr int lastEdge = int(sizeof(sequence)/sizeof(sequence[0]))-1;
static void setEdge() {
    auto word = [](unsigned t) { return !t || t == lost ? t : good(t); };
    const auto &s = sequence[gStep];
    gTsensRegs[base+1] = word(s.a1);
    gTsensRegs[base+8] = word(s.a8);
    bank1[base+8] = word(s.b8);
    bank1[base+9] = word(s.b9);
    if (gStep == 27) { gMockGpuPeak = 730; gMockGpuTemp = 706; }
    if (gStep == 28) gMockGpuTemp = 705;
}
static void tick(unsigned ms) {
    assert(gStep >= 0 && gStep <= (edges ? lastEdge : 16));
    syncObservedFromVotes();
    const unsigned gear = gEpssRegs[0x2320/4];
    const unsigned e = gEpssRegs[0x1320/4];
    assert(gear == e && gear <= 5);
    char rows[6][96]{};
    gaokun_perf_sample(rows);
    const char *field = strstr(rows[0],"temp_dC=");
    unsigned temp = 0;
    assert(field && sscanf(field,"temp_dC=%u",&temp) == 1);
    TsensRaw46 raw{};
    assert(gaokun_tsens_snapshot_raw(&raw));
    int cpu[10]{};
    const unsigned mask = gaokun_cpu_temperatures(cpu);
    printf("step=%d E/P=G%u temp=%u reads=%u/%u wait=%u\n",gStep,gear,temp,reads0,reads1,ms);
    if (edges) {
        const auto &s = sequence[gStep];
        const unsigned want = pinned && s.expectedGear == 5 ? 4 : s.expectedGear;
        check(gear == want,"edge-cap");
        check(ms == (pinned ? 100u : s.expectedMs),"edge-period");
        check(gLastPThrottled == (want == 1),"edge-scheduler");
        check(bool(temp) == bool(want),"edge-validity");
        check(reads0 == kTsens0Channels,"primary-count");
        assert(reads1 == kTsens1Channels + (s.b8 == 0 && retry ? 2u : 0u));
        assert(!gMockGpuPeak);
        for (unsigned lane=1; lane<4; ++lane) {
            assert(gEpssRegs[0x1320/4+lane] == gear && gEpssRegs[0x2320/4+lane] == gear);
        }
        if (gStep == lastEdge) throw StopWorker{};
        reads0 = reads1 = 0;
        gCpuUser += 100;
        gNowNs += uint64_t(ms)*1000000;
        ++gStep;
        setEdge();
        return;
    }
    check(reads0 == kTsens0Channels + (gStep == 15 && retry ? 2u : 0u),"primary-count");
    assert(reads1 == (single ? 0u : kTsens1Channels));
    const bool lostHot = !single && (gStep == 2 || gStep == 13);
    assert(ms == ((gStep == 12 || (!gear && !lostHot)) ? 50u : 20u));
    if (single) assert(!raw.m1);
    if (!single && (gStep == 1 || gStep == 11)) {
        assert((mask & (1u<<probe)) && cpu[probe] == 730);
        check(temp == 730 && gear == 1,"B-hot");
    }
    if (!single && (gStep == 2 || gStep == 12 || gStep == 13)) {
        assert(!(raw.m1 & (1u<<probe)) && cpu[probe] == 400);
        check(!temp && !gear,"B-missing");
    }
    if (!single && gStep == 3) check(temp == 706 && gear == 1,"B-hold");
    if (!single && gStep == 4) check(temp == 705 && gear == 2,"B-release");
    if (gStep == 0 || gStep == 5 || gStep == 16) assert(temp == 400 && gear >= 4);
    if (gStep == 6 || gStep == 8 || gStep == 9 || gStep == 10) assert(!temp && !gear);
    if (gStep == 7) assert(temp == 730 && gear == 1);
    if (!single && gStep == 12) check(expiredDuringScan,"stale-B-republished");
    if (gStep == 14) assert(temp == 400 && gear >= 3);
    if (gStep == 15) {
        check(attempts == (retry ? 3u : 1u),"retry-count");
        assert(retry ? (temp == 400 && gear >= 3) : (!temp && !gear));
    }
    if (gStep == 16) throw StopWorker{};
    reads0 = reads1 = 0;
    gCpuUser += 100;
    gNowNs += uint64_t(ms)*1000000;
    for (unsigned i=1; i<=9; ++i) gTsensRegs[base+i] = bank1[base+i] = good(400);
    switch (++gStep) {
        case 1: case 11: bank1[base+probe] = good(730); break;
        case 2: case 13: bank1[base+probe] = UINT32_MAX; break;
        case 3: bank1[base+probe] = good(706); break;
        case 4: bank1[base+probe] = good(705); break;
        case 5: bank1[base+14] = good(1060); break; // NVMe is not a CPU.
        case 6: gTsensRegs[base+1] = UINT32_MAX; break;
        case 7: gTsensRegs[base+9] = good(730); break;
        case 8: gTsensRegs[base+2] = good(1251); break;
        case 9:
            for (unsigned i=1; i<=9; ++i) gTsensRegs[base+i] = good(0);
            bank1[base+probe] = good(730);
            break;
        case 10: gTsensRegs[base+4] = good(0xfff); break;
        case 12: {
            gaokun_perf_set_panel_off(true);
            bank1[base+probe] = UINT32_MAX;
            gNowNs += uint64_t(10000-ms)*1000000;
            TsensRaw46 aged{};
            assert(gaokun_tsens_snapshot_raw(&aged) && aged.m0 && (single || aged.m1));
            gNowNs += 1000000;
            assert(!gaokun_tsens_snapshot_raw(&aged) && !aged.m0 && !aged.m1);
            break;
        }
    }
    if (gStep == 13) {
        gaokun_perf_set_panel_off(false);
        gaokun_input_activity();
    }
}
void IOSleep(unsigned ms) { tick(ms); }
wait_result_t assert_wait_timeout(event_t ev,int it,uint32_t ms,uint32_t scale) {
    armedMs = ms;
    return originalWait(ev,it,ms,scale);
}
wait_result_t thread_block(thread_continue_t) {
    tick(armedMs);
    gWaitArmed = false;
    return gWoken ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
int main(int argc,char **argv) {
    assert(argc == 3);
    single = !strcmp(argv[1],"single");
    retry = !strcmp(argv[2],"retry");
    pinned = !strcmp(argv[1],"edges-pin");
    edges = pinned || !strcmp(argv[1],"edges");
    initMockHardware();
    gEpssRegs[0x2000/4] = 1;
    for (unsigned i=0; i<16; ++i) gTsensRegs[base+i] = bank1[base+i] = good(400);
    if (edges) {
        if (pinned) gBootGkfq = 2;
        for (unsigned lane=0; lane<4; ++lane)
            gEpssRegs[0x1320/4+lane] = gEpssRegs[0x2320/4+lane] = 5u;
        syncObservedFromVotes();
        setEdge();
    }
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg,0); } catch (const StopWorker &) {
        assert(gStep == (edges ? lastEdge : 16));
        return failures ? 42 : 0;
    }
    assert(false);
}
