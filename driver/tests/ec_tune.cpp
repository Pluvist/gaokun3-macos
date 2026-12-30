// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run through ec_tune.py, which applies battery.patch to the pinned driver.
#include <cassert>
#include "GaokunEcBattery.cpp"

static void packSample(unsigned seq, unsigned uw) {
    char value[40] = {}, expected[40] = {};
    const auto before = g_pack.read();
    const int bytes = snprintf(expected, sizeof(expected), "seq=%u uw=%u", seq, uw) + 1;
    assert(gaokun_pack_read(value, sizeof(value)) == bytes);
    assert(!memcmp(expected, value, size_t(bytes)));
    assert(gaokun_pack_read(value, size_t(bytes) - 1) == 0);
    assert(gaokun_pack_read(nullptr, 0) == 0 && g_pack.read() == before);
}
static uint8_t regs[256], reg;
static constexpr char fullModel[] = "12345678901234A";
static_assert(sizeof(fullModel) == gaokun_ec::kEcBatStrRawLen + 1);
static unsigned reads, sleeps, infoReads;
static void checkRemoved(const GaokunBattery &bat, const char *key) {
    assert(!bat.properties->getObject(key) && !bat.props->getObject(key));
}
static void checkString(const GaokunBattery &bat, const char *key, const char *value) {
    for (auto *dict : {bat.properties, bat.props}) {
        auto *str = dynamic_cast<OSString *>(dict->getObject(key));
        assert(str && !strcmp(str->getCStringNoCopy(), value));
    }
}
static void checkNumber(const GaokunBattery &bat, const char *key, unsigned value) {
    for (auto *dict : {bat.properties, bat.props}) {
        auto *n = dynamic_cast<OSNumber *>(dict->getObject(key));
        assert(n && n->unsigned32BitValue() == value);
    }
}
static void checkTimes(const GaokunBattery &bat, unsigned remaining, unsigned empty,
                       unsigned full, unsigned instant) {
    assert(bat.timeRem == remaining);
    checkNumber(bat, "AvgTimeToEmpty", empty);
    checkNumber(bat, "AvgTimeToFull", full);
    checkNumber(bat, "InstantTimeToEmpty", instant);
}
static void checkNoMeasurements(const GaokunBattery &bat) {
    for (const char *key : {"AppleRawCurrentCapacity", "AppleRawMaxCapacity",
                            "NominalChargeCapacity", "InstantAmperage", "CycleCount",
                            "DesignCapacity", "GaokunBatteryDeciC"})
        checkRemoved(bat, key);
}
static int failReg = -1;
static bool switchRateAfterLowByte;
static unsigned polls;
static uint64_t clockTicks = 1, awakeTicks = 1;
uint64_t mach_continuous_time(void) { return clockTicks; }
uint64_t mach_absolute_time(void) { return awakeTicks; }
static void advanceAwake(uint64_t ns) { clockTicks += ns; awakeTicks += ns; }
void IODelay(unsigned us) { advanceAwake(us * 1000ULL); }
struct StopWorker {};

kmod_info_t g_kernel_kmod_info = {"ec_tune"};
void gaokun_ec_static_init() {}
bool PE_parse_boot_argn(const char *key, void *out, int size) {
    if (strcmp(key, "gk-ssmask") || size != sizeof(uint32_t)) return false;
    *static_cast<uint32_t *>(out) = 1;
    return true;
}
static bool lidClosed;
static unsigned lidChanges, requestedLevel = 100;
void gaokun_backlight_set_lid(bool closed) {
    assert(lidClosed != closed);
    lidClosed = closed;
    ++lidChanges;
}
thread_t current_thread() { return nullptr; }
void thread_set_thread_name(thread_t, const char *) {}
void thread_deallocate(thread_t) {}
void thread_terminate(thread_t) { assert(false); }
kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *) {
    assert(false);
    return -1;
}

static uint8_t command, portDcc = 4;
static bool portPending;
static unsigned portAcks, serialReads, identityReads, ntcReads;
int EcI2c::xferWrite(uint8_t addr, const uint8_t *buf, uint32_t len, bool stretch) {
    assert(addr == kEcAddr && stretch && len >= 3 && len == 3U + buf[2]);
    ++reads;
    command = buf[1];
    if (buf[0] == 3) {
        if (command == 0xd3) {
            assert(len == 3);
            if (polls == 293) return -5; // C0 read fails along with the third lid read.
        }
        else {
            assert(command == 0xd2 && len == 4 && buf[3] == 1 && portPending);
            ++portAcks;
            portPending = false;
        }
        return 0;
    }
    assert(buf[0] == 2 && len == 4);
    if (command == gaokun_ec::kEcTempCmd) { ++ntcReads; return 0; }
    assert(command == EC_READ);
    reg = buf[3];
    if (reg == 0xa6 || reg == 0xa7 || (reg >= 1 && reg <= 15) || (reg >= 17 && reg <= 31))
        ++identityReads;
    if (reg == 0xa6 || reg == 0xa7) ++serialReads;
    else if (reg >= 0xa0) ++infoReads;
    return reg == failReg ? -5 : 0;
}

int EcI2c::xferRead(uint8_t addr, uint8_t *buf, uint32_t len) {
    assert(addr == kEcAddr);
    if (command == 0xd3) {
        assert(len == 9);
        buf[2] = 2;
        buf[3] = portPending ? 1 : 0;
        buf[4] = portDcc;
        return 0;
    }
    if (command == 0xd2) { assert(len == 2); return 0; }
    if (command == gaokun_ec::kEcTempCmd) { assert(len == 4); return 0; }
    assert(command == EC_READ && len == 3);
    buf[2] = regs[reg];
    if (reg == 0x9a && switchRateAfterLowByte) {
        switchRateAfterLowByte = false;
        regs[0x9a] = 15;
        regs[0x9b] = 0;
    }
    return 0;
}

static void word(unsigned offset, uint16_t value) {
    regs[offset] = uint8_t(value);
    regs[offset + 1] = uint8_t(value >> 8);
}

static bool hasTelemetry() {
    return gaokun_ec_battery_telemetry(nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
}
static void rejectSample(unsigned seq) {
    constexpr unsigned unknown = gaokun_ec::unknown;
    assert(!hasTelemetry());
    packSample(seq, 0);
    checkTimes(*g_battery, unknown, unknown, unknown, unknown);
    checkRemoved(*g_battery, "InstantAmperage");
}

void IOSleep(unsigned ms) {
    if (ms == 3) {
        ++sleeps;
        advanceAwake(ms * 1000000ULL);
        return;
    }
    assert(ms == (polls == 293 ? 500U : 250U) && g_battery);
    if (polls >= 288) {
        // A touch that was active before closing is released once. Preserve
        // the explicit zero brightness even on a confirmed reopen.
        static gaokun_standby::TouchLidGate touch;
        using gaokun_standby::TouchAction;
        const bool closed = polls >= 289 && polls < 295;
        assert(lidClosed == closed && !!gaokun_ec_is_lid_closed() == closed);
        assert(touch.step(lidClosed) ==
               (polls == 289 ? TouchAction::Release : closed ? TouchAction::Drop : TouchAction::Pass));
        assert(gaokun_standby::effectiveBacklightLevel(requestedLevel, closed) == 0);
        unsigned state = 0;
        assert(gaokun_ec_usb_orientation(1, &state) == -2);
        if (polls == 293) assert(gaokun_ec_usb_orientation(0, &state) == -2);
        else assert(!gaokun_ec_usb_orientation(0, &state) && state == (polls < 294 ? 3U : 1U));
    }
    // Include the paced transfers in the interval between worker polls.
    static uint64_t pollStart;
    advanceAwake(ms * 1000000ULL);
    const uint64_t toExpiry = 60000000000ULL - (clockTicks - pollStart);
    static uint32_t errorsBeforeGap;
    switch (++polls) {
        case 1:
            packSample(1, 11400000);
            assert(g_ecReads == 0 && g_battery->timeRem == 180);
            break;
        case 20:
            failReg = 0x80; // transient EC fault on a scheduled battery poll
            break;
        case 21:
            assert(g_ecErrs == 0 && g_ecReads == 0);
            failReg = -1;
            word(0x9a, -2000);
            break;
        case 22:
            packSample(2, 22800000);
            assert(g_ecReads == 1 && g_battery->timeRem == 120);
            assert(infoReads == 6 && serialReads == 2 && g_snap.cycles == 42);
            assert(identityReads == 32 && ntcReads == 4);
            checkString(*g_battery, "DeviceName", fullModel);
            break;
        case 41:
            failReg = 0x9b; // no signed current for this sample
            break;
        case 42:
            packSample(3, 0);
            assert(g_ecErrs == 1 && g_battery->timeRem == gaokun_ec::unknown);
            assert(!g_snap.valid && g_battery->installed && g_battery->curCap == 60);
            checkNoMeasurements(*g_battery);
            checkRemoved(*g_battery, "FullyCharged");
            checkRemoved(*g_battery, "AppleRawExternalConnected");
            checkRemoved(*g_battery, "DeviceName");
            assert(!hasTelemetry());
            failReg = -1;
            break;
        case 62:
            packSample(4, 22800000);
            assert(g_ecReads == 2 && g_battery->timeRem == 90); // fresh history after gap
            assert(infoReads == 12 && g_battery->props->getObject("CycleCount"));
            assert(g_snap.serialNum == 0x1a2b && g_battery->props->getObject("Serial"));
            // A valid false after a failed status read must restore the removed key.
            for (auto *dict : {g_battery->properties, g_battery->props}) {
                assert(dict->getObject("AppleRawExternalConnected") == kOSBooleanFalse);
                assert(dict->getObject("FullyCharged") == kOSBooleanFalse);
            }
            checkString(*g_battery, "DeviceName", fullModel);
            assert(hasTelemetry());
            regs[0x81] = 1; // AC stays connected through a pack swap
            break;
        case 82:
            packSample(5, 0);
            assert(!g_battery->installed && g_battery->extConn && infoReads == 12);
            assert(!g_snap.designMah && !g_snap.cycles && !g_snap.serialNum);
            checkRemoved(*g_battery, "Serial");
            checkNoMeasurements(*g_battery);
            regs[0x81] = 2;
            word(0xa2, 4800);
            word(0xaa, 7);
            word(0xa6, 0xbeef);
            failReg = 0xab; // new pack's last metadata byte fails
            break;
        case 102:
            assert(g_battery->installed && g_battery->timeRem == 90 && infoReads == 18);
            checkRemoved(*g_battery, "CycleCount");
            checkRemoved(*g_battery, "DesignCapacity");
            checkRemoved(*g_battery, "Serial");
            checkRemoved(*g_battery, "BatterySerialNumber");
            assert(!g_snap.serialNum && identityReads == 64);
            failReg = -1;
            break;
        case 122:
            assert(infoReads == 24 && serialReads == 6 && g_snap.designMah == 4800 && g_snap.cycles == 7);
            assert(g_battery->props->getObject("CycleCount"));
            assert(identityReads == 96 && ntcReads == 20 && g_snap.serialNum == 0xbeef);
            // Sleep just after a scheduled sample. The first tick back must
            // refresh even though the normal 20-poll countdown just restarted.
            assert(g_battery->timeRem == 90);
            checkString(*g_battery, "DeviceName", fullModel);
            clockTicks += 8ULL * 3600 * 1000000000;
            assert(!hasTelemetry());
            // No observed removal. Only the last byte of the full-length model changes.
            regs[gaokun_ec::kEcBatModelReg + gaokun_ec::kEcBatStrRawLen - 1] = 'B';
            word(0x90, 48);
            word(0x94, 2400);
            word(0x9a, -600);
            break;
        case 123:
            packSample(8, 6840000);
            assert(hasTelemetry() && identityReads == 128);
            checkString(*g_battery, "DeviceName", "12345678901234B");
            assert(g_battery->curCap == 48);
            checkNumber(*g_battery, "AppleRawCurrentCapacity", 2400);
            checkTimes(*g_battery, 240, 240, gaokun_ec::unknown, 240);
            // Raw capacity drifts while the displayed percentage stays at 48.
            word(0x94, 2376);
            word(0x9a, -1200);
            break;
        case 142:
            packSample(8, 6840000);
            assert(g_battery->timeRem == 240);
            break;
        case 143:
            packSample(9, 13680000);
            assert(g_battery->curCap == 48);
            checkNumber(*g_battery, "AppleRawCurrentCapacity", 2376);
            // Only the two post-sleep samples contribute (900 mA vs 1200 mA).
            checkTimes(*g_battery, 158, 158, gaokun_ec::unknown, 118);
            clockTicks += toExpiry;
            failReg = 0x9b;
            break;
        case 144:
            packSample(10, 0);
            assert(!g_snap.valid && g_battery->curCap == 48);
            checkNoMeasurements(*g_battery);
            checkTimes(*g_battery, gaokun_ec::unknown, gaokun_ec::unknown,
                       gaokun_ec::unknown, gaokun_ec::unknown);
            failReg = -1;
            word(0x9a, -2000);
            break;
        case 164:
            packSample(11, 22800000);
            checkTimes(*g_battery, 71, 71, gaokun_ec::unknown, 71);
            // The lid byte precedes the battery read. One transient failure
            // one ns short of expiry must leave the last measurement intact.
            errorsBeforeGap = g_ecErrs;
            clockTicks += toExpiry - 1;
            failReg = EC_LID_STATE;
            break;
        case 165:
            assert(g_ecErrs == errorsBeforeGap + 1);
            assert(g_snap.valid && g_battery->timeRem == 71);
            packSample(11, 22800000);
            checkNumber(*g_battery, "AppleRawCurrentCapacity", 2376);
            failReg = -1;
            break;
        case 166:
            // A good intervening tick separates the two isolated failures.
            // At expiry even the first failed lid read must retire the ETA.
            assert(g_ecErrs == errorsBeforeGap + 1);
            packSample(11, 22800000);
            clockTicks += toExpiry;
            failReg = EC_LID_STATE;
            word(0x90, 36);
            word(0x94, 1800);
            break;
        case 167:
            assert(g_ecErrs == errorsBeforeGap + 2);
            assert(!g_snap.valid && g_battery->timeRem == gaokun_ec::unknown);
            assert(g_battery->installed && g_battery->curCap == 48);
            packSample(12, 0);
            checkNoMeasurements(*g_battery);
            checkTimes(*g_battery, gaokun_ec::unknown, gaokun_ec::unknown,
                       gaokun_ec::unknown, gaokun_ec::unknown);
            failReg = -1;
            break;
        case 168:
            // Retry immediately on recovery, without waiting another 20 polls.
            assert(g_snap.valid && g_battery->curCap == 36);
            packSample(13, 22800000);
            checkNumber(*g_battery, "AppleRawCurrentCapacity", 1800);
            checkTimes(*g_battery, 54, 54, gaokun_ec::unknown, 54);
            assert(hasTelemetry() && !lidClosed && lidChanges == 0);
            regs[EC_LID_STATE] = 0;
            word(0x9a, INT16_MIN);
            break;
        case 170:
            assert(lidClosed && lidChanges == 1 && gaokun_ec_is_lid_closed());
            assert(gaokun_standby::effectiveBacklightLevel(requestedLevel, lidClosed) == 0);
            rejectSample(14); // signed current sentinel at debounced close
            word(0x9a, -1000);
            break;
        case 188:
            assert(lidClosed && hasTelemetry() && g_battery->timeRem == 108);
            packSample(15, 11400000);
            regs[EC_LID_STATE] = 2;
            word(0x92, 0xffff);
            break;
        case 190:
            assert(!lidClosed && lidChanges == 2 && !gaokun_ec_is_lid_closed());
            assert(gaokun_standby::effectiveBacklightLevel(requestedLevel, lidClosed) == requestedLevel);
            rejectSample(16); // invalid voltage at debounced open
            word(0x92, 11400);
            word(0x9a, -1200);
            break;
        case 208:
            assert(hasTelemetry() && g_battery->timeRem == 90);
            packSample(17, 13680000);
            // Display off with the lid open. The EC has no display input.
            requestedLevel = 0;
            // A display-off stall can outlive telemetry's 30 s TTL without
            // reaching the 60 s forced poll. No new pack sequence was issued.
            advanceAwake((gaokun_ec::kBatteryTelemetryMaxAgeMs + 1) * 1000000ULL);
            assert(!hasTelemetry());
            packSample(17, 13680000);
            word(0x96, 0xffff);
            break;
        case 228:
            assert(!lidClosed && gaokun_standby::effectiveBacklightLevel(requestedLevel, lidClosed) == 0);
            rejectSample(18); // invalid full capacity on an ordinary status poll
            word(0x96, 5000);
            word(0x9a, -1500);
            break;
        case 248: {
            assert(hasTelemetry() && g_battery->timeRem == 72);
            packSample(19, 17100000);
            unsigned state = 0;
            assert(!gaokun_ec_usb_orientation(0, &state) && state == 1 && !portAcks);
            portDcc = 5; // USB mux, opposite CC pin on C0
            portPending = true;
            break;
        }
        case 249: {
            unsigned state = 0;
            assert(!gaokun_ec_usb_orientation(0, &state) && state == 3 && portAcks == 1);
            packSample(19, 17100000); // the ACK itself is not a battery sample
            word(0x90, 101);
            break;
        }
        case 268:
            rejectSample(20); // first status after an orientation change
            word(0x90, 36);
            word(0x9a, -2000);
            break;
        case 288:
            assert(hasTelemetry() && portAcks == 1 && lidChanges == 2);
            packSample(21, 22800000);
            checkTimes(*g_battery, 54, 54, gaokun_ec::unknown, 54);
            regs[EC_LID_STATE] = 0;
            break;
        case 289:
            assert(!lidClosed && lidChanges == 2);
            break;
        case 290:
            assert(lidClosed && lidChanges == 3 && !g_snap.lidOpen);
            regs[EC_LID_STATE] = 2;
            break;
        case 291:
            assert(gaokun_ec_lid_recheck_ms() == 16);
            failReg = EC_LID_STATE;
            break;
        case 292:
        case 293:
            assert(lidChanges == 3);
            break;
        case 294:
            assert(g_ecStage == -6 && lidChanges == 3 && !g_snap.valid);
            assert(gaokun_ec_lid_recheck_ms() == 125 && !hasTelemetry());
            checkNoMeasurements(*g_battery);
            checkRemoved(*g_battery, "Serial");
            packSample(23, 0);
            portDcc = 4;
            failReg = -1;
            break;
        case 295:
            assert(!g_snap.lidOpen && lidChanges == 3 && g_ecStage == 4);
            assert(g_snap.serialNum == 0xbeef && gaokun_ec_lid_recheck_ms() == 16);
            break;
        case 296:
            assert(g_snap.lidOpen && lidChanges == 4 && hasTelemetry());
            packSample(25, 22800000);
            throw StopWorker{};
    }
    pollStart = clockTicks;
}

static void testHistory() {
    EcSnapshot s{};
    s.present = true;
    s.percent = 60;
    s.capMah = 3000;
    s.fullMah = 5000;
    s.voltageMv = 11400;
    gaokun_ec::History history;
    // Exercise the 12-sample ring across many wraps using a separate rolling sum.
    unsigned sum = 0;
    for (unsigned i = 1; i <= 1200; ++i) {
        s.currentMa = -int(1000 + i);
        sum += 1000 + i;
        if (i > 12) sum -= 1000 + i - 12;
        assert(history.update(s).empty == 180000 / (sum / (i < 12 ? i : 12)));
    }
    for (int invalid : {INT16_MIN, -49, 0, 49, INT16_MAX}) {
        s.currentMa = invalid;
        assert(history.update(s).remaining == gaokun_ec::unknown);
        s.currentMa = -50;
        assert(history.update(s).empty == 3600);
    }
    s.percent = 100;
    s.capMah = s.fullMah;
    s.acOnline = s.full = true;
    assert(history.update(s).remaining == gaokun_ec::unknown); // conflicting discharge current
    s.currentMa = 0;
    assert(history.update(s).remaining == 0);
}

static void testChargeTransitions() {
    constexpr unsigned unknown = gaokun_ec::unknown;
    GaokunBattery bat;
    g_ecInfo = true;
    regs[0x81] = 3; // AC remains connected even when the pack starts draining.
    word(0x90, 60);
    word(0x92, 11400);
    word(0x96, 5000);
    auto sample = [&](uint8_t state, int16_t ma, uint16_t mah) {
        regs[0x82] = state;
        word(0x94, mah);
        word(0x9a, uint16_t(ma));
        EcSnapshot s{};
        assert(readEcStatus(s));
        bat.publishSnapshot(s);
        assert(bat.extConn && bat.curCap == 60 && reads == sleeps);
    };
    sample(2, 500, 3000);
    checkTimes(bat, 240, unknown, 240, unknown);
    sample(2, 1500, 3020); // same whole percent, 1980 mAh left at 1000 mA
    checkTimes(bat, 118, unknown, 118, unknown);
    sample(1, -1200, 3020);
    checkTimes(bat, unknown, 151, unknown, 151);
    sample(2, 900, 3020);
    checkTimes(bat, 132, unknown, 132, unknown);
    sample(0, 0, 3020);
    checkTimes(bat, unknown, unknown, unknown, unknown);
    sample(2, 600, 3020);
    checkTimes(bat, 198, unknown, 198, unknown);
    sample(2, 600, 5001); // inconsistent raw capacity must not retain the last ETA
    checkRemoved(bat, "AppleRawCurrentCapacity");
    checkTimes(bat, unknown, unknown, unknown, unknown);
    sample(2, 1000, 3000);
    checkNumber(bat, "AppleRawCurrentCapacity", 3000);
    checkTimes(bat, 120, unknown, 120, unknown);
}

static bool testRepeatedPublication() {
    GaokunBattery bat;
    g_ecInfo = true;
    EcSnapshot s{};
    s.valid = s.present = s.discharging = true;
    s.percent = 60;
    s.capMah = 3000;
    s.fullMah = 5000;
    s.voltageMv = 11400;
    s.currentMa = -1000;
    s.tempDeciK = 3000;
    s.serialNum = 0x1234;
    strcpy(s.vendor, "A");
    strcpy(s.model, "M1");
    auto checkTelemetry = [](unsigned expectedPct, bool expectedAc, bool expectedCharging) {
        unsigned pct = 0;
        bool ac = false, charging = false;
        assert(gaokun_ec_battery_telemetry(nullptr, nullptr, nullptr, nullptr, &pct, &ac, &charging));
        assert(pct == expectedPct && ac == expectedAc && charging == expectedCharging);
    };
    bat.publishSnapshot(s);
    assert(bat.flagWrites == 5 && bat.stringWrites == 4);
    const auto flags = bat.flagWrites, strings = bat.stringWrites;
    for (unsigned i = 0; i < 64; ++i) {
        advanceAwake(5000000000ULL);
        bat.publishSnapshot(s);
        checkTelemetry(60, false, false);
    }
    const unsigned repeatFlags = bat.flagWrites - flags, repeatStrings = bat.stringWrites - strings;
    printf("64 repeated EC snapshots: flag writes=%u string writes=%u\n", repeatFlags, repeatStrings);
    checkString(bat, "Serial", "1234");
    checkString(bat, "BatterySerialNumber", "1234");
    // Only continuous time advances while asleep. The last identical sample renewed the TTL.
    clockTicks += gaokun_ec::kBatteryTelemetryMaxAgeMs * 1000000ULL;
    checkTelemetry(60, false, false);
    clockTicks += 1000000ULL;
    assert(!hasTelemetry());
    bat.publishSnapshot(s);
    checkTelemetry(60, false, false);

    s.present = false;
    s.acOnline = true;
    bat.publishSnapshot(s);
    assert(!hasTelemetry() && !bat.installed && !bat.charging && bat.curCap == 0);
    for (const char *key : {"Manufacturer", "DeviceName", "Serial", "BatterySerialNumber",
                            "AppleRawCurrentCapacity", "BatteryData"})
        checkRemoved(bat, key);
    s.present = s.charging = true;
    s.discharging = false;
    s.currentMa = 1000;
    s.percent = 24;
    s.capMah = 1200;
    s.serialNum = 0xbeef;
    strcpy(s.vendor, "B");
    // The replacement pack uses the same model as the removed pack.
    bat.publishSnapshot(s);
    assert(bat.installed && bat.charging && bat.curCap == 24 && bat.timeRem == 228);
    checkNumber(bat, "AppleRawCurrentCapacity", 1200);
    checkTelemetry(24, true, true);
    checkString(bat, "Manufacturer", "B");
    checkString(bat, "DeviceName", "M1");
    checkString(bat, "Serial", "BEEF");
    checkString(bat, "BatterySerialNumber", "BEEF");
    assert(bat.props->getObject("AppleRawExternalConnected") == kOSBooleanTrue);
    // A later identity read can replace a nonempty value without a removal.
    strcpy(s.model, "M2");
    s.full = true;
    s.charging = false;
    s.currentMa = 0;
    s.percent = 100;
    s.capMah = s.fullMah;
    bat.publishSnapshot(s);
    checkString(bat, "DeviceName", "M2");
    assert(bat.props->getObject("FullyCharged") == kOSBooleanTrue);
    checkTelemetry(100, true, false);
    return !repeatFlags && !repeatStrings;
}

int main() {
    // The host enters the worker directly, bypassing the probe's lock setup.
    IOLock bus{}, telemetry{};
    g_ec.busLock = &bus;
    g_telemLock = &telemetry;
    GaokunBattery bat;
    auto number = [&](const char *key) {
        auto *n = dynamic_cast<OSNumber *>(bat.properties->getObject(key));
        assert(n);
        return n->unsigned32BitValue();
    };
    auto sample = [&] {
        EcSnapshot s{};
        assert(readEcStatus(s));
        bat.publishSnapshot(s);
        assert(reads == sleeps);
    };
    constexpr unsigned unknown = gaokun_ec::unknown;
    regs[0x81] = 2;  // installed, unplugged
    regs[0x82] = 1;
    word(0x90, 60);
    word(0x92, 11400);
    word(0x94, 3000);
    word(0x96, 5000);
    word(0x9a, -1000);
    word(0x9c, 3000);
    g_ecInfo = true;
    sample();
    assert(bat.timeRem == 180 && bat.amperage == -1000);
    assert(number("AppleRawCurrentCapacity") == 3000 && number("GaokunBatteryDeciC") == 269);
    const unsigned withTemp = reads;

    // A weak supply can be connected while the battery still discharges.
    regs[0x81] = 3;
    regs[0x82] = 3; // discharge wins over a stale charging bit
    word(0x9a, -500);
    sample();
    assert(bat.extConn && !bat.charging && bat.timeRem == unknown);
    assert(number("AvgTimeToEmpty") == 360 && number("InstantTimeToEmpty") == 360);
    assert(number("AvgTimeToFull") == unknown);
    word(0x9a, -1500);
    sample();
    assert(number("AvgTimeToEmpty") == 180 && number("InstantTimeToEmpty") == 120);
    regs[0x82] = 0; // idle on AC, no explicit discharge
    sample();
    assert(bat.timeRem == unknown && number("AvgTimeToEmpty") == unknown);
    regs[0x82] = 1;
    word(0x9a, -500);
    sample();
    assert(number("AvgTimeToEmpty") == 360);
    regs[0x81] = 2;
    word(0x9a, -1500);
    sample();
    assert(bat.timeRem == 120); // unplug resets the average, too
    word(0x90, 0);
    word(0x94, 0);
    sample();
    assert(bat.critical && bat.curCap == 0 && number("AppleRawCurrentCapacity") == 0);
    assert(withTemp == 14);

    // A weak supply can leave only the charge bit set at 0% while draining.
    regs[0x81] = 3;
    regs[0x82] = 2;
    word(0x9a, -1);
    sample();
    assert(bat.extConn && !bat.charging && bat.critical && bat.timeRem == unknown);
    word(0x9a, 256);
    switchRateAfterLowByte = true; // two positive values can splice into zero
    const unsigned startRate = reads;
    sample();
    assert(reads - startRate == 16 && bat.amperage == 15 && bat.charging && !bat.critical);
    word(0x90, 2);
    regs[0x82] = 6;
    word(0x9a, 0);
    sample();
    assert(!bat.charging && bat.critical);
    word(0x9a, 15); // positive, below the estimate floor
    sample();
    assert(bat.charging && !bat.critical && bat.timeRem == unknown);
    regs[0x81] = 2; // adapter byte can precede a plug-in
    sample();
    assert(!bat.extConn && !bat.charging && !bat.critical);
    word(0x9a, -500);
    sample();
    assert(!bat.charging && bat.critical);

    // Temperature is optional. Its failure must not hide a new power source.
    regs[0x81] = 3;
    regs[0x82] = 2;
    word(0x90, 60);
    word(0x94, 3000);
    word(0x9a, 1000);
    failReg = 0x9d;
    sample();
    assert(bat.extConn && bat.charging && bat.timeRem == 120);
    assert(number("AvgTimeToEmpty") == unknown && number("AvgTimeToFull") == 120);
    assert(!bat.properties->getObject("GaokunBatteryDeciC"));
    assert(bat.properties->getObject("GaokunBatteryTempValid") == kOSBooleanFalse);
    assert(g_ecErrs == 1 && g_ecLastErr == -5);
    failReg = 0x98; // unused status word
    sample();
    assert(number("GaokunBatteryDeciC") == 269);
    failReg = 0x9b; // required high byte of signed current
    EcSnapshot invalid{};
    assert(!readEcStatus(invalid) && !invalid.valid && g_ecErrs == 2);

    g_ecInfo = false;
    failReg = 0x9c;
    const unsigned before = reads;
    GaokunBattery basic;
    EcSnapshot status{};
    assert(readEcStatus(status));
    basic.publishSnapshot(status);
    assert(reads - before == 12 && basic.timeRem == unknown && g_ecErrs == 2);
    assert(basic.charging && !basic.properties->getObject("GaokunBatteryTempValid"));
    word(0xa2, 5100);
    word(0xa4, 11576);
    word(0xaa, 42);
    failReg = 0xa6; // unused serial
    EcSnapshot info{};
    const unsigned start = reads;
    assert(readEcInfo(info) && reads - start == 6 && reads == sleeps);
    assert(info.designMah == 5100 && info.designMv == 11576 && info.cycles == 42);
    status.designMah = info.designMah;
    status.cycles = info.cycles;
    basic.publishSnapshot(status);
    assert(basic.props->getObject("DesignCapacity") && basic.props->getObject("CycleCount"));
    const unsigned updates = basic.updates;
    status.designMah = status.cycles = 0;
    basic.publishSnapshot(status);
    checkRemoved(basic, "DesignCapacity");
    checkRemoved(basic, "CycleCount");
    assert(basic.updates == updates + 1); // removal alone notifies IOPM clients
    regs[0x81] = 1;
    const unsigned absent = reads;
    assert(readEcStatus(info) && !info.present && !info.designMah && !info.cycles);
    assert(reads - absent == 2);
    basic.publishSnapshot(info);
    checkRemoved(basic, "AppleRawCurrentCapacity");
    basic.publishSnapshot(status);
    basic.clearEstimate();
    assert(basic.installed && basic.charging && basic.curCap == 60);
    checkRemoved(basic, "InstantAmperage");
    checkRemoved(basic, "AppleRawCurrentCapacity");
    g_ecInfo = true;
    infoReads = identityReads = ntcReads = serialReads = 0;
    word(0xa6, 0x1a2b);
    memcpy(regs + gaokun_ec::kEcBatModelReg, fullModel, gaokun_ec::kEcBatStrRawLen);
    regs[0x80] = 2;
    regs[0x81] = 2;
    regs[0x82] = 1;
    word(0x9a, -1000);
    g_ecReads = UINT32_MAX;
    g_ecErrs = UINT32_MAX;
    failReg = -1;
    packSample(0, 0);
    word(0x92, 11400);
    try { ecBatteryThread(nullptr, 0); } catch (const StopWorker &) {}
    assert(polls == 296 && reads == sleeps);
    g_battery->release();
    g_battery = nullptr;
    EcSnapshot drain = g_snap;
    gaokun_ec::DischargeSample cached;
    for (unsigned i = 0; i < 12; ++i) {
        auto x = drain;
        switch (i) {
            case 0: x.valid = false; break;
            case 1: x.present = false; break;
            case 2: x.acOnline = true; break;
            case 3: x.rawBatSt |= 2; break;
            case 4: x.discharging = false; break;
            case 5: x.voltageMv = 0xffff; break;
            case 6: x.fullMah = 0xffff; break;
            case 7: x.capMah = 0xffff; break;
            case 8: x.currentMa = INT16_MIN; break;
            case 9: x.currentMa = 0; break;
            case 10: x.currentMa = 1; break;
            case 11: x.charging = true; break;
        }
        cached.publish(drain);
        assert(uint32_t(cached.read()) == 22800000);
        cached.publish(x);
        assert(cached.read() == (uint64_t(i + 1) << 33));
    }
    drain.fullMah = 0xffff;
    basic.publishSnapshot(drain);
    checkRemoved(basic, "AppleRawCurrentCapacity");
    testHistory();
    GaokunBattery timer;
    assert(!timer.pollOverdue(100));
    clockTicks += 99;
    assert(!timer.pollOverdue(100));
    clockTicks += 100;
    assert(timer.pollOverdue(100));
    assert(!timer.pollOverdue(100));
    clockTicks -= 150;
    assert(!timer.pollOverdue(100));
    clockTicks += 150;
    assert(!timer.pollOverdue(100)); // first reliable anchor after rollback
    clockTicks += 100;
    assert(!timer.pollOverdue(0));
    testChargeTransitions();
    if (!testRepeatedPublication()) return 1;
    puts("PASS EC power transitions, idle, capacity drift, sleep, lid, display-off TTL, USB orientation, worker faults and counter wrap");
}
