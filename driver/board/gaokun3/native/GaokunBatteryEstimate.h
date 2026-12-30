// SPDX-License-Identifier: BSD-2-Clause-Patent
// UniXNU-gts8wifi 61fc580 Gts8UsbHost.cpp and UniXNU-pipa-macos27
// b78ad4a NativeBattery.cpp, using actual Gaokun EC charge and signed mA.
#pragma once
#include <stdint.h>

namespace gaokun_ec {
constexpr unsigned unknown = 0xffffU;
struct Estimate {
    unsigned remaining = unknown, empty = unknown, full = unknown, instantEmpty = unknown;
};

// huawei-gaokun-battery.c (fc0dc32e1), register 0x9c in 0.1 K.
constexpr bool validTemp(uint16_t k) { return k >= 2331 && k <= 3931; }
constexpr int deciC(uint16_t k) { return int(k) - 2731; }

// One EC worker publishes a whole pair with one store. A reader must see
// the sequence change before using the measurement. Zero uW invalidates
// the previous sample, including during AC transitions and bus failures.
class DischargeSample {
    uint64_t pair = 0;
    uint32_t serial = 0;
public:
    template<class Sample>
    void publish(const Sample &s) {
        const bool onBattery = s.valid && s.present && !s.acOnline && !s.charging &&
            s.discharging && !(s.rawBatSt & 2U) && s.percent <= 100 &&
            s.voltageMv && s.voltageMv != unknown && s.fullMah && s.fullMah != unknown &&
            s.capMah <= s.fullMah && s.currentMa < 0 && s.currentMa != INT16_MIN;
        const uint32_t uw = onBattery ? uint32_t(s.voltageMv) * uint32_t(-int(s.currentMa)) : 0;
        __atomic_store_n(&pair, (uint64_t(++serial) << 32) | uw, __ATOMIC_RELEASE);
    }
    uint64_t read() const { return __atomic_load_n(&pair, __ATOMIC_ACQUIRE); }
};

class History {
    // The Gaokun EC has no average current in the existing read, unlike
    // MAX77705. Keep the last 12 same-direction samples (~one minute).
    static constexpr unsigned window = 12;
    uint16_t samples[window] = {};
    unsigned sum = 0, used = 0, cursor = 0;
    bool input = false, external = false;
    static unsigned minutes(unsigned mah, unsigned ma) {
        const auto value = mah * 60U / ma;
        return value > 5999 ? unknown : value;
    }

public:
    static constexpr unsigned statusPolls = 20;
    static constexpr unsigned historyPolls = window * statusPolls;
    void reset() { used = cursor = sum = 0; }

    template<class Sample>
    Estimate update(const Sample &s) {
        Estimate e;
        if (!s.present || !s.fullMah || s.fullMah == 0xffff || s.capMah > s.fullMah ||
            !s.voltageMv || s.voltageMv == 0xffff || s.percent > 100 ||
            s.currentMa == INT16_MIN || s.currentMa == INT16_MAX) {
            reset();
            return e;
        }
        const bool losingCharge = s.currentMa <= -50;
        if (s.acOnline && s.full && !s.discharging) {
            reset();
            // A rounded 100% can coexist with discharge current during a transition.
            if (!losingCharge) e.remaining = 0;
            return e;
        }
        const bool charging = s.acOnline && s.charging && !s.discharging &&
                              s.capMah < s.fullMah && s.currentMa >= 50;
        // A weak USB supply can leave the pack discharging. On AC require
        // both the EC discharge bit and a negative current.
        const bool draining = (!s.acOnline || s.discharging) && !s.charging && losingCharge;
        if (!charging && !draining) {
            reset();
            return e;
        }
        if (input != charging || external != s.acOnline) reset();
        input = charging;
        external = s.acOnline;
        const unsigned ma = charging ? s.currentMa : -int(s.currentMa);
        if (used == window) sum -= samples[cursor];
        else ++used;
        samples[cursor] = uint16_t(ma);
        cursor = (cursor + 1) % window;
        sum += ma;
        const unsigned avg = sum / used;
        if (charging) {
            e.remaining = e.full = minutes(s.fullMah - s.capMah, avg);
        } else {
            e.empty = minutes(s.capMah, avg);
            e.instantEmpty = minutes(s.capMah, ma);
            // AppleSmartBattery uses TimeRemaining for time to full on AC.
            if (!s.acOnline) e.remaining = e.empty;
        }
        return e;
    }
};
} // namespace gaokun_ec
