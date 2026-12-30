// SPDX-License-Identifier: GPL-2.0-only
// Optional native HID endpoint for the full-frame release tests.
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "HimaxFrame.h"

#ifdef NDEBUG
#error "HID replay requires assertions"
#endif

// Match the host declarations in himax_digitizer_replay.cpp. The unused
// bindPanel() requires these names, no IOKit calls are linked or made.
struct OSString { const char *getCStringNoCopy(); void release(); };
struct IOService {
    static IOService *serviceMatching(const char *), *getMatchingServices(IOService *);
    IOService *getNextObject();
    OSString *copyProperty(const char *);
    bool setProperty(const char *, OSString *);
    void release();
};
#define OSDynamicCast(T,p) static_cast<T *>(p)
#define OSSafeReleaseNULL(p) do { if (p) (p)->release(); (p)=nullptr; } while (0)
#include "GaokunDigitizer.h"

GaokunTouchStats gTouch{};

extern "C" int adjust_submit(const GkContact *contact)
{
    static gaokun::Digitizer digitizer{};
    static int x = -1, y = -1;
    const bool tip = contact != nullptr;
    const int expected_x = tip ? contact->x : x;
    const int expected_y = tip ? contact->y : y;
    assert(expected_x >= 0 && expected_y >= 0);
    const bool changed = !tip || x != expected_x || y != expected_y;
    pianotouch::NativeContact input{};
    if (tip) {
        assert(contact->id == 1 && !contact->palm);
        input = {1, false, expected_x, expected_y, expected_x, expected_y};
    }
    unsigned calls = 0;
    digitizer.update(tip ? &input : nullptr, unsigned(tip), false,
                     [&](const uint8_t *p, unsigned len) {
        ++calls;
        assert(len == 61 && p[0] == 1 && p[1] == (tip ? 7 : 4) && p[2] == 1);
        for (unsigned i = 7; i < len; ++i) assert(!p[i]);
        int hx = p[3] + 256*p[4], hy = p[5] + 256*p[6];
        assert(hx == expected_x*32767/2559 && hy == expected_y*32767/1599);
        x = (hx*2559 + 16383)/32767;
        y = (hy*1599 + 16383)/32767;
        return true;
    });
    assert(calls <= 1 && (!changed || calls == 1));
    assert(x == expected_x && y == expected_y && !digitizer.delivery.retry);
    int delivered = x;
    if (!tip) {
        assert(digitizer.router.downs == 1 && digitizer.router.ups == 1);
        assert(!digitizer.router.cancels && pianotouch::nativeIdle(digitizer.router));
        digitizer = {};
        x = y = -1;
    }
    return delivered;
}
