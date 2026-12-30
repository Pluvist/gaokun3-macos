// SPDX-License-Identifier: BSD-2-Clause-Patent
// No device access. Exercise the production session with fake Darwin calls.
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

#define HBT_MOCK 1
#ifndef SIGALRM
#define SIGALRM 14
#endif
#define O_RDWR 2
#define O_CLOEXEC 4
#define O_NOFOLLOW 8
#define O_NONBLOCK 16
#define O_NOCTTY 32
#define _IO(g,n) (0x20000000u | ((g) << 8) | (n))
#define _IOR(g,n,t) (0x40000000u | (sizeof(t) << 16) | ((g) << 8) | (n))
#define TIOCEXCL 0x2000740du

static int mock_open(const char *, int);
static int mock_close(int);
static int mock_ioctl(int, unsigned, unsigned *);
static int mock_sysctl(const char *, void *, size_t *, void *, size_t);
static ssize_t mock_read(int, void *, size_t);
static ssize_t mock_write(int, const void *, size_t);
static uint64_t now, command_start, shutdown_start;
static unsigned timer;
static uint64_t milliseconds(void) { return now++; }
static void pause_io(void) { now += 2; }
static void mock_alarm(unsigned sec) {
    if (!sec && timer == 25) command_start = now;
    if (sec == 8) shutdown_start = now - 1;
    timer = sec;
}
#define open mock_open
#define close mock_close
#define ioctl mock_ioctl
#define read mock_read
#define write mock_write
#define sysctlbyname mock_sysctl
#define alarm mock_alarm
#include "../tools/bt/hbt.c"

enum fault {
    GOOD, BUSY, CLAIM_EINTR, CLAIM_TIMEOUT, CLAIM_SIGNAL, REUSED, ARM_FAIL,
    POWER_DENIED, POWER_ERROR, SHORT_SYSCTL,
    POWER_TIMEOUT, NEVER_READY, FAILED, BAD_BOOT, BAD_FW, TTY_BUSY, EXCL_FAIL,
    ZERO_WRITE, STALL_WRITE, STALL_READ, EOF_READ, INTERRUPT, EINTR_STREAM,
    EVENT_STREAM, LATE_BODY, WRONG_TYPE,
    BAD_LEN, BAD_OPCODE, NO_CREDIT, STATUS, BAD_VENDOR, CMD_STATUS, HW_ERROR,
    CLOSE_FAIL, QUIESCE_FAIL, NEVER_OFF, BAD_OFF, OFF_TIMEOUT, RELEASE_FAIL
};
enum { CONTROL = 10, SERIAL = 11 };
static struct {
    enum fault fault;
    unsigned claims, owner, armed, power, ready_checks, boot, firmware;
    unsigned tty, exclusive, writes, reads, stopped, sealed, off_checks, released;
    size_t tx, rx, read_limit, write_limit, split;
    uint8_t reply[24];
} s;

static int fail(int error) { errno = error; return -1; }
static int mock_open(const char *name, int flags) {
    if (!strcmp(name, "/dev/gkbtctl")) {
        assert(!s.claims++ && flags == (O_RDWR | O_CLOEXEC | O_NOFOLLOW));
        assert(timer == 25);
        if (s.fault == BUSY) return fail(EBUSY);
        if (s.fault == CLAIM_EINTR) return fail(EINTR);
        if (s.fault == CLAIM_TIMEOUT) { cancel(SIGALRM); return fail(EINTR); }
        s.owner = 1;
        if (s.fault == CLAIM_SIGNAL) cancel(SIGINT);
        return CONTROL;
    }
    assert(!strcmp(name, "/dev/cu.BLTH") && s.owner && s.ready_checks >= 2);
    assert(s.boot && s.firmware && !s.tty && timer == 25);
    assert(flags == (O_RDWR | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK | O_NOCTTY));
    if (s.fault == TTY_BUSY) return fail(EBUSY);
    s.tty = 1;
    return SERIAL;
}
static int mock_close(int fd) {
    assert(s.owner);
    if (fd == SERIAL) {
        assert(s.tty);
        s.tty = 0;
        return s.fault == CLOSE_FAIL ? fail(EIO) : 0;
    }
    assert(fd == CONTROL && !s.tty && !timer && !s.released++);
    assert(s.stopped || (s.sealed && s.off_checks >= 4 && s.boot == 2));
    s.owner = 0;
    return s.fault == RELEASE_FAIL ? fail(EIO) : 0;
}
static int mock_ioctl(int fd, unsigned cmd, unsigned *out) {
    assert(s.owner);
    if (fd == SERIAL) {
        assert(cmd == TIOCEXCL && s.tty && !s.exclusive++);
        return s.fault == EXCL_FAIL ? fail(EIO) : 0;
    }
    assert(fd == CONTROL);
    switch (cmd) {
    case 0x40045104:
        assert(s.fault != CLAIM_SIGNAL);
        if (!s.armed) *out = s.fault == REUSED ? 6 : 0;
        else if (s.sealed) {
            const unsigned phases[] = {2, 4, 5, 6};
            *out = s.fault == NEVER_OFF ? 5 : phases[s.off_checks++];
        } else {
            assert(s.power && !s.tty);
            *out = s.fault == FAILED ? 7 :
                (s.fault == NEVER_READY || !s.ready_checks++) ? 1 : 2;
        }
        return 0;
    case 0x20005108:
        assert(!s.armed++ && timer == 25);
        return s.fault == ARM_FAIL ? fail(EBUSY) : 0;
    case 0x2000510b:
        assert(!s.tty && s.tx == 4 && s.rx == 19 && !s.sealed++);
        return s.fault == QUIESCE_FAIL ? fail(EBUSY) : 0;
    case 0x20005103:
        assert(!s.tty && !s.stopped++);
        return 0;
    default: assert(0); return -1;
    }
}
static int mock_sysctl(const char *name, void *buf, size_t *size, void *in, size_t len) {
    assert(!in && !len && s.owner && s.armed);
    if (!strcmp(name, "kern.qbt_firmware")) {
        assert(s.boot && *size >= 8 && !s.firmware++);
        memcpy(buf, s.fault == BAD_FW ? "unknown" : "WCN6855", 8);
        *size = 8;
        return 0;
    }
    assert(*size == sizeof(int));
    if (!strcmp(name, "kern.qbt_power_on")) {
        assert(!s.power++ && timer == 25);
        if (s.fault == POWER_DENIED) return fail(EPERM);
        if (s.fault == POWER_TIMEOUT) { cancel(SIGALRM); return fail(EINTR); }
        if (s.fault == SHORT_SYSCTL) --*size;
        *(int *)buf = s.fault == POWER_ERROR ? EBUSY : 0;
    } else {
        assert(!strcmp(name, "kern.qbt_boot") && s.ready_checks >= 2);
        assert(timer == (s.sealed ? 8u : 25u));
        if (s.sealed && s.fault == OFF_TIMEOUT) { cancel(SIGALRM); return fail(EINTR); }
        ++s.boot;
        *(int *)buf = s.sealed ? (s.fault == BAD_OFF ? 0 : ENETDOWN) :
            (s.fault == BAD_BOOT ? EIO : 0);
    }
    return 0;
}
static ssize_t mock_write(int fd, const void *buf, size_t len) {
    static const uint8_t cmd[] = {1, 1, 0x10, 0};
    assert(fd == SERIAL && s.tty && s.exclusive && !timer && len == 4 - s.tx);
    assert(!memcmp(buf, cmd + s.tx, len));
    if (s.fault == ZERO_WRITE) return 0;
    if (s.fault == STALL_WRITE || !s.writes++) return fail(EAGAIN);
    if (s.writes == 3) return fail(EINTR);
    size_t n = len < s.write_limit ? len : s.write_limit;
    s.tx += n;
    return (ssize_t)n;
}
static ssize_t mock_read(int fd, void *buf, size_t len) {
    assert(fd == SERIAL && s.tx == 4 && s.tty && len && s.rx < sizeof s.reply);
    if (s.fault == INTERRUPT) { cancel(SIGTERM); return fail(EINTR); }
    if (s.fault == STALL_READ || !s.reads++) return fail(EWOULDBLOCK);
    if (s.fault == EOF_READ && s.rx == 9) return 0;
    if (s.fault == EINTR_STREAM || s.reads == 6) return fail(EINTR);
    if (s.fault == EVENT_STREAM && s.rx == 4) s.rx = 0;
    if (s.fault == LATE_BODY) now += 150;
    // All 19 bytes are queued together. Only the caller's remaining
    // header/body length, one forced split and the read cap limit copies.
    size_t n = len < s.read_limit ? len : s.read_limit;
    if (s.rx < s.split && n > s.split - s.rx) n = s.split - s.rx;
    assert(s.rx + n <= 19);
    memcpy(buf, s.reply + s.rx, n);
    s.rx += n;
    return (ssize_t)n;
}

static void reset(enum fault fault) {
    const uint8_t reply[] = {4, 0xff, 1, 0x0e, 4, 0x0e, 12, 1, 1, 0x10, 0,
                             12, 0x34, 0x12, 11, 0x1d, 0, 0xcd, 0xab};
    memset(&s, 0, sizeof s);
    memcpy(s.reply, reply, sizeof reply);
    command_start = shutdown_start = now = timer = caught = 0;
    s.fault = fault;
    s.read_limit = s.write_limit = 1;
    switch (fault) {
    case WRONG_TYPE: s.reply[4] = 2; break;
    case BAD_LEN: --s.reply[6]; break;
    case BAD_OPCODE: ++s.reply[8]; break;
    case NO_CREDIT: s.reply[7] = 0; break;
    case STATUS: s.reply[10] = 1; break;
    case BAD_VENDOR: s.reply[15] = 0; break;
    case CMD_STATUS: s.reply[5] = 0x0f; break;
    case HW_ERROR: s.reply[5] = 0x10; break;
    default: break;
    }
}

int main(void) {
    const char *args[] = {"hbt", "--read-local-version", "extra"};
    const char *bad[] = {"hbt", "--start"};
    assert(run(1, args) == 2 && run(2, bad) == 2 && run(3, args) == 2);
    assert(!s.claims && !s.writes && !s.reads && !s.power && !timer);
    puts("opt-in: 3 rejected invocations, no opens or I/O");
    reset(GOOD);
    assert(run(2, args) == 0 && s.released && !s.stopped && !s.owner);
    for (size_t split = 0; split < 19; ++split) {
        for (size_t cap = 1; cap <= 4; ++cap) {
            reset(GOOD);
            s.split = split;
            s.read_limit = sizeof s.reply;
            s.write_limit = cap;
            uint8_t v[8];
            const char *stage;
            assert(session(v, &stage) == 0 && !memcmp(v, s.reply + 11, sizeof v));
            assert(s.tx == 4 && s.rx == 19 && s.released && !s.stopped && !timer);
        }
    }
    puts("H4: bytewise reads + 19 joined/split layouts x 4 write caps passed");
    for (int f = BUSY; f <= RELEASE_FAIL; ++f) {
        reset((enum fault)f);
        uint8_t version[8];
        const char *stage;
        int result = session(version, &stage);
        assert(result && !s.owner && !s.tty && !timer);
        assert(s.released == (unsigned)(f > CLAIM_TIMEOUT));
        assert(s.stopped == (unsigned)(f > CLAIM_TIMEOUT && f != RELEASE_FAIL));
        if (f <= CLAIM_SIGNAL) assert(!s.armed && !s.power && !s.exclusive);
        if (f == CLAIM_EINTR || f == CLAIM_SIGNAL || f == INTERRUPT) assert(result == EINTR);
        if (f == CLAIM_TIMEOUT || f == POWER_TIMEOUT || f == OFF_TIMEOUT)
            assert(result == ETIMEDOUT);
        if (f == NEVER_READY || f == NEVER_OFF || f == STALL_WRITE || f == STALL_READ ||
            f == EINTR_STREAM || f == EVENT_STREAM || f == LATE_BODY) {
            unsigned budget = f == NEVER_READY ? START_MS : f == NEVER_OFF ? STOP_MS : HCI_MS;
            static const char *const names[] = {
                [NEVER_READY] = "starting", [NEVER_OFF] = "stopping",
                [STALL_WRITE] = "write EAGAIN", [STALL_READ] = "read EAGAIN",
                [EINTR_STREAM] = "read EINTR", [EVENT_STREAM] = "event flood",
                [LATE_BODY] = "late payload"
            };
            uint64_t elapsed = now - (f == NEVER_READY ? 0 :
                                      f == NEVER_OFF ? shutdown_start : command_start);
            // One final in-progress fake read can advance time by 150 ms.
            unsigned tolerance = f == LATE_BODY ? 152 : 4;
            assert(result == ETIMEDOUT && elapsed >= budget && elapsed <= budget + tolerance);
            printf("timeout %s: phase elapsed=%llu ms, budget=%u ms\n",
                   names[f], (unsigned long long)elapsed, budget);
        }
        if (f <= EXCL_FAIL) assert(!s.writes);
        if (f < QUIESCE_FAIL) assert(!s.sealed);
        assert(now < START_MS + HCI_MS + STOP_MS + 100);
    }
    puts("owner: busy, interrupted open, timed-out open, signal on successful claim passed");
    printf("hbt: 77 clean sessions and %d failure paths passed\n", RELEASE_FAIL);
    return 0;
}
