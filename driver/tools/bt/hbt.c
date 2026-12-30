// SPDX-License-Identifier: BSD-2-Clause-Patent
// Standalone macOS diagnostic for the optional Gaokun3 transport.
#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../../board/gaokun3/native/GaokunBtHci.h"

#ifndef HBT_MOCK
#include <fcntl.h>
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>

static uint64_t milliseconds(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return UINT64_MAX;
    return (uint64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}
static void pause_io(void) {
    struct timespec ts = {0, 2000000};
    (void)nanosleep(&ts, NULL);
}
#endif

// GaokunBtSession.inc powerControl and GaokunBtPower.h PowerRequest.
#define HBT_STOP _IO('Q', 3)
#define HBT_PHASE _IOR('Q', 4, unsigned)
#define HBT_ARM _IO('Q', 8)
#define HBT_QUIESCE _IO('Q', 11)
enum { HBT_IDLE = 0, HBT_STARTING = 1, HBT_READY = 2, HBT_VERIFIED = 4, HBT_STOPPING = 5, HBT_OFF = 6 };
enum { START_MS = 25000, HCI_MS = 2500, STOP_MS = 8000 };
static volatile sig_atomic_t caught;

static void cancel(int sig) {
    caught = sig;
}

static int check_time(uint64_t start, unsigned budget) {
    if (caught) return caught == SIGALRM ? ETIMEDOUT : EINTR;
    uint64_t now = milliseconds();
    if (start == UINT64_MAX || now == UINT64_MAX || now - start >= budget)
        return ETIMEDOUT;
    return 0;
}

// sysctlbyname can succeed while the worker returns a nonzero errno.
static int kernel_result(const char *name, int expected) {
    int value = -1;
    size_t size = sizeof value;
    if (sysctlbyname(name, &value, &size, NULL, 0)) return errno;
    if (size != sizeof value) return EPROTO;
    if (value == expected) return 0;
    return value > 0 ? value : EIO;
}

static int wait_phase(int ctl, unsigned goal, uint64_t start, unsigned budget) {
    for (;;) {
        int error = check_time(start, budget);
        if (error) return error;
        unsigned phase;
        if (ioctl(ctl, HBT_PHASE, &phase)) return errno;
        if (phase == goal) return 0;
        if (goal == HBT_READY ? phase != HBT_STARTING :
            (phase != HBT_READY && phase != HBT_VERIFIED && phase != HBT_STOPPING)) return EIO;
        pause_io();
    }
}

static int startup(int ctl, int *tty, uint64_t start) {
    int error = check_time(start, START_MS);
    if (error) return error;
    if (ioctl(ctl, HBT_ARM, NULL)) return errno;
    // Opening the TTY early consumes a generation. Only this sysctl can
    // start the armed worker. Never retry an interrupted power request.
    if ((error = check_time(start, START_MS))) return error;
    if ((error = kernel_result("kern.qbt_power_on", 0))) return error;
    // ttyOnline publishes before the worker changes Starting to Ready.
    if ((error = wait_phase(ctl, HBT_READY, start, START_MS))) return error;
    if ((error = kernel_result("kern.qbt_boot", 0))) return error;
    char firmware[64] = {0};
    size_t size = sizeof firmware;
    if (sysctlbyname("kern.qbt_firmware", firmware, &size, NULL, 0)) return errno;
    if (size != sizeof "WCN6855" || memcmp(firmware, "WCN6855", size)) return EPROTO;
    if ((error = check_time(start, START_MS))) return error;
    *tty = open("/dev/cu.BLTH", O_RDWR | O_NONBLOCK | O_NOCTTY | O_CLOEXEC | O_NOFOLLOW);
    if (*tty < 0) return errno;
    if (ioctl(*tty, TIOCEXCL, NULL)) return errno;
    return check_time(start, START_MS);
}

static int transfer(int fd, uint8_t *buf, size_t len, int send, uint64_t start) {
    while (len) {
        int error = check_time(start, HCI_MS);
        if (error) return error;
        ssize_t n = send ? write(fd, buf, len) : read(fd, buf, len);
        if (n > 0) {
            buf += n;
            len -= (size_t)n;
        } else if (!n) {
            return EIO;
        } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            pause_io();
        } else if (errno != EINTR) {
            return errno;
        }
    }
    return check_time(start, HCI_MS);
}

static unsigned word(const uint8_t *p) {
    return p[0] | ((unsigned)p[1] << 8);
}

static int local_version(int fd, uint8_t version[8]) {
    uint8_t cmd[] = {GK_BT_H4_COMMAND, 0x01, 0x10, 0};
    uint64_t start = milliseconds();
    int error = transfer(fd, cmd, sizeof cmd, 1, start);
    if (error) return error;
    for (;;) {
        uint8_t event[GK_BT_H4_MAX_EVENT];
        if ((error = transfer(fd, event, 3, 0, start))) return error;
        if (event[0] != GK_BT_H4_EVENT) return EPROTO;
        if ((error = transfer(fd, event + 3, event[2], 0, start))) return error;
        if (event[1] == 0x10 || event[1] == 0x0f) return EPROTO;
        if (event[1] != 0x0e) continue; // Complete asynchronous event.
        const uint8_t *p = gk_bt_hci_complete(event, 3u + event[2], 0x1001, 9);
        if (!p || !event[3] || p[0] || !p[1] || !p[4] || word(p + 5) != 0x001d)
            return EPROTO;
        memcpy(version, p + 1, 8);
        return 0;
    }
}

static int session(uint8_t version[8], const char **stage) {
    *stage = "claim";
    if (caught) return EINTR;
    // Include the claim in the startup budget. O_NONBLOCK does not bound
    // the kernel's PCATCH power wait. SIGALRM is installed without SA_RESTART.
    uint64_t start = milliseconds();
    alarm(START_MS / 1000);
    int ctl = open("/dev/gkbtctl", O_RDWR | O_CLOEXEC | O_NOFOLLOW);
    if (ctl < 0) {
        int error = errno;
        alarm(0);
        return caught == SIGALRM ? ETIMEDOUT : error;
    }
    int tty = -1;
    unsigned phase;
    int error = check_time(start, START_MS);
    if (!error && ioctl(ctl, HBT_PHASE, &phase)) error = errno;
    if (!error && phase != HBT_IDLE) error = EBUSY;
    if (!error) {
        *stage = "startup";
        error = startup(ctl, &tty, start);
    }
    alarm(0);
    if (caught == SIGALRM) error = ETIMEDOUT;
    if (!error) {
        *stage = "Read Local Version Information";
        error = local_version(tty, version);
    }
    if (tty >= 0 && close(tty) && !error) {
        *stage = "close TTY";
        error = errno;
    }
    if (!error) {
        *stage = "shutdown";
        start = milliseconds();
        alarm(STOP_MS / 1000);
        if (ioctl(ctl, HBT_QUIESCE, NULL)) error = errno;
        if (!error) error = wait_phase(ctl, HBT_OFF, start, STOP_MS);
        if (!error) error = kernel_result("kern.qbt_boot", ENETDOWN);
        if (!error) error = check_time(start, STOP_MS);
        alarm(0);
        if (caught == SIGALRM) error = ETIMEDOUT;
    }
    // HBT_STOP cancels a pending startup or incomplete transfer. Final close
    // also calls PowerRequest::stop, even if the ioctl itself fails.
    if (error && ioctl(ctl, HBT_STOP, NULL))
        fprintf(stderr, "hbt: cancel failed: %s\n", strerror(errno));
    if (close(ctl) && !error) {
        *stage = "release owner";
        error = errno;
    }
    return error;
}

static int run(int argc, const char *const argv[]) {
    if (argc != 2 || strcmp(argv[1], "--read-local-version")) {
        fprintf(stderr, "usage: hbt --read-local-version (uses one experimental power cycle)\n");
        return 2;
    }
    uint8_t v[8];
    const char *stage;
    int error = session(v, &stage);
    if (error) {
        fprintf(stderr, "hbt: %s: %s (%d)\n", stage, strerror(error), error);
        return 1;
    }
    printf("HCI=%u revision=0x%04x LMP=%u manufacturer=0x%04x subversion=0x%04x\n",
           (unsigned)v[0], word(v + 1), (unsigned)v[3], word(v + 4), word(v + 6));
    return 0;
}

#ifndef HBT_MOCK
int main(int argc, char **argv) {
    struct sigaction sa = {0};
    sa.sa_handler = cancel;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGINT, &sa, NULL) || sigaction(SIGTERM, &sa, NULL) ||
        sigaction(SIGHUP, &sa, NULL) || sigaction(SIGALRM, &sa, NULL)) {
        perror("hbt: sigaction");
        return 1;
    }
    return run(argc, (const char *const *)argv);
}
#endif
