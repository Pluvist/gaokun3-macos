// SPDX-License-Identifier: BSD-2-Clause-Patent
#import <AppKit/AppKit.h>
#import <QuartzCore/QuartzCore.h>

#include "nframe.h"
#include <stdio.h>
#include <stdlib.h>
#include <sys/sysctl.h>

@interface NFObserver : NSObject {
@public
    NFStats *stats;
    CFTimeInterval deadline;
}
- (void)tick:(CADisplayLink *)link;
@end

@implementation NFObserver
- (void)tick:(CADisplayLink *)link
{
    const CFTimeInterval now = CACurrentMediaTime();
    if (stats && now < deadline)
        nf_observe(stats, now, link.timestamp, link.targetTimestamp);
}
@end

static NFPanel panelSnapshot(void)
{
    NFPanel result = {0};
    char text[NF_PANEL_SIZE];
    size_t n = sizeof(text);
    if (!sysctlbyname("kern.gaokun_cadence", text, &n, NULL, 0))
        nf_panel_decode(&result, text, n);
    return result;
}

static int capture(int seconds)
{
    [NSApplication.sharedApplication setActivationPolicy:NSApplicationActivationPolicyProhibited];
    NSScreen *screen = NSScreen.screens.firstObject;
    if (!screen) {
        fputs("nframe_error=no_screen\n", stderr);
        return 2;
    }
    NFObserver *observer = [NFObserver new];
    NFStats storage = {0};
    NFStats *stats = &storage;
    stats->capacity = (size_t)seconds * 512 + 1;
    stats->intervals_ms = calloc(stats->capacity, sizeof(double));
    if (!stats->intervals_ms) {
        fputs("nframe_error=allocation\n", stderr);
        return 3;
    }
    CADisplayLink *link = [screen displayLinkWithTarget:observer selector:@selector(tick:)];
    if (!link) {
        free(stats->intervals_ms);
        fputs("nframe_error=no_display_link\n", stderr);
        return 2;
    }
    const NFPanel pre = panelSnapshot();
    const double start = CACurrentMediaTime();
    observer->stats = stats;
    observer->deadline = start + seconds;
    [link addToRunLoop:NSRunLoop.mainRunLoop forMode:NSRunLoopCommonModes];
    bool interrupted = false;
    for (;;) {
        const double remaining = observer->deadline - CACurrentMediaTime();
        if (remaining <= 0) break;
        @autoreleasepool {
            // A timeout works even if the display never fires a callback.
            SInt32 result = CFRunLoopRunInMode(kCFRunLoopDefaultMode,
                                               remaining < 1 ? remaining : 1, false);
            if (result == kCFRunLoopRunFinished || result == kCFRunLoopRunStopped) {
                interrupted = true;
                break;
            }
        }
    }
    // tick: and teardown are serialized on the main run loop. Detach the
    // borrowed pointer before invalidation releases the display link target.
    observer->stats = NULL;
    const double elapsed = CACurrentMediaTime() - start;
    [link invalidate];
    const NFPanel post = panelSnapshot();
    char panel[NF_PANEL_SIZE];
    nf_panel_report(panel, &pre, &post);
    char report[NF_REPORT_SIZE];
    const bool formatted = nf_format_report(report, stats, seconds, elapsed);
    free(stats->intervals_ms);
    if (!formatted || fputs(report, stdout) == EOF || fputs(panel, stdout) == EOF ||
        fflush(stdout) == EOF) {
        fputs("nframe_error=report\n", stderr);
        return 3;
    }
    if (interrupted || stats->overflow) {
        fputs("nframe_error=partial_capture\n", stderr);
        return 3;
    }
    return stats->count ? 0 : 2;
}

int main(int argc, const char *argv[])
{
    const int seconds = nf_seconds(argc, argv);
    if (!seconds) {
        fprintf(stderr, "usage: nframe [--seconds 1..%d]\n", NF_MAX_SECONDS);
        return 64;
    }
    @autoreleasepool {
        return capture(seconds);
    }
}
