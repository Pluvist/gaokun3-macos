// SPDX-License-Identifier: BSD-2-Clause-Patent
// Test the staged QcomIris worker's private state, with the real Dbuf writer.
#include <cassert>
extern "C" void gk_test_vt_lifecycle() {
    Session s{};
    Client c{};
    s.lock=IOLockAlloc();
    assert(s.lock);
    s.client=&c;
    c.transport=&s;
    s.pendingFrames=1;
    s.finishWanted=true;
    clock_interval_to_deadline(2000,kMillisecondScale,&s.finishDeadline);
    for (unsigned ports=0;ports<3;++ports) {
        s.outputStreaming=(ports&1)!=0;
        s.captureStreaming=(ports&2)!=0;
        IOLockLock(s.lock);
        answerFinish(&s);
        IOLockUnlock(s.lock);
        assert(!s.draining && s.finishWanted && !vt_host_errors);
    }
    // Cancellation while waiting for a new decoder-pool surface.
    c.send=[](void *p,const uint8_t *,uint32_t) {
        auto *session=static_cast<Session *>(p);
        IOLockLock(session->lock);
        session->stopping=true;
        IOLockUnlock(session->lock);
        return true;
    };
    bool cancelled=false;
    assert(!takeSurface(&s,0,cancelled) && cancelled && !s.awaitedRequest);
    assert(!vt_host_errors && vt_host_dbuf_cancelled==1);
    // No more Dbuf requests after teardown has started.
    c.send=[](void *,const uint8_t *,uint32_t)->bool { assert(false); return false; };
    cancelled=false;
    assert(!takeSurface(&s,0,cancelled) && cancelled && vt_host_dbuf_cancelled==2);
    assert(!vt_host_errors);
    IOLockFree(s.lock);
}
