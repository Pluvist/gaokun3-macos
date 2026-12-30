/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "xnu_fixture.h"
#include "qbt_tty.c"
#undef printf
#include "gk_runtime.h"

static uint8_t input[BT_TTY_FIFO*2],output[sizeof(input)];
static unsigned kicks,failures,cases;
static void check(const char *name,bool ok) {
    ++cases;
    if(!ok){++failures;printf("FAIL %s\n",name);}
}
static void kick(void *p) { (void)p; assert(!locked); ++kicks; }
static int no_power(void *p,bool on,bool from_open) {
    (void)p;(void)on;(void)from_open;
    return forbidden();
}
static struct uio request(bool write,uint8_t *p,unsigned n) {
    return (struct uio){p,n,0,UINT32_MAX,write};
}
static void reset(void) {
    assert(!locked);
    memset(&bt_tty,0,sizeof(bt_tty));
    memset(&bt_ops,0,sizeof(bt_ops));
    for(int i=0;i<4;++i)qbt_transport_activity[i]=0;
    bt_tty.major=1; bt_tty.node=&bt_tty; bt_tty.node_thread=true;
    bt_tty.boot=-1;
    wait_error=waits=wakes=kicks=0;
    wait_hook=NULL;copy_hook=NULL;
    struct qbt_transport_ops ops={NULL,kick,no_power};
    assert(qbt_transport_init(&ops)==0);
}
static void start(void) {
    reset();
    qbt_transport_boot_result(0,NULL,3000000);
    assert(bt_tty_open(0,0,0,NULL)==0 && qbt_transport_active());
    assert(bt_generation()==1);
}
static void close_tty(void){assert(bt_tty_close(0,0,0,NULL)==0);}
static void reopen(void) {
    close_tty();
    assert(bt_tty_open(0,0,0,NULL)==0);
    assert(bt_generation()==2);
}
static int control(unsigned cmd,int *p){return bt_tty_ioctl(0,cmd,(char *)p,0,NULL);}
static unsigned queued(unsigned cmd) {
    int n=-1;
    assert(control(cmd,&n)==0 && n>=0);
    return (unsigned)n;
}
static int ready(int op){return bt_tty_select(0,op,NULL,NULL);}
static void fill(unsigned n) {
    struct uio u=request(true,input,n);
    assert(!bt_tty_write(0,&u,IO_NDELAY) && u.moved==n);
}
static void test_nonblocking(void) {
    unsigned bad=0,stalled=0,again_after_write=0;
    for(unsigned room=0;room<=1024;++room){
        start();
        fill(BT_TTY_FIFO-room);
        assert(ready(FWRITE)==(room!=0));
        struct uio u=request(true,input+BT_TTY_FIFO-room,1025);
        int err=bt_tty_write(0,&u,IO_NDELAY);
        unsigned n=queued(BT_TIOCOUTQ);
        assert(!waits && n==BT_TTY_FIFO-room+u.moved && n<=BT_TTY_FIFO);
        assert(qbt_transport_tx_take_for(1,output,sizeof(output))==n && !memcmp(input,output,n));
        if(room && !u.moved)++stalled;
        if(u.moved && err==EAGAIN)++again_after_write;
        if(err!=(room?0:EAGAIN) || u.moved!=room)++bad;
        close_tty();
        assert(qbt_transport_drained(1));
    }
    printf("TX cases=1025 mismatches=%u stalled=%u EAGAIN-after-write=%u\n",
           bad,stalled,again_after_write);
    check("short-nonblocking",!bad);
    start();
    fill(BT_TTY_FIFO);
    assert(!ready(FWRITE) && bt_tty.wsel.records==1);
    assert(!qbt_transport_tx_take_for(0,output,1) && !qbt_transport_tx_take_for(2,output,1));
    assert(!bt_tty.wsel.wakes);
    assert(qbt_transport_tx_take_for(1,output,37)==37 && bt_tty.wsel.wakes==1);
    struct uio u=request(true,input+BT_TTY_FIFO,512);
    int e=bt_tty_write(0,&u,IO_NDELAY);
    unsigned n=qbt_transport_tx_take_for(1,output+37,BT_TTY_FIFO);
    check("wrapped-prefix",!e && u.moved==37 && n==BT_TTY_FIFO && !memcmp(input,output,37+n));
}
/* Interrupt a blocking call at every possible FIFO slack in [0,1024].
 * Retry from the actual residual, a byte at a time. Interrupt every full
 * one-byte write before retiring a varying, independently chosen prefix. */
static void test_interrupt_resume(void) {
    unsigned after_progress=0,before_progress=0,blocked=0,resumed=0,verified=0;
    for(unsigned room=0;room<=1024;++room){
        start();
        const unsigned preload=BT_TTY_FIFO-room,total=preload+1025;
        fill(preload);
        wait_error=EINTR;
        struct uio first=request(true,input+preload,1025);
        int err=bt_tty_write(0,&first,0);
        assert(waits==1 && !bt_tty.copying && first.moved==(room/512)*512);
        assert(queued(BT_TIOCOUTQ)==preload+first.moved);
        if(first.moved){
            assert(err==0 || err==EINTR);
            if(err==EINTR)++after_progress;
        } else {
            assert(err==EINTR);
            ++before_progress;
        }
        unsigned drained=0;
        for(unsigned i=preload+first.moved;i<total;++i){
            struct uio byte=request(true,input+i,1);
            if(i-drained==BT_TTY_FIFO){
                assert(!ready(FWRITE));
                unsigned wake=bt_tty.wsel.wakes,old=kicks;
                waits=0;
                assert(bt_tty_write(0,&byte,0)==EINTR && waits==1 && !byte.moved);
                assert(queued(BT_TIOCOUTQ)==BT_TTY_FIFO && old==kicks);
                ++blocked;
                unsigned take=1+(i+room*13)%37;
                assert(qbt_transport_tx_take_for(1,output+drained,take)==take);
                assert((unsigned)bt_tty.wsel.wakes==wake+1);
                drained+=take;
            }
            waits=0;
            assert(ready(FWRITE) && !bt_tty_write(0,&byte,0) && !waits && byte.moved==1);
            ++resumed;
        }
        assert(qbt_transport_tx_take_for(1,output+drained,BT_TTY_FIFO)==total-drained);
        assert(!memcmp(input,output,total) && !queued(BT_TIOCOUTQ));
        verified+=total;
        close_tty(); assert(qbt_transport_drained(1));
    }
    printf("EINTR zero-progress=%u after-progress=%u byte-interrupts=%u resumed=%u verified=%u\n",
           before_progress,after_progress,blocked,resumed,verified);
    check("interrupted-prefix",after_progress==0);
}
static void lose_power(void){
    qbt_transport_power_result(false,EIO,NULL,0);
    qbt_transport_boot_result(0,NULL,3000000);
}
static void close_wait(const char *name){
    assert(!strcmp(name,"btread")||!strcmp(name,"btwrite")||!strcmp(name,"btdrain"));
    reopen();
    assert(qbt_transport_receive_for(2,input,5)==5);
    fill(7);
}
static void wait_boot(const char *name){
    assert(!strcmp(name,"btopen"));
    check("booting-writable",!ready(FWRITE));
    qbt_transport_boot_result(0,NULL,3000000);
}
static void test_close(void) {
    start();
    struct uio u=request(true,input,6);
    copy_hook=reopen;
    assert(bt_tty_write(0,&u,0)==ENXIO);
    check("copyin-close",!qbt_transport_drained(1));
    assert(!qbt_transport_tx_pending() && !bt_tty.copying);
    close_tty(); assert(qbt_transport_drained(2));
    start();
    assert(qbt_transport_receive_for(1,input,8)==8);
    copy_hook=reopen;
    u=request(false,output,8);
    assert(!bt_tty_read(0,&u,0) && u.moved==8);
    assert(!qbt_transport_drained(1) && !bt_tty.copying && !bt_tty.discarded);
    close_tty(); assert(qbt_transport_drained(2));
    start();
    u=request(true,input,5);u.fault_at=2;
    assert(bt_tty_write(0,&u,0)==EFAULT && u.moved==2 && !qbt_transport_tx_pending());
    close_tty();check("partial-copyin-fault",!qbt_transport_drained(1));
    start();
    u=request(true,input,5);u.fault_at=0;
    assert(bt_tty_write(0,&u,0)==EFAULT && !bt_tty.copying && !u.moved);
    close_tty();assert(qbt_transport_drained(1));
    start();
    assert(qbt_transport_receive_for(1,input,12)==12);
    u=request(false,output,12);u.fault_at=3;
    assert(bt_tty_read(0,&u,0)==EFAULT && u.moved==3);
    close_tty();assert(!qbt_transport_drained(1));
    start();
    fill(16);
    copy_hook=lose_power;
    u=request(true,input,8);
    assert(bt_tty_write(0,&u,0)==ENXIO && !qbt_transport_active());
    assert(!queued(BT_TIOCOUTQ) && ready(FWRITE) && ready(FREAD));
    check("failed-empty-drain",control(BT_TIOCDRAIN,NULL)==ENXIO);
    close_tty();assert(!qbt_transport_drained(1));
    for(int which=0;which<3;++which){
        start();wait_hook=close_wait;
        u=request(which==1,input,5);
        if(which)fill(BT_TTY_FIFO);
        int e=which==0?bt_tty_read(0,&u,0):which==1?bt_tty_write(0,&u,0):control(BT_TIOCDRAIN,NULL);
        assert(e==ENXIO && !u.moved && waits==1);
        assert(queued(BT_FIONREAD)==5 && queued(BT_TIOCOUTQ)==7);
    }
    reset();wait_hook=wait_boot;
    assert(!bt_tty_open(0,0,0,NULL) && ready(FWRITE));
    start();fill(1);close_tty();assert(!qbt_transport_drained(1));
    start();assert(qbt_transport_receive_for(1,input,1)==1);close_tty();assert(!qbt_transport_drained(1));
    start();assert(!qbt_transport_quiesce());close_tty();assert(qbt_transport_quiesce());
    assert(bt_tty_open(0,0,0,NULL)==EBUSY);
    reset();qbt_transport_activity[2]=UINT32_MAX;
    assert(bt_tty_open(0,0,0,NULL)==EOVERFLOW);
}

/* Link the real parser and runtime so FIFO drain and H4 drain are measured
 * independently. Only the endpoints and the monotonic clock are synthetic. */
static uint64_t ticks(void *p){(void)p;return 1;}
static bool idle(void *p){(void)p;return true;}
static int clock_vote(void *p,bool on){(void)p;return on?0:-1;}
static size_t send_one(void *p,const uint8_t *b,size_t n){
    (void)p;(void)b;return n?1:0;
}
static uint32_t delivery_generation;
static unsigned blocked_deliveries;
static size_t deliver(void *p,const uint8_t *b,size_t n){
    (void)p;
    size_t accepted=qbt_transport_receive_for(delivery_generation,b,(uint32_t)n);
    if(!accepted)++blocked_deliveries;
    return accepted;
}
static struct qbt *attach(void) {
    delivery_generation=bt_generation();
    struct qbt_platform ops={.now_ns=ticks,.uart_drained=idle,.uart_write=send_one,
        .clock=clock_vote,.receive=deliver};
    struct qbt *q=gk_runtime_attach(&ops);
    assert(q);
    gk_runtime_track(q);
    return q;
}
/* Neither an 8192-byte FIFO nor the core ring ends on a 517-byte ACL
 * boundary. Keep both full and refill each released prefix immediately. */
enum { ACL_SIZE=517, ACL_COUNT=96 };
static uint8_t tx_stream[ACL_SIZE*ACL_COUNT];
struct refill_wire { uint64_t now; unsigned sent,calls,refused; bool mismatch; };
static uint64_t refill_time(void *p){return ((struct refill_wire *)p)->now;}
static size_t refill_send(void *ctx,const uint8_t *p,size_t n) {
    struct refill_wire *w=ctx;
    assert(n && n<=ACL_SIZE-w->sent%ACL_SIZE && n<=sizeof(tx_stream)-w->sent);
    if(w->calls++%7==0){++w->refused;return 0;}
    if(n>32)n=32;
    if(memcmp(p,tx_stream+w->sent,n))w->mismatch=true;
    w->sent+=(unsigned)n;
    return n;
}
static void test_tx_refill(void) {
    for(unsigned i=0;i<ACL_COUNT;++i) {
        uint8_t *p=tx_stream+i*ACL_SIZE;
        memcpy(p,(uint8_t[]){2,1,0,0,2},5);
        for(unsigned j=5;j<ACL_SIZE;++j)p[j]=(uint8_t)(i+37*j);
    }
    start();
    struct refill_wire w={.now=1};
    struct qbt_platform ops={.context=&w,.now_ns=refill_time,.uart_drained=idle,
        .uart_write=refill_send,.clock=clock_vote,.receive=deliver};
    struct qbt *q=gk_runtime_attach(&ops);
    assert(q);
    size_t capacity=qbt_transmit_capacity(q);
    struct uio u=request(true,tx_stream,sizeof(tx_stream));
    assert(!bt_tty_write(0,&u,IO_NDELAY) && u.moved==BT_TTY_FIFO);
    unsigned passes=0,refills=0;
    while(w.sent<sizeof(tx_stream)) {
        assert(++passes<sizeof(tx_stream) && !gk_runtime_failed(q));
        size_t room=qbt_transmit_capacity(q);
        unsigned pending=qbt_transport_tx_pending();
        assert(u.moved==w.sent+capacity-room+pending);
        if(!room || !pending) {
            unsigned before=w.sent;
            if(!w.calls) {
                assert(!room && pending==BT_TTY_FIFO);
                assert(qbt_transmit(q,tx_stream+capacity,1)==-ENOBUFS);
            }
            qbt_step(q);
            assert(qbt_transmit_capacity(q)==room+w.sent-before);
            if(w.sent==before) {
                uint64_t next=qbt_deadline(q);
                assert(next>w.now && next!=UINT64_MAX);
                w.now=next;
            }
            continue;
        }
        unsigned before=u.moved;
        int wakes_before=bt_tty.wsel.wakes;
        if(uio_resid(&u)) {
            assert(pending==BT_TTY_FIFO && !ready(FWRITE));
            assert(bt_tty_write(0,&u,IO_NDELAY)==EAGAIN && u.moved==before);
        }
        unsigned take=qbt_transport_tx_take_for(1,output,(unsigned)MIN(room,128u));
        assert(take && take<=pending && !qbt_transmit(q,output,take));
        if(uio_resid(&u)) {
            assert(ready(FWRITE) && bt_tty.wsel.wakes==wakes_before+1);
            assert(!bt_tty_write(0,&u,IO_NDELAY));
            assert(u.moved-before==MIN(take,sizeof(tx_stream)-before));
            if(w.sent && room==take && u.moved-before==take) {
                assert(!qbt_transmit_capacity(q) && qbt_transport_tx_pending()==BT_TTY_FIFO);
                ++refills;
            }
        }
    }
    struct qbt_stats stats;
    qbt_get_stats(q,&stats);
    assert(refills && w.refused && stats.tx_refused==w.refused && stats.tx_rejected==1);
    assert(stats.host_bytes==sizeof(tx_stream) && stats.tx_bytes==sizeof(tx_stream));
    assert(!uio_resid(&u) && !waits && !qbt_transport_tx_pending() && gk_runtime_idle(q));
    check("H4-refill-byte-order",!w.mismatch);
    printf("TX refill frames=%u bytes=%u full-refills=%u refused=%u mismatch=%u\n",
           ACL_COUNT,w.sent,refills,w.refused,(unsigned)w.mismatch);
    close_tty();assert(qbt_transport_drained(1));
    gk_runtime_detach(q);
}
static void unblock(const char *name) {
    const int before=wakes;
    if(!strcmp(name,"btread")) {
        assert(qbt_transport_receive_for(1,input,1)==1);
    } else if(!strcmp(name,"btwrite")) {
        // A 512-byte blocking writer still needs notification once
        // the FIFO is no longer full but has only 256 bytes free.
        assert(qbt_transport_tx_take_for(1,output,256)==256);
    } else {
        assert(!strcmp(name,"btdrain"));
        assert(qbt_transport_tx_take_for(1,output,sizeof(output))==BT_TTY_FIFO);
    }
    assert(wakes==before+1);
}
static void power_down_wait(const char *name) {
    assert(!strcmp(name,"btread") || !strcmp(name,"btwrite") || !strcmp(name,"btdrain"));
    const int before=wakes;
    qbt_transport_power_result(false,EIO,NULL,115200);
    // The boot and power channels plus exactly one blocked FIFO channel.
    assert(wakes==before+3);
}
static void test_fifo_wakes(void) {
    start();
    struct qbt *q=attach();
    assert(!ready(FREAD));
    const int before=wakes;
    uint8_t header[]={2,1,0,0,16}; // 4096-byte ACL, one byte per RX callback
    assert(qbt_receive(q,header,sizeof(header))==sizeof(header));
    for(unsigned i=0;i<4096;++i)assert(qbt_receive(q,input+i,1)==1);
    assert(bt_tty.rsel.wakes==1 && ready(FREAD));
    struct uio u=request(false,output,4101);
    assert(!bt_tty_read(0,&u,0) && u.moved==4101);
    assert(!memcmp(header,output,sizeof(header)) && !memcmp(input,output+5,4096));
    fill(BT_TTY_FIFO);
    assert(!ready(FWRITE));
    for(unsigned i=0;i<BT_TTY_FIFO;i+=128)
        assert(qbt_transport_tx_take_for(1,output+i,128)==128);
    assert(bt_tty.wsel.wakes==1 && ready(FWRITE) && !memcmp(input,output,BT_TTY_FIFO));
    printf("FIFO wakeup calls without sleepers=%d, select RX/TX=%d/%d\n",
           wakes-before,bt_tty.rsel.wakes,bt_tty.wsel.wakes);
    check("no-sleepers",wakes==before);
    gk_runtime_detach(q);

    wait_hook=unblock;
    u=request(false,output,1);
    assert(!bt_tty_read(0,&u,0) && u.moved==1 && waits==1);
    fill(BT_TTY_FIFO);
    u=request(true,input,512);
    assert(!bt_tty_write(0,&u,0) && u.moved==512 && waits==3);
    assert(!control(BT_TIOCDRAIN,NULL) && waits==4);
    close_tty();
    assert(qbt_transport_drained(1));

    for(unsigned op=0;op<3;++op){
        start();
        if(op)fill(BT_TTY_FIFO);
        wait_hook=power_down_wait;
        u=request(op==1,output,1);
        int err=op==0?bt_tty_read(0,&u,0):op==1?bt_tty_write(0,&u,0):control(BT_TIOCDRAIN,NULL);
        assert(err==ENXIO && waits==1 && !u.moved && !qbt_transport_active());
        const int after=wakes;
        close_tty();
        assert(!qbt_transport_drained(1) && wakes==after);
    }
}
static struct qbt *waiting_link;
static const uint8_t completion[]={4,14,4,1,1,16,0};
static void test_rx_backpressure(void) {
    // Split the first event at every FIFO offset. The second event must
    // stay with the UART until the TTY accepts the held suffix.
    const uint8_t pair[]={4,14,4,1,1,16,0, 4,0xff,2,0xfd,0xfe};
    blocked_deliveries=0;
    for(unsigned room=0;room<sizeof(completion);++room) {
        start();
        struct qbt *q=attach();
        unsigned before=blocked_deliveries;
        unsigned preload=BT_TTY_FIFO-room;
        assert(qbt_transport_receive_for(1,input,preload)==preload);
        size_t used=qbt_receive(q,pair,sizeof(pair));
        assert(used==sizeof(completion) && queued(BT_FIONREAD)==BT_TTY_FIFO);
        for(unsigned i=0;i<32;++i)
            assert(!qbt_receive(q,pair+used,sizeof(pair)-used));
        struct qbt_stats stats;
        qbt_get_stats(q,&stats);
        assert(stats.backpressure==blocked_deliveries-before);
        assert(stats.rx_bytes==used && stats.delivered_bytes==room && !gk_runtime_boundary(q));
        struct uio u=request(false,output,preload);
        assert(!bt_tty_read(0,&u,0) && u.moved==preload && !memcmp(input,output,preload));
        if(!room) {
            assert(!qbt_receive(q,NULL,0));
            assert(queued(BT_FIONREAD)==used);
        }
        assert(qbt_receive(q,pair+used,sizeof(pair)-used)==sizeof(pair)-used);
        assert(queued(BT_FIONREAD)==sizeof(pair) && gk_runtime_idle(q));
        u=request(false,output,sizeof(pair));
        assert(!bt_tty_read(0,&u,0) && u.moved==sizeof(pair) && !memcmp(pair,output,sizeof(pair)));
        qbt_get_stats(q,&stats);
        assert(stats.rx_bytes==sizeof(pair) && stats.delivered_bytes==sizeof(pair));
        close_tty();assert(qbt_transport_drained(1));
        gk_runtime_detach(q);
    }
    printf("RX blocked calls=%u refusals=%u\n",(unsigned)sizeof(completion)*33,blocked_deliveries);
    check("one-refusal-per-call",blocked_deliveries==sizeof(completion)*33);
}
/* The reader frees one byte after the FIFO rejects input, before the
 * executor sees that refusal. A kick schedules the next step. */
static uint8_t max_acl[5+UINT16_MAX+sizeof(completion)]={2,1,0,0xff,0xff};
struct racing_reader { unsigned read_at,refusals,reoffers; bool single,refused; };
static size_t read_on_refusal(void *ctx,const uint8_t *p,size_t n) {
    struct racing_reader *r=ctx;
    if(r->refused)++r->reoffers;
    size_t accepted=deliver(NULL,p,n);
    r->refused=!accepted;
    if(!accepted) {
        unsigned before=kicks;
        assert(queued(BT_FIONREAD)==BT_TTY_FIFO && r->read_at<sizeof(max_acl));
        ++r->refusals;
        /* For byte input, let the final flush stall. Read when the next
         * UART byte is offered. The trailing event has no such successor. */
        if(r->single && r->read_at+BT_TTY_FIFO<5+UINT16_MAX && r->refusals%2)return 0;
        struct uio u=request(false,output,1);
        assert(!bt_tty_read(0,&u,IO_NDELAY) && u.moved==1 && kicks==before+1);
        assert(output[0]==max_acl[r->read_at]);
        ++r->read_at;
    }
    return accepted;
}
static void test_rx_read_race(void) {
    for(unsigned i=5;i<5+UINT16_MAX;++i)max_acl[i]=(uint8_t)(i*37u+i/17);
    memcpy(max_acl+5+UINT16_MAX,completion,sizeof(completion));
    for(unsigned single=0;single<2;++single) {
        start();
        unsigned used=0,seen=kicks,passes=0;
        struct racing_reader r={.single=single};
        delivery_generation=bt_generation();
        struct qbt_platform ops={.context=&r,.now_ns=ticks,.uart_drained=idle,
            .uart_write=send_one,.clock=clock_vote,.receive=read_on_refusal};
        struct qbt *q=gk_runtime_attach(&ops);
        assert(q);
        while(used<sizeof(max_acl) || kicks!=seen) {
            assert(++passes<=3*sizeof(max_acl));
            r.refused=false;
            if(seen!=kicks) {
                seen=kicks;
                qbt_step(q);
            } else {
                size_t n=single?1:sizeof(max_acl)-used;
                size_t took=qbt_receive(q,max_acl+used,n);
                assert(took<=n && (took || kicks!=seen));
                used+=(unsigned)took;
            }
        }
        struct qbt_stats stats;
        qbt_get_stats(q,&stats);
        assert(stats.rx_bytes==sizeof(max_acl) && stats.delivered_bytes==sizeof(max_acl));
        assert(gk_runtime_idle(q) && !gk_runtime_failed(q) && stats.backpressure==r.refusals);
        assert(r.read_at==sizeof(max_acl)-BT_TTY_FIFO && queued(BT_FIONREAD)==BT_TTY_FIFO);
        struct uio u=request(false,output,BT_TTY_FIFO);
        assert(!bt_tty_read(0,&u,0) && u.moved==BT_TTY_FIFO && !memcmp(output,max_acl+r.read_at,u.moved));
        printf("RX max ACL single=%u bytes=%u one-byte reads=%u immediate retries=%u\n",
               single,used,r.read_at,r.reoffers);
        check("no-retry-after-racing-read",!r.reoffers);
        close_tty();assert(qbt_transport_drained(1));
        gk_runtime_detach(q);
    }
}
static void test_rx_flush(void) {
    for(unsigned i=0;i<2;++i) {
        start();
        struct qbt *q=attach();
        assert(qbt_transport_receive_for(1,input,BT_TTY_FIFO)==BT_TTY_FIFO);
        assert(qbt_receive(q,completion,sizeof(completion))==sizeof(completion));
        assert(!gk_runtime_boundary(q));
        unsigned before=kicks;
        int what=FWRITE;
        assert(!control(BT_TIOCFLUSH,&what) && queued(BT_FIONREAD)==BT_TTY_FIFO && kicks==before);
        what=i?FREAD:0;
        assert(!control(BT_TIOCFLUSH,&what) && !queued(BT_FIONREAD));
        check("flush-full-rx-kick",kicks==before+1);
        before=kicks;
        assert(!control(BT_TIOCFLUSH,&what) && kicks==before);
        qbt_step(q);
        assert(gk_runtime_idle(q) && queued(BT_FIONREAD)==sizeof(completion));
        struct uio u=request(false,output,sizeof(completion));
        assert(!bt_tty_read(0,&u,0) && u.moved==sizeof(completion) && !memcmp(output,completion,u.moved));
        close_tty();assert(!qbt_transport_drained(1));
        gk_runtime_detach(q);

        start();
        assert(qbt_transport_receive_for(1,input,BT_TTY_FIFO-1)==BT_TTY_FIFO-1);
        before=kicks;
        assert(!control(BT_TIOCFLUSH,&what) && !queued(BT_FIONREAD) && kicks==before);
        close_tty();assert(!qbt_transport_drained(1));
    }
}
struct wire_prefix { uint8_t bytes[4]; unsigned used,limit,calls; };
static size_t send_prefix(void *ctx,const uint8_t *p,size_t n) {
    struct wire_prefix *w=ctx;
    ++w->calls;
    if(n>w->limit-w->used)n=w->limit-w->used;
    memcpy(w->bytes+w->used,p,n);
    w->used+=(unsigned)n;
    return n;
}
static void test_tx_fault(void) {
    uint8_t cmd[]={1,1,16,0},fresh[]={1,3,12,0};
    for(unsigned cut=0;cut<sizeof(cmd);++cut) {
        start();
        struct wire_prefix w={.limit=cut};
        struct qbt_platform ops={.context=&w,.now_ns=ticks,.uart_drained=idle,
            .uart_write=send_prefix,.clock=clock_vote,.receive=deliver};
        struct qbt *q=gk_runtime_attach(&ops);
        assert(q);
        delivery_generation=1;
        struct uio u=request(true,cmd,sizeof(cmd));
        assert(!bt_tty_write(0,&u,IO_NDELAY) && u.moved==sizeof(cmd));
        assert(qbt_transport_tx_take_for(1,output,sizeof(cmd))==sizeof(cmd));
        assert(!qbt_transmit(q,output,sizeof(cmd)));
        if(cut)qbt_step(q);
        qbt_step(q); // UART refused the remaining bytes.
        assert(w.used==cut && !memcmp(w.bytes,cmd,cut) && !gk_runtime_boundary(q));
        assert(qbt_deadline(q)>ticks(NULL) && qbt_deadline(q)!=UINT64_MAX);
        unsigned calls=w.calls;
        qbt_fail(q,-EIO);
        lose_power();close_tty();
        assert(!qbt_transport_drained(1) && !bt_tty_open(0,0,0,NULL) && bt_generation()==2);
        w.limit=sizeof(w.bytes);
        qbt_step(q);
        assert(gk_runtime_failed(q) && qbt_deadline(q)==UINT64_MAX && w.calls==calls);
        assert(!qbt_receive(q,completion,sizeof(completion)) && !queued(BT_FIONREAD));
        assert(qbt_transmit(q,fresh,sizeof(fresh))==-ENETDOWN);
        gk_runtime_detach(q);
        w.used=0;
        delivery_generation=2;
        q=gk_runtime_attach(&ops);
        assert(q && gk_runtime_idle(q) && !qbt_transmit(q,fresh,sizeof(fresh)));
        qbt_step(q);
        assert(w.used==sizeof(fresh) && !memcmp(w.bytes,fresh,sizeof(fresh)) && gk_runtime_idle(q));
        gk_runtime_detach(q);
        close_tty();assert(qbt_transport_drained(2));
    }
    puts("PASS UART rejection and fault after 0..3 bytes, clean reattach without replay");
}
static void complete_during_read(const char *name) {
    assert(!strcmp(name,"btread") && !qbt_transport_quiesce());
    const int before=wakes;
    assert(qbt_receive(waiting_link,completion+6,1)==1);
    assert(wakes==before+1 && ready(FREAD) && gk_runtime_idle(waiting_link));
    assert(!qbt_transport_quiesce());
}
static void test_last_reply(void) {
    start();
    waiting_link=attach();
    for(unsigned gen=1;gen<=2;++gen) {
        if(gen==2) {
            assert(!bt_tty_open(0,0,0,NULL) && bt_generation()==gen);
            assert(!qbt_transport_receive_for(1,completion,sizeof(completion)));
            delivery_generation=gen;
        }
        uint8_t cmd[]={1,1,16,0};
        struct uio u=request(true,cmd,sizeof(cmd));
        assert(!bt_tty_write(0,&u,0));
        assert(qbt_transport_tx_take_for(gen,output,sizeof(cmd))==sizeof(cmd));
        assert(!qbt_transmit(waiting_link,output,sizeof(cmd)));
        for(unsigned i=0;i<sizeof(cmd);++i)qbt_step(waiting_link);
        assert(qbt_receive(waiting_link,completion,6)==6 && !gk_runtime_boundary(waiting_link));
        assert(!ready(FREAD));
        wait_hook=complete_during_read;
        wait_error=gen==2?EINTR:0;
        u=request(false,output,sizeof(completion));
        assert(bt_tty_read(0,&u,0)==wait_error && bt_tty.rsel.wakes==(int)gen);
        if(wait_error) {
            // An interrupt can win the sleep return even after notification.
            assert(!u.moved && queued(BT_FIONREAD)==sizeof(completion));
            assert(!bt_tty_read(0,&u,IO_NDELAY));
        }
        assert(u.moved==sizeof(completion) && !memcmp(output,completion,u.moved));
        assert(!queued(BT_FIONREAD) && waits==(int)gen);
        close_tty();
        assert(qbt_transport_drained(gen) && gk_runtime_idle(waiting_link));
    }
    assert(qbt_transport_quiesce() && bt_tty_open(0,0,0,NULL)==EBUSY);
    gk_runtime_detach(waiting_link);
    qbt_transport_power_result(false,0,NULL,115200);
    assert(bt_tty.boot==ENETDOWN && !qbt_transport_active());
    puts("PASS two TTY generations, final reply during blocked read and EINTR, clean shutdown");
}
static void test_h4(void) {
    uint8_t cmd[]={1,1,16,0},event[]={4,14,4,1,1,16,0};
    for(unsigned cut=1;cut<=sizeof(cmd);++cut){
        start();
        struct qbt *q=attach();
        struct uio u=request(true,cmd,cut);
        assert(!bt_tty_write(0,&u,0));
        assert(qbt_transport_tx_take_for(1,output,16)==cut && !qbt_transmit(q,output,cut));
        for(unsigned i=0;i<sizeof(cmd);++i)qbt_step(q);
        close_tty();
        assert(qbt_transport_drained(1) && !gk_runtime_boundary(q));
        gk_runtime_detach(q);
    }
    start();
    struct qbt *q=attach();
    struct uio u=request(true,cmd,sizeof(cmd));
    assert(!bt_tty_write(0,&u,0));
    assert(qbt_transport_tx_take_for(1,output,16)==sizeof(cmd) && !qbt_transmit(q,output,sizeof(cmd)));
    for(unsigned i=0;i<sizeof(cmd);++i)qbt_step(q);
    assert(!gk_runtime_boundary(q) && !ready(FREAD));
    assert(qbt_transport_receive_for(1,input,BT_TTY_FIFO-2)==BT_TTY_FIFO-2);
    assert(bt_tty.rsel.wakes==1 && ready(FREAD));
    assert(qbt_receive(q,event,sizeof(event))==sizeof(event) && !gk_runtime_boundary(q));
    assert(queued(BT_FIONREAD)==BT_TTY_FIFO && qbt_receive(q,event,1)==0);
    unsigned old=kicks;
    u=request(false,output,BT_TTY_FIFO-2);
    assert(!bt_tty_read(0,&u,0) && u.moved==BT_TTY_FIFO-2 && !memcmp(input,output,u.moved));
    assert(kicks>old);qbt_step(q);
    assert(gk_runtime_boundary(q) && queued(BT_FIONREAD)==sizeof(event));
    u=request(false,output,sizeof(event));
    assert(!bt_tty_read(0,&u,0) && u.moved==sizeof(event) && !memcmp(output,event,sizeof(event)));
    struct qbt_stats stats;
    qbt_get_stats(q,&stats);
    assert(stats.tx_bytes==sizeof(cmd) && stats.delivered_bytes==sizeof(event) && stats.backpressure);
    close_tty();assert(qbt_transport_drained(1) && gk_runtime_idle(q));
    gk_runtime_detach(q);
}
static unsigned unarmed_calls;
static int unarmed(void *ctx,bool on,bool from_open) {
    assert(!locked && !ctx && on && !from_open);
    ++unarmed_calls;
    return EBUSY;
}
static void test_registration(void) {
    assert(!bt_tty_make_node() && bt_tty.major<0 && !nodes);
    assert(!bt_tty_make_node() && bt_tty.major==25 && nodes==1);
    assert(bt_tty_make_node() && bt_tty.node==&nodes);
    assert(bt_tty_make_node() && adds==2 && registrations==1 && nodes==2);
    reset();
    bt_ops.power=unarmed;
    check("power-initial",bt_tty_power_on(false)==EBUSY && !unarmed_calls);
    // Retry from the control path if the boot-time node worker was unavailable.
    // no_power() traps if a retry consumes the controller's one power cycle.
    reset();
    bt_tty.major=-1;bt_tty.node=NULL;
    adds=registrations=nodes=0;
    assert(bt_tty_power_on(false)==EAGAIN && adds==1 && !bt_tty.power_pending);
    assert(bt_tty_power_on(false)==EAGAIN && nodes==1 && !bt_tty.power_pending);
    bt_tty.quiescing=true;
    assert(bt_tty_power_on(false)==EBUSY && nodes==1);
    bt_tty.quiescing=false;
    qbt_transport_boot_result(0,NULL,3000000);
    assert(!bt_tty_power_on(false) && bt_tty.node==&nodes);
    assert(!bt_tty_power_on(false) && adds==2 && registrations==1 && nodes==2);
}
/* One accepted board cycle. Hold the requester off the mutex while a
 * retry or a later state transition competes with the first completion. */
static unsigned power_calls;
static int one_start(void *ctx,bool on,bool from_open) {
    assert(!locked && !ctx && on && !from_open);
    return ++power_calls==1?0:EBUSY;
}
static void fail_and_retry(const char *name) {
    assert(!strcmp(name,"btpower") && !locked);
    qbt_transport_power_result(false,EIO,NULL,115200);
    assert(bt_tty_power_on(false)==EBUSY);
}
static void ready_then_down(const char *name) {
    assert(!strcmp(name,"btpower") && !locked);
    qbt_transport_boot_result(0,NULL,3000000);
    assert(!bt_tty_power_on(false) && qbt_transport_quiesce());
    qbt_transport_power_result(false,0,NULL,115200);
}
static void prepare_power(void) {
    reset();
    power_calls=0;
    bt_ops.power=one_start;
    qbt_transport_power_result(false,0,NULL,115200);
}
static void test_power_completion(void) {
    prepare_power();
    wait_hook=fail_and_retry;
    check("power-failure",bt_tty_power_on(false)==EIO && power_calls==1 && waits==1);
    assert(bt_tty_power_on(false)==EBUSY && !bt_tty.power_pending);
    prepare_power();
    wait_hook=ready_then_down;
    check("power-ready",!bt_tty_power_on(false) && bt_tty.boot==ENETDOWN && power_calls==1);
    assert(bt_tty_power_on(false)==EBUSY);
    for(unsigned i=0;i<2;++i) {
        prepare_power();
        wait_error=i?EINTR:EWOULDBLOCK;
        assert(bt_tty_power_on(false)==wait_error && bt_tty.power_pending);
        assert(bt_tty_power_on(false)==EBUSY && power_calls==1);
        qbt_transport_power_result(false,EIO,NULL,115200);
        assert(!bt_tty.power_pending && bt_tty_power_on(false)==EBUSY && power_calls==2);
    }
}
int main(void) {
    test_registration();
    test_power_completion();
    (void)bt_tty_cdevsw;(void)bt_tty_node_thread;(void)bt_tty_boot_sysctl;(void)bt_tty_power_on_sysctl;
    for(unsigned i=0;i<sizeof(input);++i)input[i]=(uint8_t)(i*37u+i/17);
    test_nonblocking();
    test_interrupt_resume();
    test_tx_refill();
    test_close();
    test_fifo_wakes();
    test_rx_backpressure();
    test_rx_read_race();
    test_rx_flush();
    test_tx_fault();
    test_last_reply();
    test_h4();
    assert(!locked);
    printf("checks=%u failures=%u; H4/IBS, FIFO, generations and wait controls complete\n",cases,failures);
    return failures?1:0;
}
