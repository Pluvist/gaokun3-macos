// SPDX-License-Identifier: BSD-2-Clause-Patent
// Only synthetic XPC objects, sysctls, devfs and responses. See test_adapter.py.
#include <assert.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { XPC_TYPE_DICTIONARY=1, XPC_TYPE_STRING, DISCONNECTED };
typedef struct object {
    int type, peer, result, manufacturer, firmware, sent, released;
    const char *script;
} *xpc_object_t, *xpc_connection_t;
// Keep each connection at a distinct address, even after a disconnect.
static struct object peers[5], reply;
static int current_peer;
static unsigned replies;
static int xpc_get_type(xpc_object_t obj) { return obj->type; }
static xpc_connection_t xpc_dictionary_get_remote_connection(xpc_object_t obj) {
    assert(obj->peer==current_peer && (unsigned)current_peer<sizeof peers/sizeof peers[0]);
    peers[current_peer].peer=current_peer;
    return &peers[current_peer];
}
#define xpc_connection_get_euid(c) ((void)(c),0)
#define geteuid() 0
static xpc_object_t xpc_dictionary_create_reply(xpc_object_t msg) {
    reply=(struct object){.peer=msg->peer,.result=-1};
    return &reply;
}
static const char *xpc_dictionary_get_string(xpc_object_t obj,const char *key) {
    if(!strcmp(key,"kMsgId"))return "RunBuiltinScript";
    assert(!strcmp(key,"script"));
    return obj->script;
}
static xpc_object_t xpc_dictionary_get_value(xpc_object_t obj,const char *key) {
    if(!strcmp(key,"kMsgArgs"))return obj;
    assert(!strcmp(key,"btaddress"));
    return NULL;
}
static void xpc_dictionary_set_int64(xpc_object_t r,const char *key,int64_t value) {
    if(!strcmp(key,"result"))r->result=(int)value;
    else { assert(!strcmp(key,"manufacturer"));r->manufacturer=(int)value; }
}
static void xpc_dictionary_set_string(xpc_object_t r,const char *key,const char *value) {
    assert(!strcmp(key,"firmware") && !strcmp(value,"WCN6855"));
    ++r->firmware;
}
static void xpc_connection_send_message(xpc_connection_t c,xpc_object_t r) {
    assert(c==&peers[current_peer] && r==&reply && c->peer==r->peer && !r->released);
    ++replies;++r->sent;
}
static void xpc_release(xpc_object_t r) { ++r->released; }

// Host-only stand-ins for the imports removed from device.h.
#define ssize_t ptrdiff_t
#define _IO(group,n) (n)
#define _IOR(group,n,T) (n)
#define S_ISCHR(mode) (((mode)&0170000)==0020000)
enum { O_RDWR=1,O_NOFOLLOW=2,O_CLOEXEC=4,F_SETFL=8,O_NONBLOCK=16,CONTROL=21,TTY=22 };
struct stat { unsigned st_mode, st_uid, st_rdev; };
static unsigned stage;
static int boot=ENETDOWN,starts,drops,tty_open,open_error,fcntl_error,commands;
static int tty_attempts,tty_closes,fail_stat,shutdown_busy,shutdown_requests;
static int control_opens,tty_hidden,short_label;
static int sysctlbyname(const char *key,void *out,size_t *len,void *input,size_t n) {
    assert(!input && !n);
    static const char profile[]="gaokun-bt-power=1 gaokun-bt-bootstrap=1 "
        "gaokun-bt-live=1 gaokun-bt-core=1 bt-transport-override=1";
    const void *src=&boot;
    size_t bytes=sizeof boot;
    if(!strcmp(key,"kern.bootargs")) { src=profile;bytes=sizeof profile; }
    else if(!strcmp(key,"kern.qbt_firmware")) { src="WCN6855";bytes=short_label?7:8; }
    else if(!strcmp(key,"kern.qbt_power_on")) {
        assert(stage==9 && !starts);
        ++starts;stage=2;boot=0;
    } else assert(!strcmp(key,"kern.qbt_boot"));
    assert(*len>=bytes);
    memcpy(out,src,bytes);*len=bytes;
    return 0;
}
static int fstat(int fd,struct stat *st) {
    assert(fd==CONTROL || fd==TTY);
    if(fd==TTY && tty_open && fail_stat){errno=ENOENT;return -1;}
    *st=(struct stat){0020600,0,(unsigned)fd};
    return 0;
}
static int lstat(const char *path,struct stat *st) {
    if(!strcmp(path,"/dev/gkbtctl"))return fstat(CONTROL,st);
    assert(!strcmp(path,"/dev/cu.BLTH"));
    if(tty_hidden || open_error==ENOENT){errno=ENOENT;return -1;}
    return fstat(TTY,st);
}
static int open(const char *path,int flags) {
    assert(flags==(O_RDWR|O_NOFOLLOW|O_CLOEXEC));
    if(!strcmp(path,"/dev/gkbtctl")){++control_opens;return CONTROL;}
    assert(!strcmp(path,"/dev/cu.BLTH") && !tty_open);
    ++tty_attempts;
    if(tty_hidden){errno=ENOENT;return -1;}
    if(open_error){errno=open_error;return -1;}
    tty_open=1;
    return TTY;
}
static int close(int fd) {
    if(fd==CONTROL)++drops;
    else {assert(fd==TTY && tty_open);tty_open=0;++tty_closes;}
    return 0;
}
static int ioctl(int fd,int op,unsigned *out) {
    assert(fd==CONTROL);
    if(op==4)*out=stage;
    else if(op==8){assert(!stage);stage=9;}
    else {
        assert(op==11);++shutdown_requests;
        if(shutdown_busy){errno=EBUSY;return -1;}
        stage=5;
    }
    return 0;
}
static int fcntl(int fd,int op,int flags) {
    assert(fd==TTY && tty_open && op==F_SETFL && flags==O_NONBLOCK);
    if(fcntl_error){errno=fcntl_error;return -1;}
    return 0;
}
static uint8_t event[15];
static size_t pending;
static ssize_t write(int fd,uint8_t *p,size_t n) {
    assert(fd==TTY && tty_open && !pending && n==4 && p[0]==1 && !p[3]);
    ++commands;
    memset(event,0,sizeof event);
    event[0]=4;event[1]=14;event[3]=1;event[4]=p[1];event[5]=p[2];
    unsigned op=p[1]+256*p[2];
    if(op==0x1001){event[7]=12;event[10]=12;event[11]=29;pending=15;}
    else {assert(op==0x0c03 || op==0x0c19);pending=op==0x0c03?7:8;}
    event[2]=(uint8_t)(pending-3);
    return 4;
}
static ssize_t read(int fd,uint8_t *p,size_t n) {
    assert(fd==TTY && tty_open && n==pending);
    memcpy(p,event,n);pending=0;
    return (ssize_t)n;
}
#define usleep(n) ((void)(n))
#include "adapter.inc"

static void request(const char *script,int error) {
    struct object msg={.type=XPC_TYPE_DICTIONARY,.peer=current_peer,.script=script};
    unsigned previous=replies;
    handle(&msg);
    if(replies!=previous+1 || reply.peer!=msg.peer) {
        fprintf(stderr,"FAIL %s requires one new reply to the current peer\n",script);
        exit(1);
    }
    assert(reply.sent==1 && reply.released==1 && reply.result==error);
    assert(reply.firmware==!error && reply.manufacturer==(error?0:29));
    assert(!tty_open && !pending);
}
static void reconnect(void) {
    struct object event_msg={.type=DISCONNECTED};
    unsigned sent=replies;
    handle(&event_msg);
    assert(replies==sent);
    ++current_peer;
}

// Two live peers share the same serial queue. Only the parked wake needs
// a TTY. After it succeeds every replay must still check readiness.
static int active_handoff(void) {
    request("deepsleep",0);
    assert(parked && commands==3 && tty_attempts==1 && tty_closes==1);
    tty_hidden=1;
    current_peer=2;
    request("boot",1);
    request("deepsleep",0);
    assert(claimed && parked && !finished && !drops && commands==3 && tty_attempts==2);
    tty_hidden=0;
    current_peer=1;
    request("init",0);
    assert(!parked && commands==5 && tty_attempts==3 && tty_closes==2);
    tty_hidden=1;
    assert(!allowed());
    for(int i=0;i<256;++i) {
        current_peer=1+(i&1);
        request((i&2)?"boot":"init",0);
        assert(claimed && !parked && !finished && ctl==CONTROL && !drops);
        assert(tty_attempts==3 && tty_closes==2 && commands==5);
    }
    short_label=1;
    request("init",1);
    assert(!claimed && !parked && finished && ctl==-1 && drops==1);
    current_peer=1;
    request("boot",1);
    assert(tty_attempts==3 && tty_closes==2 && commands==5 && !shutdown_requests);
    assert(control_opens==1 && starts==1 && drops==1);
    puts("PASS active-handoff: two peers, 256 replays after wake, short label ends cycle");
    return 0;
}

// The system client can keep a descriptor while a new lookup fails.
// Sample the same preflight as --check separately from the script reply.
static int active_replay(const char *scenario) {
    tty_hidden=1;
    assert(!allowed());
    reconnect();
    request("init",0);
    tty_hidden=0;
    open_error=EBUSY;
    assert(allowed());
    request("init",0);
    tty_hidden=1;
    assert(!allowed());
    reconnect();
    request("init",0);
    request("boot",0);
    assert(claimed && !parked && !finished && ctl==CONTROL && !drops);
    assert(control_opens==1 && starts==1 && !tty_attempts && !tty_closes && !commands);
    printf("active: preflight=%d result=%d owner=%d starts=%d tty_attempts=%d commands=%d\n",
           allowed(),reply.result,claimed,starts,tty_attempts,commands);
    if(!strcmp(scenario,"active-offline")) {
        boot=ENETDOWN;
        request("init",1);
        assert(!claimed && finished && ctl==-1 && drops==1);
        request("boot",1);
        assert(!tty_attempts && !commands && !shutdown_requests);
    } else {
        if(!strcmp(scenario,"active-replay")) {
            request("deepsleep",1); // No path.
            assert(!parked && claimed && !finished && !drops && tty_attempts==1);
            tty_hidden=0;
            assert(allowed());
            request("deepsleep",1); // Path visible, system client still owns it.
            assert(!parked && claimed && !finished && !drops && tty_attempts==2);
            request("boot",0);
            assert(tty_attempts==2 && !tty_closes && !commands);
            open_error=0;
            request("deepsleep",0);
            assert(parked && commands==3 && tty_attempts==3 && tty_closes==1);
            request("init",0);
            assert(!parked && commands==5 && tty_attempts==4 && tty_closes==2);
            begin_stop(100);
        } else {
            assert(!strcmp(scenario,"active-stop"));
            shutdown_busy=1;
            begin_stop(100);
            assert(stop_tick(101)==EAGAIN && claimed && !drops);
            reconnect();
            request("init",1);
            request("deepsleep",1);
            assert(!tty_attempts && !commands && shutdown_requests==1);
            shutdown_busy=0;
            open_error=0;
        }
        assert(stop_tick(151)==EAGAIN && stage==5 && !drops);
        stage=6;boot=ENETDOWN;
        assert(!stop_tick(201) && !stop_tick(251));
        assert(!claimed && finished && ctl==-1 && drops==1);
    }
    assert(control_opens==1 && starts==1 && drops==1);
    printf("PASS %s: shutdown_requests=%d drops=%d commands=%d\n",
           scenario,shutdown_requests,drops,commands);
    return 0;
}

// Lose the node after parking, then lose controller readiness, encounter a
// descriptor validation error, or receive TERM while the node is still gone.
static int interrupted_wake(const char *scenario) {
    request("deepsleep",0);
    assert(parked && commands==3 && tty_attempts==1 && tty_closes==1);
    open_error=ENOENT;
    request("init",1);
    if(!claimed || !parked || finished || drops) {
        printf("FAIL %s lost owner before interruption\n",scenario);
        return 1;
    }
    assert(ctl==CONTROL && tty_attempts==2 && tty_closes==1 && commands==3);
    reconnect();
    if(!strcmp(scenario,"stop-missing")) {
        shutdown_busy=1;
        begin_stop(1000);
        for(unsigned i=0;i<160;++i) {
            uint64_t now=1000+50*i;
            if(i==159)begin_stop(now);
            assert(stop_tick(now)==EAGAIN && claimed && !drops);
        }
        request("init",1);
        request("deepsleep",1);
        assert(parked && !finished && shutdown_requests==160 && deadline_ms==9000);
        assert(stop_tick(9000)==ETIMEDOUT && !stop_tick(9001));
        assert(shutdown_requests==160 && tty_attempts==2 && tty_closes==1);
    } else if(!strcmp(scenario,"lost-ready")) {
        boot=ENETDOWN;
        request("boot",1);
        assert(tty_attempts==2 && tty_closes==1);
    } else {
        assert(!strcmp(scenario,"bad-descriptor"));
        open_error=0;fail_stat=1;
        request("init",1);
        assert(tty_attempts==3 && tty_closes==2);
    }
    assert(!claimed && !parked && finished && drops==1 && ctl==-1);
    request("init",1);
    assert(commands==3 && starts==1 && drops==1);
    puts("PASS interrupted wake closes once, without HCI replay or restart");
    return 0;
}
int main(int argc,char **argv) {
    assert(argc==2);
    open_error=ENOENT;
    request("boot",1);
    assert(!claimed && !finished && !starts && !drops);
    open_error=0;
    request("boot",0);
    reconnect();
    request("init",0);
    assert(claimed && !parked && starts==1 && !commands);
    if(!strcmp(argv[1],"active-handoff"))return active_handoff();
    if(!strncmp(argv[1],"active-",7))return active_replay(argv[1]);
    if(!strcmp(argv[1],"stop-missing") || !strcmp(argv[1],"lost-ready") ||
       !strcmp(argv[1],"bad-descriptor"))return interrupted_wake(argv[1]);
    int wake=!strcmp(argv[1],"wake");
    if(wake)request("deepsleep",0);
    int before=commands;
    const char *script=wake?"init":"deepsleep";
    if(!strcmp(argv[1],"bad-phase"))stage=7;
    else if(!strcmp(argv[1],"denied"))open_error=EPERM;
    else if(!strcmp(argv[1],"post-open"))fcntl_error=ENOENT;
    else {
        assert(wake || !strcmp(argv[1],"park"));
        open_error=EBUSY;
        request(script,1);
        assert(claimed && parked==wake && !finished && !drops && commands==before);
        open_error=ENOENT;
        request(script,1);
        if(finished || !claimed || drops) {
            printf("FAIL %s after missing tty: claimed=%d finished=%d drops=%d\n",
                   argv[1],claimed,finished,drops);
            return 1;
        }
        reconnect();
        request(script,1);
        assert(claimed && parked==wake && !finished && !drops && commands==before);
        assert(tty_attempts==wake+3 && tty_closes==wake);
        open_error=0;
        request(script,0);
        assert(parked==!wake && commands==before+(wake?2:3));
        if(!wake)request("boot",0);
        reconnect();
        request("init",0);
        assert(!parked && claimed && !finished && starts==1 && commands==5);
        assert(tty_attempts==5 && tty_closes==2);
        begin_stop(20);
        assert(stop_tick(21)==EAGAIN && stage==5);
        stage=6;boot=ENETDOWN;
        assert(!stop_tick(22) && drops==1 && finished && !claimed);
        request("boot",1);
        puts("PASS busy/missing tty, reconnect, retry, single startup and shutdown");
        return 0;
    }
    request(script,1);
    assert(finished && !claimed && drops==1 && commands==before);
    assert(tty_attempts==!!strcmp(argv[1],"bad-phase"));
    assert(tty_closes==!strcmp(argv[1],"post-open"));
    request("boot",1);
    assert(starts==1 && drops==1);
    puts("PASS terminal error closes owner exactly once");
    return 0;
}
