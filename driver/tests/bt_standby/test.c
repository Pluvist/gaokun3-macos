// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <sys/types.h>
#include <fcntl.h>
#include <unistd.h>
static int starts,status,stage,mode,fdopen_,off,tx,rx,releases,delay,reset,scans,versions;
static uint8_t reply[16];
static int allowed(void){return 1;}
static int check_firmware(void){return 0;}
static int open_control(void){return 0;}
static int power_on(void){starts++;stage=2;status=0;return 0;}
static void drop_control(void){releases++;}
static int phase(void){return stage;}
static int state(void){return status;}
static int request_shutdown(void){off++;return 0;}
static int node(const char *name){
    assert(!strcmp(name,"/dev/cu.BLTH")&&!fdopen_);
    if(mode==1){errno=EBUSY;return -1;}
    fdopen_=1;return 15;
}
static unsigned offset,calls;
static ssize_t put(int fd,const uint8_t *cmd,size_t n){
    static uint8_t partial[4];
    size_t accepted=n;
    ++calls;
    if(mode==2 && n==1){errno=EIO;return -1;}
    if(mode==11){errno=EAGAIN;return -1;}
    if(mode==10) {
        if(calls%4==1){errno=EINTR;return -1;}
        if(calls%4==2){errno=EAGAIN;return -1;}
        assert(n==4-offset);
        accepted=1;
        partial[offset++]=*cmd;
        if(offset!=4)return 1;
        cmd=partial;offset=0;n=4;
    }
    assert(fd==15 && fdopen_ && n==4 && cmd[0]==1 && !cmd[3] && !rx);
    ++tx;
    if(mode==2)return 3;
    reply[0]=4;reply[1]=14;reply[2]=4;reply[3]=1;
    reply[4]=cmd[1];reply[5]=cmd[2];reply[6]=0;
    unsigned op=cmd[1]+256*cmd[2];
    if(op==0x0c03)++reset;
    else if(op==0x0c19){++scans;reply[2]=5;reply[7]=mode==3?1:0;}
    else {
        assert(op==0x1001);++versions;reply[2]=12;
        const uint8_t v[]={12,1,2,12,29,0,116,134};
        memcpy(reply+7,v,sizeof v);
        if(mode==4)reply[11]=0;
    }
    if(mode==5)reply[6]=1;
    if(mode==6)reply[4]^=1;
    if(mode==7)reply[0]=2;
    rx=reply[2]+3;
    return (ssize_t)accepted;
}
static ssize_t get(int fd,uint8_t *buf,size_t len){
    assert(fd==15 && fdopen_ && len);
    if(mode==8 || !rx){errno=EAGAIN;return -1;}
    if(mode==9 && !delay++){errno=EINTR;return -1;}
    *buf=reply[0];memmove(reply,reply+1,--rx);return 1;
}
static int mock_close(int fd){assert(fd==15&&fdopen_);fdopen_=0;return 0;}
#define fcntl(a,b,c) (0)
#define write put
#define read get
#define close mock_close
#define usleep(n) ((void)(n))
#include "../../board/gaokun3/bluetooth/standby.h"
#include "../../board/gaokun3/bluetooth/owner.h"
int main(void){
    assert(!start_cycle()&&!start_cycle()&&starts==1);
    mode=1;
    assert(end_cycle()==EBUSY && !parked && !finished);
    mode=0;
    for(int i=0;i<1000;i++){
        assert(end_cycle()==0 && parked && !fdopen_);
        assert(end_cycle()==0 && reset==i+1);
        mode=1;assert(start_cycle()==EBUSY && parked);
        mode=0;assert(!start_cycle() && !parked && !fdopen_);
        assert(!start_cycle() && scans==2*(i+1) && versions==2*(i+1));
    }
    assert(!releases && !off && starts==1 && tx==5000);
    begin_stop(1);
    assert(stop_tick(2)==EAGAIN && off==1);
    stage=6;status=ENETDOWN;
    assert(stop_tick(3)==0 && releases==1 && start_cycle()==ENETDOWN);
    for(mode=2; mode<=9; ++mode){
        rx=0;delay=0;
        stopping=claimed=finished=parked=quiesced=0;
        assert(!start_cycle());
        int err=end_cycle();
        assert(!fdopen_ && (mode==9 ? (!err && parked) : (err && finished && !claimed)));
        if(mode==8)assert(err==ETIMEDOUT);
    }
    mode=10;
    assert(end_cycle()==0 && parked);
    assert(!start_cycle() && !parked && !offset && !fdopen_);
    assert(ce_command(-1,0x10000,NULL,0)==EINVAL);
    assert(ce_command(-1,0x1001,NULL,8)==EINVAL);
    assert(ce_command(-1,0x1001,reply,26)==EINVAL);
    mode=11;calls=0;
    assert(end_cycle()==ETIMEDOUT && calls==350 && !claimed && finished && !fdopen_);
    for(int in_standby=0;in_standby<=1;++in_standby) {
        mode=0;finished=0;rx=0;
        assert(!start_cycle());
        if(in_standby)assert(!end_cycle());
        stage=7;
        int before=releases;
        assert(end_cycle()==EIO && !parked && !claimed && finished && releases==before+1);
        assert(start_cycle()==ENETDOWN && releases==before+1);
    }
    puts("PASS fragmented H4 writes, busy deadline and failed controller release");
    puts("PASS 1000 cycles, replay, busy, termination, partial write, scan enabled, bad firmware/status/opcode/frame, timeout and EINTR");
}
