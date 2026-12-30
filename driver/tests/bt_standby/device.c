// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compile the production adapter against a simulated devfs and kernel API.
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#define RUN "gaokun-bt-power=1 gaokun-bt-bootstrap=1 gaokun-bt-live=1 gaokun-bt-core=1 bt-transport-override=1"
static const char *args=RUN;
static unsigned stage,closes,opens,fail,stop_calls;
static int boot=ENETDOWN;

static int mock_sysctl(const char *name,void *dst,size_t *len,void *input,size_t in_len) {
    assert(!input && !in_len);
    if(!strcmp(name,"kern.qbt_boot")) {
        assert(*len==sizeof(boot));
        memcpy(dst,&boot,sizeof(boot));
    } else if(!strcmp(name,"kern.qbt_firmware")) {
        assert(*len>=8);
        memcpy(dst,"WCN6855",8);
        *len=fail==5?4:8;
    } else {
        assert(!strcmp(name,"kern.bootargs"));
        assert(*len>strlen(args));
        memcpy(dst,args,strlen(args)+1);
        *len=strlen(args)+1;
        if(fail==6)--*len;
        if(fail==7)*len+=1;
        if(fail==8)*len=0;
        if(fail==9)*len=2049;
    }
    return 0;
}
static int mock_stat(const char *path,struct stat *out) {
    memset(out,0,sizeof(*out));
    out->st_mode=S_IFCHR|0600;
    out->st_rdev=!strcmp(path,"/dev/gkbtctl")?11:12;
    if(fail==1)out->st_uid=501;
    if(fail==2)out->st_mode|=0004;
    if(fail==3)out->st_mode=S_IFLNK|0600;
    if(fail==4)out->st_rdev=11;
    return 0;
}
static int mock_fstat(int fd,struct stat *out) {
    assert(fd==21);
    int result=mock_stat("/dev/gkbtctl",out);
    if(fail==10)out->st_mode=S_IFREG|0600;
    return result;
}
static int mock_open(const char *path,int flags) {
    assert(!strcmp(path,"/dev/gkbtctl") && (flags&O_NOFOLLOW) && (flags&O_CLOEXEC));
    ++opens;
    return 21;
}
static int mock_close(int fd) {assert(fd==21);++closes;return 0;}
static int control(int fd,unsigned long op,unsigned *out) {
    assert(fd==21);
    if(op==_IOR('Q',4,unsigned))*out=stage;
    else if(op==_IO('Q',8)) {assert(stage==0);stage=9;}
    else {assert(op==_IO('Q',11));++stop_calls;stage=5;}
    return 0;
}
static int power_on(void) {assert(stage==9);stage=2;boot=0;return 0;}
#define sysctlbyname mock_sysctl
#define geteuid() (0)
#define lstat mock_stat
#define fstat mock_fstat
#define open mock_open
#define close mock_close
#define ioctl control
#include "../../board/gaokun3/bluetooth/device.h"

int main(void) {
    assert(boot_profile(RUN));
    assert(boot_profile("\t-v  " RUN " gaokun-bt-survey=0\t"));
    const char *invalid[]={"","x" RUN,RUN "0",RUN " gaokun-bt-survey=1",
        RUN " gaokun-bt-live=0",RUN " gaokun-bt-core=1",RUN " gaokun-bt-power",
        RUN " gaokun-bt-bootstrap=10",RUN " gaokun-bt-survey=0 gaokun-bt-survey=0"};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(invalid[0]);++i) {
        args=invalid[i];
        assert(!allowed() && start_cycle()==EPERM && !opens);
    }
    args=RUN;
    for(fail=1;fail<=9;++fail)if(fail!=5)assert(!allowed() && start_cycle()==EPERM && !opens);
    fail=10;
    assert(allowed() && start_cycle()==EPERM && opens==1 && closes==1 && ctl==-1);
    fail=0;
    assert(start_cycle()==0 && start_cycle()==0 && opens==2 && stage==2);
    fail=5;
    assert(end_cycle()==EIO && !claimed && finished && closes==2);
    fail=0;finished=0;stage=0;boot=ENETDOWN;
    assert(!start_cycle() && !stop_calls);
    begin_stop(10);
    assert(stop_tick(20)==EAGAIN && stop_calls==1);
    begin_stop(7500);
    assert(stop_tick(8010)==ETIMEDOUT && closes==3 && !claimed);
    assert(!stop_tick(8011) && opens==closes && start_cycle()==ENETDOWN);
    puts("PASS devfs, boot flags, power, bad firmware and stop deadline");
}
