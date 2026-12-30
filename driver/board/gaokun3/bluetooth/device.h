// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <fcntl.h>

// Check each key exactly once. Reject a second, contradictory value
// even when one of the two tokens would enable the requested feature.
static int boot_profile(const char *text) {
    const char *keys[]={"gaokun-bt-power", "gaokun-bt-bootstrap",
        "gaokun-bt-live", "gaokun-bt-core", "bt-transport-override", "gaokun-bt-survey"};
    const unsigned survey=5, required=(1u<<survey)-1;
    unsigned seen=0;
    while (*text) {
        text+=strspn(text," \t");
        const size_t token=strcspn(text," \t");
        if (!token)break;
        for (unsigned i=0;i<sizeof(keys)/sizeof(keys[0]);++i) {
            const size_t len=strlen(keys[i]);
            if (token<len || memcmp(text,keys[i],len) || (token!=len && text[len]!='='))continue;
            if ((seen & (1u<<i)) || token!=len+2 || text[len+1]!=(i==survey?'0':'1'))return 0;
            seen|=1u<<i;
        }
        text+=token;
    }
    return (seen & required)==required;
}
static int valid_node(const struct stat *st) {
    return S_ISCHR(st->st_mode) && !st->st_uid && (st->st_mode&07777)==0600;
}
static int bound(void) {
    char buf[2048]={0};
    size_t n=sizeof(buf);
    if(sysctlbyname("kern.bootargs",buf,&n,NULL,0) || !n || n>sizeof(buf) ||
       buf[n-1] || memchr(buf,0,n-1) || !boot_profile(buf))return 0;
    struct stat ctlNode,ttyNode;
    return !lstat("/dev/gkbtctl",&ctlNode) && valid_node(&ctlNode) &&
           !lstat("/dev/cu.BLTH",&ttyNode) && valid_node(&ttyNode) &&
           ctlNode.st_rdev!=ttyNode.st_rdev;
}
static int state(void) {
    int result=EIO;
    size_t size=sizeof(result);
    if(sysctlbyname("kern.qbt_boot",&result,&size,NULL,0))return EIO;
    return size==sizeof(result)?result:EPROTO;
}

static int check_firmware(void) {
    char firmware[64]={0};
    size_t n=sizeof(firmware);
    if(sysctlbyname("kern.qbt_firmware",firmware,&n,NULL,0))return errno;
    return n==sizeof("WCN6855") && !memcmp(firmware,"WCN6855",n)?0:EPROTO;
}
static int ctl=-1;
static int node(const char *path) {
    int fd=open(path,O_RDWR|O_NOFOLLOW|O_CLOEXEC);
    if(fd<0)return -1;
    struct stat st;
    if(fstat(fd,&st) || !valid_node(&st)){
        close(fd);errno=EPERM;return -1;
    }
    return fd;
}
static int phase(void) {
    unsigned value;
    return ctl<0 || ioctl(ctl,_IOR('Q',4,unsigned),&value)?-1:(int)value;
}
static int open_control(void){
    if(ctl>=0 || !bound() || state()!=ENETDOWN)return EBUSY;
    errno=0; ctl=node("/dev/gkbtctl");
    if(ctl<0)return errno;
    if(phase()!=0 || ioctl(ctl,_IO('Q',8),0) || phase()!=9){
        close(ctl);ctl=-1;return EIO;
    }
    return 0;
}

static int allowed(void) { return geteuid()==0 && bound(); }
static void drop_control(void) {
    if(ctl>=0) {close(ctl);ctl=-1;}
}
static int request_shutdown(void) {
    if(ctl<0)return ENETDOWN;
    return ioctl(ctl,_IO('Q',11),0) ? errno : 0;
}
#include "standby.h"
#include "owner.h"
