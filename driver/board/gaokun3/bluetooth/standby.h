// SPDX-License-Identifier: BSD-2-Clause-Patent
// Private to the serial BlueTool queue. No peer addresses or payload logs.
#pragma once
// A short write advances the H4 cursor. Never send an already accepted
// prefix twice. Bound both directions with the same nonblocking budget.
static int transfer_exact(int fd, uint8_t *buf, size_t len, int sending, unsigned *budget) {
    size_t done=0;
    while(done<len && *budget) {
        --*budget;
        ssize_t n=sending?write(fd,buf+done,len-done):read(fd,buf+done,len-done);
        if(n>0 && (size_t)n<=len-done){done+=(size_t)n;continue;}
        if(n<0 && errno==EINTR)continue;
        if(n<0 && (errno==EAGAIN || errno==EWOULDBLOCK)){usleep(2000);continue;}
        return EIO;
    }
    return done==len?0:ETIMEDOUT;
}
static int ce_command(int fd, unsigned op, uint8_t *result, size_t bytes) {
    uint8_t cmd[]={1,(uint8_t)op,(uint8_t)(op>>8),0};
    uint8_t evt[32];
    if(op>0xffff || bytes>sizeof(evt)-7 || (bytes && !result))return EINVAL;
    unsigned budget=350;
    int rc=transfer_exact(fd,cmd,sizeof(cmd),1,&budget);
    if(!rc)rc=transfer_exact(fd,evt,7+bytes,0,&budget);
    if(rc)return rc;
    if(evt[0]!=4 || evt[1]!=14 || evt[2]!=4+bytes || !evt[3] ||
       evt[4]!=cmd[1] || evt[5]!=cmd[2] || evt[6])return EPROTO;
    if(bytes)memcpy(result,evt+7,bytes);
    return 0;
}
static int check_line(int fd,int park) {
    int rc=0;
    if(park)rc=ce_command(fd,0x0c03,NULL,0); // Reset to standby.
    uint8_t scan=255,version[8]={0};
    if(!rc)rc=ce_command(fd,0x0c19,&scan,1); // Read Scan Enable.
    if(!rc && scan!=0)rc=EPROTO;
    if(!rc)rc=ce_command(fd,0x1001,version,sizeof version);
    if(!rc && (!version[0] || !version[3] || version[4]!=0x1d || version[5]!=0))rc=EPROTO;
    return rc;
}
static int standby_transition(int park) {
    // Never race the system HCI client. XNU enforces exclusive tty opens.
    int fd=node("/dev/cu.BLTH");
    // No descriptor or HCI command yet. As with a busy tty, fail this
    // request but keep the single control cycle for the next script.
    if(fd<0)return errno==ENOENT?EBUSY:errno;
    int result=fcntl(fd,F_SETFL,O_NONBLOCK)<0?errno:check_line(fd,park);
    if(close(fd)<0 && !result)result=EIO;
    return result;
}
