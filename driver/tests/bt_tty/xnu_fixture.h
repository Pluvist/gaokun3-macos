/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Deterministic test doubles for one C translation unit. No kernel ABI claims. */
#pragma once
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef MIN
#define MIN(a,b) ((a)<(b)?(a):(b))
#endif
#define dev_t int
#define caddr_t char *
#define u_long unsigned long
typedef int64_t user_ssize_t;
struct proc { int dummy; };
struct selinfo { int records, wakes; };
struct uio {
    uint8_t *bytes;
    unsigned size, moved, fault_at;
    bool write;
};
enum { FREAD=1,FWRITE=2,IO_NDELAY=4,PZERO=0,PCATCH=8 };
static int locked;
static void (*copy_hook)(void), (*wait_hook)(const char *);
static int wait_error;
static int waits, wakes;
#define LCK_GRP_DECLARE(var,name) int var __unused
#define LCK_MTX_DECLARE(var,grp) int var
static void lck_mtx_lock(int *m) { assert(m && !locked); locked=1; }
static void lck_mtx_unlock(int *m) { assert(m && locked); locked=0; }
static void wakeup(void *chan) { assert(chan && locked); ++wakes; }
static void selrecord(struct proc *p,struct selinfo *s,void *wql) {
    (void)p; (void)wql; assert(locked); ++s->records;
}
static void selwakeup(struct selinfo *s) { assert(locked); ++s->wakes; }
static int msleep(void *chan,int *m,int prio,const char *name,struct timespec *ts) {
    (void)ts;
    assert(chan && m && (prio&PCATCH) && ++waits<=8);
    lck_mtx_unlock(m);
    if(wait_hook)wait_hook(name);
    lck_mtx_lock(m);
    return wait_error;
}
static user_ssize_t uio_resid(struct uio *u) {
    assert(u->moved<=u->size);
    return u->size-u->moved;
}
/* A fault can follow an already completed iovec, changing the residual. */
static int uiomove(const char *buf,int n,struct uio *u) {
    assert(!locked && n>0 && n<=uio_resid(u));
    unsigned part=MIN((unsigned)n,u->fault_at-u->moved);
    if(u->write)memcpy((void *)buf,u->bytes+u->moved,part);
    else memcpy(u->bytes+u->moved,buf,part);
    u->moved+=part;
    if(copy_hook){
        void (*once)(void)=copy_hook;
        copy_hook=NULL;
        once();
    }
    return part<(unsigned)n?EFAULT:0;
}

/* Character-device registration is isolated from the host system.
 * Administrative operations and real thread creation still trap. */
typedef int thread_t,wait_result_t,kern_return_t;
static int forbidden(void){ abort(); }
#define proc_pid(p) ((void)(p),0)
static void quiet_log(const char *fmt,...) { (void)fmt; }
#define printf quiet_log
#define strlcpy(...) ((void)forbidden())
#undef makedev
#define makedev(major,minor) (((major)<<8)|(minor))
enum { DEVFS_CHAR=1, UID_ROOT=0, GID_WHEEL=0 };
static unsigned adds,registrations,nodes;
struct cdevsw;
static int cdevsw_add(int start,const struct cdevsw *ops) {
    assert(locked && start==-24 && ops);
    return ++adds==1 ? -1 : 25;
}
static int cdevsw_setkqueueok(int slot,const struct cdevsw *ops,int shared) {
    assert(locked && slot==25 && ops && !shared);
    ++registrations;
    return 0;
}
static void *devfs_make_node(int dev,int type,unsigned uid,unsigned gid,int mode,const char *name) {
    assert(locked && dev==makedev(25,0) && type==DEVFS_CHAR && uid==UID_ROOT && gid==GID_WHEEL);
    assert(mode==0600 && !strcmp(name,"cu.BLTH"));
    return ++nodes==1 ? NULL : &nodes;
}
#define kernel_thread_start(...) forbidden()
#define thread_deallocate(t) ((void)(t),(void)forbidden())
#define current_thread() forbidden()
#define THREAD_NULL 0
#define KERN_SUCCESS 0
int thread_terminate(thread_t t) { (void)t; return forbidden(); }
#define SYSCTL_HANDLER_ARGS (int oidp,void *arg1,int arg2,struct req *req)
struct req { void *oldptr,*newptr; };
#define SYSCTL_PROC(...)
#define SYSCTL_STRING(...)
#define SYSCTL_OUT(r,v,l) ((void)(r),(void)(v),(void)(l),forbidden())
#define kauth_cred_issuser(...) forbidden()
#define eno_stop NULL
#define eno_reset NULL
#define eno_mmap NULL
#define eno_strat NULL
#define eno_getc NULL
#define eno_putc NULL
struct cdevsw {
    int (*d_open)(int,int,int,struct proc *);
    int (*d_close)(int,int,int,struct proc *);
    int (*d_read)(int,struct uio *,int);
    int (*d_write)(int,struct uio *,int);
    int (*d_ioctl)(int,unsigned long,char *,int,struct proc *);
    int (*d_select)(int,int,void *,struct proc *);
    void *d_stop,*d_reset,*d_ttys,*d_mmap,*d_strategy,*d_reserved_1,*d_reserved_2;
    int d_type;
};
