/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Keep the BSD callbacks and production FIFO in a separate C translation unit. */
#include "xnu_fixture.h"
#undef strlcpy
static size_t copy_label(char *dst,const char *src,size_t capacity) {
    size_t n=strlen(src);
    assert(n<capacity);
    memcpy(dst,src,n+1);
    return n;
}
#define strlcpy copy_label
#include "qbt_tty.c"

void bridge_setup(void) {
    (void)bt_tty_node_thread;(void)bt_tty_boot_sysctl;(void)bt_tty_power_on_sysctl;
    /* Skip the fixture's first synthetic registration and node failures. */
    adds=nodes=1;
}
void bridge_power(void (*run)(const char *),bool ok) {
    assert(!locked && registrations==1 && bt_tty.node && bt_tty.boot==ENETDOWN);
    wait_hook=run;
    assert(!bt_tty_power_on(false));
    assert(!locked && waits==1 && !bt_tty.power_pending && !bt_tty.power_waiter);
    assert(!bt_tty.open && bt_tty.boot==(ok?ENETDOWN:EIO));
    assert(!bt_tty.rx_len && !bt_tty.tx_len);
}
void bridge_open(void) {
    assert(!bt_tty.boot && bt_tty.speed==3000000 && !strcmp(bt_tty.firmware,"WCN6855"));
    assert(!bt_tty_cdevsw.d_open(0,0,0,NULL));
    assert(bt_tty_cdevsw.d_open(0,0,0,NULL)==EBUSY);
}
void bridge_close(void) {
    assert(!bt_tty_cdevsw.d_close(0,0,0,NULL));
}
void bridge_write(uint8_t *data,unsigned n) {
    struct uio u={data,n,0,UINT32_MAX,true};
    assert(!bt_tty_cdevsw.d_write(0,&u,IO_NDELAY) && u.moved==n);
}
unsigned bridge_read(uint8_t *data,unsigned n) {
    struct uio u={data,n,0,UINT32_MAX,false};
    int error=bt_tty_cdevsw.d_read(0,&u,IO_NDELAY);
    assert((error==EAGAIN && !u.moved) || (!error && u.moved));
    return u.moved;
}
