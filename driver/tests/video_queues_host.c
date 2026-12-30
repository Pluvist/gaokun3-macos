/* SPDX-License-Identifier: GPL-2.0-only */
/* Queue tests adapted from UniXNU/QcomIris tests/hfi_host.c for Gen1. */
#include "IrisQueues.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t *memory;
static struct qcom_iris_queues queues;

static volatile struct qcom_iris_queue_header *header(unsigned q)
{
    return &((volatile struct qcom_iris_queue_table *)memory)->q_hdr[q];
}
static uint8_t *queue(unsigned q) {return memory + sizeof(struct qcom_iris_queue_table) + q * QCOM_IRIS_IFACEQ_QUEUE_SIZE;}

/* The firmware's side: a message written to the message queue at its write index. */
static void firmware_send(const void *message, uint32_t size)
{
    volatile struct qcom_iris_queue_header *h = header(QcomIrisMsgQ);
    uint32_t at = h->write_idx * 4;
    for (uint32_t i = 0; i < size; ++i) queue(QcomIrisMsgQ)[(at + i) % QCOM_IRIS_IFACEQ_QUEUE_SIZE] = ((const uint8_t *)message)[i];
    h->write_idx = ((at + size) % QCOM_IRIS_IFACEQ_QUEUE_SIZE) / 4;
}

int main(void)
{
    memory = aligned_alloc(4096, QCOM_IRIS_QUEUE_BYTES);
    uint32_t sfr[1024];
    queues.base = memory;
    queues.device_addr = 0x30000000;
    memset(memory, 0xa5, QCOM_IRIS_QUEUE_BYTES);
    qcom_iris_queues_init(&queues, sfr);
    const struct qcom_iris_queue_table *t = (const void *)memory;
    assert(t->size == 456 && t->qhdr0_offset == 288 && t->qhdr_size == 56 && t->num_q == 3 && t->num_active_q == 3);
    assert(!strcmp(t->name, "iris-hfi-queues") && sfr[0] == 4096);
    for (unsigned q = 0; q < 3; ++q) {
        assert(t->q_hdr[q].start_addr == 0x30000000 + 456 + q * QCOM_IRIS_IFACEQ_QUEUE_SIZE);
        assert(t->q_hdr[q].q_size == QCOM_IRIS_IFACEQ_QUEUE_SIZE / 4 && t->q_hdr[q].header_type == 0x0101 && t->q_hdr[q].status == 1);
        assert(t->q_hdr[q].rx_req == (q == QcomIrisDbgQ ? 0u : 1u));
    }
    assert(qcom_iris_uc_region_size() == 0x400000);   /* SFR plus 3 MiB of queues, to the next MiB */


    /* iris_hfi_gen1_sys_init: size, HFI_CMD_SYS_INIT, HFI_VIDEO_ARCH_OX. */
    const uint32_t command[] = {12, 0x10001, 1};
    const unsigned words = QCOM_IRIS_IFACEQ_QUEUE_SIZE / 4;
    header(QcomIrisCmdQ)->write_idx = words - 1;
    header(QcomIrisCmdQ)->read_idx = 2;
    assert(qcom_iris_queue_write(&queues, command, sizeof command) == -1);
    header(QcomIrisCmdQ)->read_idx = 3;
    assert(!qcom_iris_queue_write(&queues, command, sizeof command));
    assert(header(QcomIrisCmdQ)->write_idx == 2);
    assert(!memcmp(queue(QcomIrisCmdQ) + 4*(words-1), command, 4));
    assert(!memcmp(queue(QcomIrisCmdQ), command+1, 8));
    uint32_t in[1024] = {0}, reply[] = {16, 0x20001, 0, 0};
    header(QcomIrisMsgQ)->read_idx = header(QcomIrisMsgQ)->write_idx = words - 2;
    firmware_send(reply, sizeof reply);
    assert(qcom_iris_queue_read(&queues, QcomIrisMsgQ, in, sizeof in) == 16);
    assert(!memcmp(in, reply, sizeof reply));
    assert(!qcom_iris_queue_read(&queues, QcomIrisMsgQ, in, sizeof in));
    uint32_t huge[] = {QCOM_IRIS_CORE_PKT_SIZE + 4, 0};
    firmware_send(huge, sizeof huge);
    assert(qcom_iris_queue_read(&queues, QcomIrisMsgQ, in, sizeof in) == -1);
    assert(header(QcomIrisMsgQ)->read_idx == header(QcomIrisMsgQ)->write_idx);
    header(QcomIrisMsgQ)->read_idx = header(QcomIrisMsgQ)->write_idx = 0x40000000u;
    assert(qcom_iris_queue_read(&queues,QcomIrisMsgQ,in,sizeof in) == -1);
    header(QcomIrisCmdQ)->read_idx = 0x40000001u;
    assert(qcom_iris_queue_write(&queues,command,sizeof command) == -1);
    header(QcomIrisMsgQ)->read_idx = header(QcomIrisMsgQ)->write_idx = 0;
    for (unsigned i = 0; i < 2; ++i) {
        reply[0] = i ? 20 : 13;
        firmware_send(reply,sizeof reply);
        assert(qcom_iris_queue_read(&queues,QcomIrisMsgQ,in,sizeof in) == -1);
        assert(header(QcomIrisMsgQ)->read_idx == header(QcomIrisMsgQ)->write_idx);
    }
    puts("PASS Gen1 queues, SFR, wrap, backpressure, malformed sizes and indices");
    free(memory);
    return 0;
}
