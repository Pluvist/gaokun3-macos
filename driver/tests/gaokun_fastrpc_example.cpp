// SPDX-License-Identifier: BSD-2-Clause-Patent
// Offline example only. The fixture emulates a peer in local storage.
#include "GaokunFastRpc.h"

bool codecExample(uint8_t (&page)[4096]) {
    using namespace gkcdsp;
    FastRpc rpc({43, 0x1234, 1});
    uint8_t x = 7, y = 0, reply[12]{};
    const Bytes in{&x, 1};
    const Buffer out{&y, 1};
    if (rpc.begin(101, {2, 1, 1, {1, 1}}, &in, 1, {page, sizeof(page)}) != Status::Ok)
        return false;
    for (unsigned i = 0; i < 8; ++i) reply[i] = rpc.message().data[8 + i];
    page[640] = 9; // fixture output offset for this signature only
    return rpc.finish({reply, sizeof(reply)}, &out, 1).status == Status::Ok && y == 9;
}
