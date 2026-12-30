// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunBtQca.h: SC8280XP WCN6855 Bluetooth QUPv3 GENI UART2 + QCA EDL +
// HCI H4 / IBS (In-Band Sleep) + HIDP keyboard/mouse demux core.
//
// Grounded in same-board gaokun3-linux:
//   - sc8280xp.dtsi: uart2: serial@988000 (size 0x4000, GIC SPI 603 -> INTID 635)
//   - sc8280xp-huawei-gaokun3.dts: wcn6855-pmu bt-enable-gpios = <&tlmm 133>,
//     wlan-enable-gpios = <&tlmm 134>, swctrl-gpios = <&tlmm 132>
//   - drivers/bluetooth/btqca.h + hci_qca.c:
//     EDL_PATCH_CMD_OPCODE=0xFC00, EDL_PATCH_VER_REQ_CMD=0x19,
//     EDL_PATCH_TLV_REQ_CMD=0x1E, MAX_SIZE_PER_TLV_SEGMENT=243,
//     HCI_IBS_SLEEP_IND=0xFE, HCI_IBS_WAKE_IND=0xFD, HCI_IBS_WAKE_ACK=0xFC.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "GaokunBtHci.h"

namespace gaokun::bt {

// ---------------------------------------------------------------------------
// Verified SC8280XP Gaokun3 Bluetooth Hardware Constants
// ---------------------------------------------------------------------------
constexpr uint32_t kBtUart2Base      = 0x00988000U;
constexpr uint32_t kBtUart2Size      = 0x00004000U;
constexpr uint32_t kBtUart2GicIntId  = 603U + 32U; // 635
constexpr uint32_t kBtEnableGpio     = 133U;       // TLMM GPIO 133 (active high)
constexpr uint32_t kWlanEnableGpio   = 134U;       // TLMM GPIO 134 (do not toggle from BT!)
constexpr uint32_t kSwCtrlGpio       = 132U;       // TLMM GPIO 132

constexpr uint32_t kInitBaudRate     = 115200U;
constexpr uint32_t kOperBaudRate     = 3000000U;
constexpr uint8_t  kQcaBaud115200    = 0U;
constexpr uint8_t  kQcaBaud3000000   = 14U;
constexpr uint8_t  kQcaBaud3200000   = 17U;

// HCI H4 Packet Indicators
constexpr uint8_t kH4Command         = GK_BT_H4_COMMAND;
constexpr uint8_t kH4AclData         = GK_BT_H4_ACL;
constexpr uint8_t kH4ScoData         = GK_BT_H4_SCO;
constexpr uint8_t kH4Event           = GK_BT_H4_EVENT;

// Qualcomm HCI In-Band Sleep (IBS) single-byte control tokens
constexpr uint8_t kIbsWakeAck        = 0xFCU;
constexpr uint8_t kIbsWakeInd        = 0xFDU;
constexpr uint8_t kIbsSleepInd       = 0xFEU;

// Standard & QCA Vendor HCI Opcodes
constexpr uint16_t kHciOpReset          = 0x0C03U;
constexpr uint16_t kHciOpReadBdAddr     = 0x1009U;
constexpr uint16_t kEdlPatchCmdOpcode   = 0xFC00U;
constexpr uint16_t kEdlSetBaudOpcode    = 0xFC48U;

// QCA EDL Subcommands & Events
constexpr uint8_t kEdlPatchVerReqCmd    = 0x19U;
constexpr uint8_t kEdlPatchTlvReqCmd    = 0x1EU;
constexpr uint8_t kEdlGetBuildInfoCmd   = 0x20U;
constexpr uint8_t kEdlVendorEventCode   = 0xFFU;
constexpr uint8_t kEdlCmdCompleteEvt    = 0x0EU;
constexpr uint8_t kHciHardwareErrorEvt  = 0x10U;
constexpr uint8_t kEdlPatchVerResEvt    = 0x19U;
constexpr uint8_t kEdlTlvDnldResEvt     = 0x04U;
constexpr uint8_t kEdlSetBaudRspEvt     = 0x92U;

constexpr size_t  kMaxTlvSegmentBytes   = 243U;

// Bluetooth HIDP (HID Profile over L2CAP) constants for keyboard/mouse coexistence
constexpr uint16_t kHidpPsmControl      = 0x0011U;
constexpr uint16_t kHidpPsmInterrupt    = 0x0013U;
constexpr uint8_t  kHidpDataInput       = 0xA1U; // DATA | INPUT

// ---------------------------------------------------------------------------
// QCA IBS (In-Band Sleep) State Machine
// ---------------------------------------------------------------------------
enum class IbsState : uint8_t {
    Asleep = 0,
    Waking,
    Awake,
};

struct IbsController {
    IbsState txState = IbsState::Awake;
    IbsState rxState = IbsState::Awake;
    uint32_t wakeIndsSent = 0;
    uint32_t wakeAcksRecv = 0;
    uint32_t sleepIndsRecv = 0;

    // Handle a single incoming IBS byte; returns optional reply byte (0 = none).
    uint8_t onRxByte(uint8_t b) {
        if (b == kIbsSleepInd) {
            rxState = IbsState::Asleep;
            ++sleepIndsRecv;
            return 0U;
        }
        if (b == kIbsWakeInd) {
            rxState = IbsState::Awake;
            return kIbsWakeAck;
        }
        if (b == kIbsWakeAck) {
            if (txState == IbsState::Waking) {
                txState = IbsState::Awake;
                ++wakeAcksRecv;
            }
            return 0U;
        }
        return 0U;
    }

    // Request TX wake-up if currently asleep; returns kIbsWakeInd if caller must emit it.
    uint8_t prepareTx() {
        if (txState == IbsState::Asleep) {
            txState = IbsState::Waking;
            ++wakeIndsSent;
            return kIbsWakeInd;
        }
        return 0U;
    }

    uint8_t enterTxSleep() {
        if (txState == IbsState::Awake) {
            txState = IbsState::Asleep;
            return kIbsSleepInd;
        }
        return 0U;
    }
};

// ---------------------------------------------------------------------------
// QCA WCN6855 Version Info & Boot / Firmware State Machine
// ---------------------------------------------------------------------------
struct QcaSocVersion {
    uint32_t productId = 0;
    uint16_t patchVer = 0;
    uint16_t romVer = 0;
    uint32_t socId = 0;
};

// Three H4 Command Complete events in request order, with no padding.
struct LocalEvents { uint8_t data[15 + 15 + 14]{}; };
struct LocalInfo {
    uint16_t opcode = 0, revision = 0, manufacturer = 0, aclBytes = 0, aclPackets = 0;
    uint8_t hci = 0, lmp = 0, status = 0xff, completed = 0;
    bool le = false, classic = false;
};

enum class BtStatus : int {
    Ok = 0,
    InvalidArg = -1,
    UartError = -2,
    BadResponse = -3,
    BaudSwitchFailed = -4,
    FirmwareRejected = -5,
    ResetFailed = -6,
};

// Single-owner, synchronous bootstrap only. Hand off to the OS after bootstrap.
// After a partial command or lost framing, reinitialize the transport and
// construct a fresh driver. Retrying a failed IBS wake alone is safe.
// UartTransport concept:
//   bool setBaud(uint32_t baud); // transport owns flow control and settling
//   Board callback overload uses changeRate(cmd, len, pauseMs) and pendingRx().
//   bool writeBytes(const uint8_t *data, size_t len);
//   bool readBytes(uint8_t *out, size_t len);
template <typename UartTransport>
class Wcn6855BtDriver {
public:
    explicit Wcn6855BtDriver(UartTransport &uart) : uart_(uart) {}

    BtStatus probeSocVersion(QcaSocVersion &out) {
        out = {};
        const uint8_t cmd[5] = {
            kH4Command,
            uint8_t(kEdlPatchCmdOpcode & 0xffU),
            uint8_t(kEdlPatchCmdOpcode >> 8),
            1U,
            kEdlPatchVerReqCmd,
        };
        if (!sendH4(cmd, sizeof(cmd))) return BtStatus::UartError;

        // gaokun3-linux fc0dc32e1 btqca.c:qca_read_soc_version and
        // QcaBluetooth 2e10ce0cb32 qbt_core.c:qbt_command. WCN6855 returns
        // Command Complete, with a three-byte EDL prefix after ncmd/opcode.
        uint8_t body[3 + 12]{};
        const auto rc = readComplete(kEdlPatchCmdOpcode, body, BtStatus::BadResponse);
        if (rc != BtStatus::Ok) return rc;
        if (body[1] != kEdlPatchVerResEvt) return BtStatus::BadResponse;
        QcaSocVersion version{};
        memcpy(&version.productId, body + 3U, 4U);
        memcpy(&version.patchVer,  body + 7U, 2U);
        memcpy(&version.romVer,    body + 9U, 2U);
        memcpy(&version.socId,     body + 11U, 4U);
        if (!version.romVer || !version.socId) return BtStatus::BadResponse;
        out = version;
        return BtStatus::Ok;
    }

    BtStatus setOperatingBaud(uint32_t targetBaud, uint8_t qcaBaudCode) {
        if (!((targetBaud == kInitBaudRate && qcaBaudCode == kQcaBaud115200) ||
              (targetBaud == 3000000U && qcaBaudCode == kQcaBaud3000000) ||
              (targetBaud == 3200000U && qcaBaudCode == kQcaBaud3200000))) {
            return BtStatus::InvalidArg;
        }
        const uint8_t cmd[5] = {
            kH4Command,
            uint8_t(kEdlSetBaudOpcode & 0xffU),
            uint8_t(kEdlSetBaudOpcode >> 8),
            1U,
            qcaBaudCode,
        };
        if (!sendH4(cmd, sizeof(cmd))) return BtStatus::UartError;
        if (!uart_.setBaud(targetBaud)) {
            streamFailed_ = true;
            return BtStatus::BaudSwitchFailed;
        }
        // Linux hci_qca.c:qca_set_speed does not wait for a vendor byte on
        // WCN6855. A framed FC48 completion may arrive at the new speed.
        // Success here means the host switched. Verify with the next command.
        baudReplyPending_ = BaudReply::Standard;
        return BtStatus::Ok;
    }

    // The board transport sends FC48 under flow control and changes clocks.
    // The caller must recheck the full ROM identity before sending any TLV.
    BtStatus setOperatingBaud(void (*pauseMs)(unsigned), unsigned &event) {
        event = 0;
        if (!pauseMs) return BtStatus::BaudSwitchFailed;
        const uint8_t cmd[] = {kH4Command, uint8_t(kEdlSetBaudOpcode),
                               uint8_t(kEdlSetBaudOpcode >> 8), 1, kQcaBaud3000000};
        if (!prepareH4(cmd, sizeof(cmd))) return BtStatus::UartError;
        if (!uart_.changeRate(cmd, sizeof(cmd), pauseMs)) {
            streamFailed_ = true;
            return BtStatus::BaudSwitchFailed;
        }
        // Consume the first readiness indication, even if it is transient.
        for (unsigned elapsed = 0; !uart_.pendingRx(); ++elapsed) {
            if (elapsed == 100) {
                baudReplyPending_ = BaudReply::Board;
                return BtStatus::Ok;
            }
            pauseMs(1);
        }
        uint8_t reply[GK_BT_H4_MAX_EVENT] = {kH4Event};
        const bool complete = readEvent(reply);
        event = unsigned(reply[1]) << 8 | reply[2];
        if (complete && reply[1] == kEdlCmdCompleteEvt && reply[2] == 4)
            event = unsigned(reply[3]) << 24 | unsigned(reply[4]) << 16 | unsigned(reply[5]) << 8 | reply[6];
        if (!complete || !boardBaudReply(reply)) {
            streamFailed_ = true;
            return BtStatus::BadResponse;
        }
        return BtStatus::Ok;
    }

    // Download a QCA TLV firmware or NVM image in <= 243-byte EDL segments.
    BtStatus downloadTlvImage(const uint8_t *image, size_t imageBytes, uint32_t &outSegments) {
        return downloadTlvImage(image, imageBytes, outSegments, nullptr);
    }

    BtStatus downloadTlvImage(const uint8_t *image, size_t imageBytes, uint32_t &outSegments,
                              void (*pauseMs)(unsigned), size_t baudOffset = 0) {
        outSegments = 0U;
        // Linux btqca.c:qca_tlv_check_data, qca_tlv_send_segment. Only a
        // patch has a download mode. NVM (including type 4 containers)
        // expects a completion for each segment.
        if (!image || imageBytes <= 4U) return BtStatus::InvalidArg;
        const auto payloadSize = [](const uint8_t *tlv) -> size_t {
            return tlv[1] | (size_t(tlv[2]) << 8) | (size_t(tlv[3]) << 16);
        };
        const size_t payload = payloadSize(image);
        if (payload != imageBytes - 4U) return BtStatus::InvalidArg;
        bool lastOnly = false;
        if (image[0] == 1U) {
            if (payload < 24U || image[14] > 3U) return BtStatus::InvalidArg;
            lastOnly = image[14] == 1U || image[14] == 3U;
        } else if (image[0] == 4U) {
            // A multi-set NVM starts with a nested type-2 tag set. Bound
            // that first set as in qca_tlv_check_data; later sets are opaque.
            if (payload < 4U || image[4] != 2U || payloadSize(image + 4) > payload - 4U)
                return BtStatus::InvalidArg;
        } else if (image[0] != 2U) {
            return BtStatus::InvalidArg;
        }
        // The board trial supports only patch modes 0/3 and plain type-2
        // NVM. Its baudIndex() validates the tag before passing the offset.
        if (pauseMs && (image[0] == 4U || (image[0] == 1U && image[14] != 0U && image[14] != 3U)))
            return BtStatus::InvalidArg;
        if (baudOffset && (image[0] != 2U || baudOffset < 4U || baudOffset >= imageBytes ||
                           image[baudOffset] != kQcaBaud115200)) return BtStatus::InvalidArg;

        size_t offset = 0U;
        uint8_t pkt[4U + 2U + kMaxTlvSegmentBytes]{};
        while (offset < imageBytes) {
            const size_t rem = imageBytes - offset;
            const size_t seg = rem > kMaxTlvSegmentBytes ? kMaxTlvSegmentBytes : rem;
            pkt[0] = kH4Command;
            pkt[1] = uint8_t(kEdlPatchCmdOpcode & 0xffU);
            pkt[2] = uint8_t(kEdlPatchCmdOpcode >> 8);
            pkt[3] = uint8_t(seg + 2U);
            pkt[4] = kEdlPatchTlvReqCmd;
            pkt[5] = uint8_t(seg);
            memcpy(pkt + 6U, image + offset, seg);
            if (baudOffset && baudOffset >= offset && baudOffset - offset < seg)
                pkt[6U + (baudOffset - offset)] = kQcaBaud3000000;

            if (!sendH4(pkt, 6U + seg)) return BtStatus::UartError;

            // WCN6855 returns FC00 Command Complete with status and 0x1e.
            // Even an exact multiple of 243 bytes needs its final reply.
            if (!lastOnly || seg == rem) {
                uint8_t result[2]{};
                const auto rc = readComplete(kEdlPatchCmdOpcode, result, BtStatus::FirmwareRejected);
                if (rc != BtStatus::Ok) return rc;
                if (result[1] != kEdlPatchTlvReqCmd) return BtStatus::FirmwareRejected;
            }
            offset += seg;
            ++outSegments;
            if (pauseMs && outSegments % 4U == 0U) pauseMs(1);
        }
        return BtStatus::Ok;
    }

    BtStatus inspectLocal(LocalInfo &out, LocalEvents *events = nullptr) {
        out = {};
        if (events) *events = {};
        while (out.completed < 3) {
            const auto rc = inspectNext(out, events);
            if (rc != BtStatus::Ok) return rc;
        }
        return BtStatus::Ok;
    }

    // Read Local Version, Read Local Supported Features, Read Buffer Size.
    BtStatus inspectNext(LocalInfo &out, LocalEvents *events) {
        constexpr uint16_t ops[] = {0x1001, 0x1003, 0x1005};
        if (out.completed >= 3) return BtStatus::BadResponse;
        out.opcode = ops[out.completed];
        out.status = 0xff;
        const uint8_t cmd[] = {kH4Command, uint8_t(out.opcode), uint8_t(out.opcode >> 8), 0};
        if (!sendH4(cmd, sizeof(cmd))) return BtStatus::UartError;
        uint8_t event[GK_BT_H4_MAX_EVENT] = {kH4Event};
        const auto rc = readResponse(event, BtStatus::BadResponse);
        if (rc != BtStatus::Ok) return rc;
        const size_t n = 3U + event[2];
        const size_t expected = out.completed == 2 ? 14U : 15U;
        // A status-only failure still identifies the rejected command.
        const auto *result = gk_bt_hci_complete(event, n, out.opcode, n == 7 ? 1 : expected - 6);
        if (!result) return BtStatus::BadResponse;
        out.status = result[0];
        if (out.status || !event[3] || n != expected) return BtStatus::BadResponse;
        const auto *p = result + 1;
        const auto word = [](const uint8_t *b) { return uint16_t(b[0] | (uint16_t(b[1]) << 8)); };
        if (out.completed == 0) {
            out.hci = p[0];
            out.revision = word(p + 1);
            out.lmp = p[3];
            out.manufacturer = word(p + 4);
        } else if (out.completed == 1) {
            out.classic = !(p[4] & 0x20U);
            out.le = (p[4] & 0x40U) != 0;
        } else {
            out.aclBytes = word(p);
            out.aclPackets = word(p + 3);
        }
        if (events) memcpy(events->data + 15U * out.completed, event, n);
        ++out.completed;
        if (out.completed == 3 && out.classic && (!out.aclBytes || !out.aclPackets))
            return BtStatus::BadResponse;
        return BtStatus::Ok;
    }

    BtStatus hciReset() {
        const uint8_t cmd[4] = {
            kH4Command,
            uint8_t(kHciOpReset & 0xffU),
            uint8_t(kHciOpReset >> 8),
            0U,
        };
        if (!sendH4(cmd, sizeof(cmd))) return BtStatus::UartError;

        uint8_t result[1]{};
        return readComplete(kHciOpReset, result, BtStatus::ResetFailed);
    }

    // Parse an incoming HCI ACL packet carrying an L2CAP HIDP Input report
    // (for Bluetooth keyboard/mouse coexistence).
    static bool extractHidpInputReport(const uint8_t *aclPkt, size_t aclLen,
                                       uint16_t expectedInterruptCid,
                                       const uint8_t *&outReport, size_t &outReportLen) {
        outReport = nullptr;
        outReportLen = 0U;
        // H4(1) + ACL hdr(4) + L2CAP hdr(4) + HIDP hdr(1) = 10 bytes minimum
        if (!aclPkt || aclLen < 10U || aclPkt[0] != kH4AclData) return false;
        // Never interpret a continuation or broadcast as a fresh L2CAP PDU.
        if ((aclPkt[2] & 0xd0U) || gk_bt_h4_frame_size(aclPkt, aclLen) != aclLen) return false;

        const uint16_t l2Len = uint16_t(aclPkt[5]) | (uint16_t(aclPkt[6]) << 8);
        const uint16_t l2Cid = uint16_t(aclPkt[7]) | (uint16_t(aclPkt[8]) << 8);
        if (l2Cid != expectedInterruptCid || l2Len < 2U || 9U + l2Len != aclLen) {
            return false;
        }
        if (aclPkt[9] != kHidpDataInput) return false;

        outReport = aclPkt + 10U;
        outReportLen = l2Len - 1U;
        return true;
    }

    IbsController &ibs() { return ibs_; }

private:
    bool prepareH4(const uint8_t *data, size_t len) {
        if (streamFailed_ || gk_bt_h4_frame_size(data, len) != len) return false;
        const uint8_t wake = ibs_.prepareTx();
        if ((wake && !uart_.writeBytes(&wake, 1U)) ||
            (ibs_.txState == IbsState::Waking && !readUntil(kIbsWakeAck))) {
            // A failed wake must never let the next call transmit while
            // Waking. A subsequent request can issue another WAKE_IND.
            ibs_.txState = IbsState::Asleep;
            return false;
        }
        return true;
    }

    bool sendH4(const uint8_t *data, size_t len) {
        if (!prepareH4(data, len)) return false;
        if (!uart_.writeBytes(data, len)) streamFailed_ = true;
        return !streamFailed_;
    }

    // At a packet boundary the peer may wake at the same time as the host.
    // Answer its request independently of our own pending TX wake.
    bool readUntil(uint8_t expected) {
        for (unsigned guard = 0; guard < 16U; ++guard) {
            uint8_t b = 0U;
            if (!uart_.readBytes(&b, 1U)) return false;
            if (b == kIbsSleepInd || b == kIbsWakeInd || b == kIbsWakeAck) {
                const uint8_t reply = ibs_.onRxByte(b);
                if (reply != 0U && !uart_.writeBytes(&reply, 1U)) return false;
            } else if (b != expected) {
                streamFailed_ = true;
                return false;
            }
            if (b == expected) return true;
        }
        return false;
    }

    // Finish the entire event before inspecting it. A short UART transfer
    // leaves framing unknown until the transport is reset.
    bool readEvent(uint8_t (&event)[GK_BT_H4_MAX_EVENT]) {
        if (!readUntil(kH4Event) || !uart_.readBytes(event + 1, 2) ||
            (event[2] && !uart_.readBytes(event + 3, event[2]))) {
            streamFailed_ = true;
            return false;
        }
        return true;
    }

    // Only the board trial verifies the ROM immediately afterwards. Its FC48
    // response byte may be 0 or 1. Keep standard setBaud status checks strict.
    static bool boardBaudReply(const uint8_t *e) {
        if (e[1] == kEdlVendorEventCode)
            return e[2] && e[2] <= 16 && e[3] == kEdlSetBaudRspEvt;
        const auto *speed = gk_bt_hci_complete(e, 3U + e[2], kEdlSetBaudOpcode, 1);
        return speed && e[3] && *speed <= 1;
    }

    BtStatus readResponse(uint8_t (&event)[GK_BT_H4_MAX_EVENT], BtStatus rejected) {
        // At most one optional FC48 report can precede the requested event.
        for (unsigned i = 0; i < 2U; ++i) {
            if (!readEvent(event)) return BtStatus::UartError;
            // After Hardware Error, queued completions may describe the
            // failed session. Leave recovery to the controller owner.
            if (event[1] == kHciHardwareErrorEvt) {
                streamFailed_ = true;
                return rejected;
            }
            if (baudReplyPending_ != BaudReply::None) {
                const auto pending = baudReplyPending_;
                baudReplyPending_ = BaudReply::None;
                if (pending == BaudReply::Board) {
                    // An echoed FC48 with a bad length is still a failed switch.
                    const bool fc48 = event[1] == kEdlCmdCompleteEvt && event[2] >= 3 &&
                        (event[4] | (uint16_t(event[5]) << 8)) == kEdlSetBaudOpcode;
                    if (!fc48 && event[1] != kEdlVendorEventCode) return BtStatus::Ok;
                    if (boardBaudReply(event)) continue;
                } else {
                    const auto *speed = gk_bt_hci_complete(event, 3U + event[2], kEdlSetBaudOpcode, 1);
                    if (!speed) return BtStatus::Ok;
                    if (!*speed) continue;
                }
                streamFailed_ = true;
                return BtStatus::BaudSwitchFailed;
            }
            return BtStatus::Ok;
        }
        return rejected;
    }

    template <size_t N>
    BtStatus readComplete(uint16_t opcode, uint8_t (&out)[N], BtStatus rejected) {
        uint8_t event[GK_BT_H4_MAX_EVENT] = {kH4Event};
        const auto rc = readResponse(event, rejected);
        if (rc != BtStatus::Ok) return rc;
        const auto *p = gk_bt_hci_complete(event, 3U + event[2], opcode, N);
        if (!p || p[0]) return rejected;
        memcpy(out, p, N);
        return BtStatus::Ok;
    }

    UartTransport &uart_;
    IbsController ibs_{};
    enum class BaudReply : uint8_t { None, Standard, Board };
    BaudReply baudReplyPending_ = BaudReply::None;
    bool streamFailed_ = false;
};

} // namespace gaokun::bt
