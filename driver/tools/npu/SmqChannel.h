// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "DotSession.h"
#include "SmqInvoke.h"

namespace dot_session {

// A trusted owner supplies these facts for one exclusive, already established
// ordinary application channel. Route labels are stable, terminated strings.
// The GLINK name alone also occurs on a different edge on SC8280XP.
struct Binding {
    const char *edge, *domain, *channel;
    uint32_t remotePid;
    gkcdsp::Application app;
    uint64_t epoch;
    Proof proof;

    static constexpr char service[] = "fastrpcglink-apps-dsp";
    static bool label(const char *s, const char *expected) noexcept {
        if (!s) return false;
        while (*expected)
            if (*s++ != *expected++) return false;
        return !*s;
    }
    bool ordinaryCdsp() const noexcept {
        return label(edge, "nsp0") && remotePid == 5 && label(domain, "cdsp") &&
               label(channel, service) && proof.ordinarySession && proof.ownedModule &&
               proof.profile == Profile::PackedDot4V1;
    }
};
struct Coverage { size_t descriptorBytes, sumsBytes; };

enum class ReadState { Empty, Datagram, Closed, Crashed };
struct Read {
    ReadState state;
    Call source; // Local registration snapshot, never encoded in the SMQ reply.
    size_t bytes; // Original datagram length.
    size_t copied; // Bytes actually available in the destination.
};

// Serialized, non-reentrant owner. Keep the same exclusive endpoint and
// reserved epoch through retirement. On revocation fail pin/write/retire
// or report Closed. No other consumer may share this receive queue.
struct SmqPort {
    virtual bool confirm(gkcdsp::Application, uint64_t epoch, Binding &) noexcept = 0;
    // Pin only. CPU retains the image until write publishes it, synchronizes
    // the mapping and copies exactly one datagram. Failure may be ambiguous.
    virtual gkcdsp::Mapping pin(Call, gkcdsp::Buffer image) noexcept = 0;
    virtual bool write(gkcdsp::Bytes datagram) noexcept = 0;
    // Consume one notification at most. Tag every non-empty event with the
    // Call captured at registration, never the current Call at dequeue time.
    // Preserve both lengths even for truncated or oversized datagrams.
    virtual Read read(gkcdsp::Buffer destination) noexcept = 0;
    // True transfers synchronized control ownership and retires all callbacks.
    // Only report independently known actual writes for this call. The SMQ
    // status and requested capacities carry no such information.
    virtual bool retire(Call, Coverage &) noexcept = 0;
    // Also valid after a failed pin or write. A cancelled buffer is not
    // available for reuse until every writer and callback is gone.
    virtual void cancel(Call) noexcept = 0;
    virtual bool quiet(Call) noexcept = 0;
protected:
    ~SmqPort() = default;
};

class SmqChannel final : public Backend {
public:
    explicit SmqChannel(SmqPort *port = nullptr) noexcept : port_(port) {}

private:
    bool attest(gkcdsp::Application app, uint64_t epoch, Proof &proof) noexcept override {
        if (live_.context) return false;
        epoch_ = 0;
        Binding b{};
        if (!port_ || !epoch || !port_->confirm(app, epoch, b) ||
            !b.ordinaryCdsp() || b.epoch != epoch ||
            b.app.client != app.client || b.app.module != app.module || b.app.slot != app.slot)
            return false;
        app_ = app;
        epoch_ = epoch;
        method_ = b.proof.method;
        proof = b.proof; // DotSession checks the exact shape and capabilities.
        return true;
    }

    bool send(Call call, gkcdsp::Bytes message, gkcdsp::Buffer image) noexcept override {
        if (live_.context || !epoch_ || call.ticket.epoch != epoch_ ||
            !call.ticket.sequence || !call.context) return false;
        live_ = call;
        const auto mapping = port_->pin(call, image);
        const auto packet = frame_.publish(app_, method_, call.context, message, image, mapping);
        return packet.data && port_->write(packet);
    }

    bool current(Call call) const noexcept {
        return live_.context && call.context == live_.context &&
               call.ticket.epoch == live_.ticket.epoch &&
               call.ticket.sequence == live_.ticket.sequence;
    }

    Receipt receive(Call call) noexcept override {
        if (!current(call) || stopping_) return {};
        const auto r = port_->read({reply_, sizeof(reply_)});
        if (r.state == ReadState::Empty) return {};
        if (r.state != ReadState::Datagram)
            return {r.state == ReadState::Crashed ? Event::Crashed : Event::Lost, r.source, {}};

        // x1e_cdsp_parse_rsp's LE ctx and retval, restricted to the two
        // canonical forms accepted by FastRpc::finish. Unrelated frames never
        // release the mapping. DotSession reports malformed/stale diagnostics.
        Receipt receipt{Event::Reply, r.source, {}};
        if (!current(r.source) || r.bytes != r.copied || r.bytes > sizeof(reply_))
            return receipt;
        receipt.reply = {reply_, r.bytes};
        if ((r.bytes != 12 && r.bytes != 16) ||
            (r.bytes == 16 && gkcdsp::detail::get(reply_ + 12, 4)) ||
            gkcdsp::detail::get(reply_, 8) != live_.context) return receipt;

        Coverage written{};
        if (!port_->retire(live_, written)) return {Event::Lost, live_, {}};
        if (frame_.reclaim()) {
            receipt.descriptorBytes = written.descriptorBytes;
            receipt.sumsBytes = written.sumsBytes;
        }
        live_ = {};
        return receipt;
    }

    void stop(Call call) noexcept override {
        if (!current(call) || stopping_) return;
        stopping_ = true;
        port_->cancel(live_);
    }
    bool drained(Call call) noexcept override {
        if (!stopping_ || !current(call) || !port_->quiet(live_)) return false;
        frame_.abandon();
        live_ = {};
        stopping_ = false;
        return true;
    }

    SmqPort *const port_;
    uint64_t epoch_ = 0;
    gkcdsp::Application app_{};
    gkcdsp::Method method_{};
    gkcdsp::SmqInvoke frame_;
    Call live_{};
    bool stopping_ = false;
    uint8_t reply_[16]{};
};
} // namespace dot_session
