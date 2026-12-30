// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

namespace gkhid {
enum class Registration : unsigned { Pending, Ready, Failed };

// Owned by gaokun-session. Use its regular ticks for the short readiness
// window. Never start a timer or repeat the metaclass constructors.
struct Startup {
    Registration state=Registration::Pending;
    unsigned attempts=0;
    static constexpr unsigned maxAttempts=4;

    bool waiting() const { return state==Registration::Pending; }
    bool allowUsb(unsigned cover) const {
        // The isolated survey (2) and non-cover path do not bind HID.
        return cover!=1 || state==Registration::Ready;
    }
    template<class Register,class Probe>
    void step(Register init,Probe buttons) {
        if(!waiting())return;
        ++attempts;
        state=init();
        if(state==Registration::Ready)buttons();
        else if(attempts==maxAttempts)state=Registration::Failed;
    }
};
}

extern "C" gkhid::Registration gaokun_input_init(void);
