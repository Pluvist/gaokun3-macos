// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

namespace gaokun_wifi_boot {
// Never run the legacy PCIe experiments early. Keep all other desktop
// probes at their normal start point, even when loginwindow is missing.
struct Start {
    bool issued=false;
    bool take(unsigned mode,bool early,bool displaying,bool login,bool desktop) {
        if(issued || !mode || mode>5 || !(desktop || (early && mode==5 && displaying && login)))
            return false;
        issued=true;
        return true;
    }
};

// Called by the sole ath11k worker. Announce the now usable radio after
// en0 and the control client exist. Give airportd first choice of channels.
// No password, BSSID, connect, power-setting or disconnect operation here.
struct Discovery {
    enum Action { None, Ready, Scan };
    bool announced=false,done=false;
    unsigned attempts=0,observed=0;
    unsigned long long since=0;
    Action step(unsigned long long now,bool net,bool control,bool idle,unsigned scans,
                bool held) {
        if(done || !net)return None;
        // A completed scan may be empty (or a cancelled request). Only retire
        // discovery on actual cached results or after the bounded fallback.
        if(held) {done=true;return None;}
        if(!control || !idle) {
            // Give a new client or a just powered-on radio a fresh grace
            // period. Never scan during OFF, a join, a link or an air scan.
            if(!control)announced=false;
            since=now;
            return None;
        }
        if(!announced) {announced=true;observed=scans;since=now;return Ready;}
        if(scans!=observed || now<since) {observed=scans;since=now;return None;}
        if(now-since<4000)return None;
        since=now;
        done=++attempts>=2;
        return Scan;
    }
};
}
