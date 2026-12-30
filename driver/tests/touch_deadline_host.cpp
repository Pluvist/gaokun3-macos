// SPDX-License-Identifier: GPL-2.0-only
// Compare nominal and actual elapsed waits without hardware, using the live helper.
#include "../board/gaokun3/native/Himax/GaokunSpiRetry.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main() {
    for (unsigned budget : {10U, 15U, 17U, 18U}) {
        for(unsigned extra=0;extra<=40;++extra) {
            for(unsigned irq=0;irq<=60;++irq) {
                unsigned elapsed=0, sleeps=0;
                auto pending=[&]{return elapsed>=irq;};
                auto pause=[&](unsigned ms){elapsed+=ms+(sleeps++==0?extra:0);};
                bool hit=gaokun::waitForReport(budget,pending,pause,true,[&]{return elapsed;});
                assert(hit==(elapsed>=irq));
                assert(hit || elapsed>=budget);
                assert(elapsed<=(extra+1>budget?extra+1:budget));
                assert(sleeps<=budget);
                if(extra==0) {
                    unsigned prior=elapsed;
                    elapsed=0;
                    assert(gaokun::waitForReport(budget,pending,pause,true)==hit);
                    assert(prior==elapsed);
                }
            }
        }
    }
    unsigned old=0, now=0;
    assert(!gaokun::waitForReport(18,[]{return false;},[&](unsigned ms){old+=ms+(old?0:12);},true));
    assert(!gaokun::waitForReport(18,[]{return false;},[&](unsigned ms){now+=ms+(now?0:12);},true,[&]{return now;}));
    assert(old==30 && now==18);
    unsigned n=0;
    assert(gaokun::waitForReport(10,[&]{return n==1;},[&](unsigned){++n;},true,[&]{return n?999U:0U;}));
    assert(n==1);
    std::printf("PASS touch guard, 10004 synthetic deadlines; 12ms oversleep: nominal %ums actual-budget %ums\n",old,now);
}
