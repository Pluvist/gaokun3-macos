"""Exercise the actual EC patch against a mock controller, no device writes."""
from pathlib import Path
import re, shutil, subprocess, tempfile
root = Path(__file__).resolve().parents[1] / 'board/gaokun3'
patch = (root/'patches/r35/battery.patch').read_text(encoding='utf-8')
native = root/'native'
driver = (native/'GaokunCover.cpp').read_text(encoding='utf-8')
phy = (native/'GaokunCoverPhy.cpp').read_text(encoding='utf-8')
assert 'if(ok && ssReady) attachCoverNubPower(nub);' in driver
assert 'if(ssReady) {\n                hc->makeUsable();' in driver
assert 'value=gkusb::ssTimeoutsOff(value)' not in driver
assert all('gaokun::bootarg::externalSsMask()' in s for s in (driver, patch))
assert 'idleCompanion(core.read(portsc(1)))' in phy
svc = phy.split('void serviceExternalUsbC(', 1)[1]
assert 'idleCompanion(' not in svc
assert 'class GaokunHubDevice final : public IOUSBHostDevice' in driver
assert 'XHCI_CREATE_USB_DEVICE' in driver
assert 'speed<=4u && hasRootHub()' in driver
assert 'HubWakeResult::Gone' in driver and 'kIOReturnNoDevice' in driver
assert 'HubWakeResult::NotReady' in driver and 'kIOReturnNotReady' in driver
assert 'u2phySettled(wantedU2phy)' in phy and 'u2phySettled(u2phy0)' in phy
abi = (Path(__file__).resolve().parents[1] / 'tools/_lib/cover_abi.py').read_text(encoding='utf-8')
assert 'DEVICE_SLOT = 299' in abi and '0x327' in abi
hub_helpers = driver[driver.index('constexpr bool hubPortSuspended'):driver.index('uint32_t hubWakeReports')]
table=phy.split('constexpr QmpWrite kPcs[]={')[1].split('};')[0]
offsets=re.findall(r'\{(0x[0-9a-f]+),',table)
assert len(offsets)==14 and all(int(x,16) for x in offsets)
usb_table=phy.split('constexpr QmpWrite kPcsUsb[]={')[1].split('};')[0]
usb_offsets=[int(x,16) for x in re.findall(r'\{(0x[0-9a-f]+),',usb_table)]
assert usb_offsets==[0x018,0x03c,0x000] and 'pcsUsb=0x1700' in phy
body='\n'.join(s[1:] for s in patch.splitlines() if s.startswith('+'))
refresh=body[body.index('static void refreshUsbOrientation'):].split('\n}',1)[0]+'\n}'
orientation=body[body.index('int gaokun_ec_usb_orientation('):].split('\n}',1)[0]+'\n}'
call=next(s for s in body.splitlines() if 'refreshUsbOrientation(mask)' in s)
# Run the production watcher, including its final port recheck. Only the
# hardware access, PHY actions and logging are replaced by the fixture.
watcher='\n'.join(phy[phy.index(name):].split('\n}',1)[0]+'\n}' for name in
                  ('bool ecOrientation(', 'bool freeSsLane(', 'bool usbHost(', 'void serviceExternalUsbC('))
test=r"""
#define GK3_BOOTARG_HOST 1
#include "GaokunBootArgs.h"
#include "GaokunUsbLink.h"
#include "GaokunXhci.h"
static int daily=0, overrideMask=-1, store=0;
extern "C" bool PE_parse_boot_argn(const char *key,void *out,int len) {
    if(len!=4)return false;
    int v=!strcmp(key,"gk3")?daily:!strcmp(key,"gk-ssmask")?overrideMask:
          !strcmp(key,"gaokun-usb-store")?store:-1;
    if(v<0)return false;
    *static_cast<uint32_t *>(out)=uint32_t(v);
    return true;
}
#include <cassert>
#include <cstdio>
volatile uint32_t g_usbOrientation[2]={UINT32_MAX,UINT32_MAX};
struct Mock {
    unsigned pending=0, dcc=4, reads=0, ack=0, fail=0;
    int ecRequest(uint8_t* q,unsigned, uint8_t* v,unsigned) {
        if(q[1]==0xd3) {
            reads++;
            v[2]=2;v[3]=pending;v[4]=dcc;v[6]=5;
            return fail;
        }
        assert(q[1]==0xd2 && q[3] && (pending&q[3]));
        ack=q[3];pending&=~ack;return 0;
    }
} g_ec;
""" + hub_helpers + refresh + '\n' + orientation + '\nvoid tick(unsigned mask,unsigned ss=1,unsigned external=1){'+call+'}\n'+r"""
namespace gkusb {
using namespace gaokun::xhci;
// Model the weak import without replacing the EC reader or its validation.
auto gaokun_ec_usb_orientation=&::gaokun_ec_usb_orientation;
constexpr unsigned cmd=kRegUsbCmd, sts=kRegUsbSts, fatal=kStsFatalMask;
constexpr unsigned portsc(unsigned n){return portscOff(n);}
// Mock window identifiers. No physical addresses or MMIO.
enum {kGccBase=1000,kGccSpan,kPhyMode,kTypec,kUsb3Mode=1,kSwPortselectMux=2};
constexpr unsigned kGccBcrPhy[]={6,7}, kGccBcrCom[]={8,9};
struct Window {
    unsigned hs=0x2a0, ss=0x2a0, command=1, status=0, hsOnRecheck=0, ssOnRecheck=0;
    unsigned ssOnFailure=0;
    bool switchOk=false;
    void (*onMap)()=nullptr;
    bool open(unsigned,unsigned,bool){return true;}
    unsigned read(unsigned off) const {
        if(off==kDwcSnpsId)return kDwcSnps3110;
        if(off==kDwcGctl)return 0x1000;
        if(off==4)return 0x02000340;
        if(off==cmd)return command;
        if(off==sts)return status;
        if(off==portsc(1))return hs;
        if(off==portsc(2))return ss;
        if(off==kPhyMode)return kUsb3Mode;
        return 0;
    }
} core;
unsigned switches=0, restores=0, lastIndex=0, lastState=0;
bool qmpMap(Window &,unsigned,bool) {
    if(core.hsOnRecheck)core.hs=core.hsOnRecheck;
    if(core.ssOnRecheck)core.ss=core.ssOnRecheck;
    if(core.onMap)core.onMap();
    return true;
}
bool qmpReinitOrientation(Window &,unsigned index,Window &,unsigned state,unsigned *) {
    ++switches;lastIndex=index;lastState=state;
    if(!core.switchOk && core.ssOnFailure)core.ss=core.ssOnFailure;
    return core.switchOk;
}
bool qmpInit(Window &,unsigned,Window &,unsigned){++restores;return true;}
void gaokun_usb_log(const char *,...) {}
""" + watcher + r"""
void checkHotplug() {
    unsigned attempted=0;
    auto poll=[&] {serviceExternalUsbC(0,core,attempted);};
    g_usbOrientation[0]=3;
    // A busy SuperSpeed lane must block both the initial and final checks.
    const unsigned busy[]={0x1203,0x1263,0x3e0,0x2b0,0x800002a0};
    for(unsigned ss:busy) {
        core={};core.ss=ss;poll();
        core={};core.ssOnRecheck=ss;poll();
    }
    core={};
    core.ss=0x2a0;core.command=2;poll(); // HCRST
    core.command=1;core.status=kStsCnr;poll();
    assert(!attempted && !switches && !restores);
    core={};
    for(unsigned i=0;i<16;++i)poll();
    assert(attempted==3 && switches==1 && restores==1);
    g_usbOrientation[0]=UINT32_MAX;poll();
    assert(!attempted);
    g_usbOrientation[0]=3;poll();poll();
    assert(attempted==3 && switches==2 && restores==2);

    // A live USB2 companion still blocks a controller handoff, but a dock
    // may enumerate its USB2 hub before the SS-only QMP orientation switch.
    auto companion=[&](unsigned hs,bool duringMap=false) {
        assert(!idleCompanion(hs));
        core={};
        if(duringMap)core.hsOnRecheck=hs;
        else core.hs=hs;
        attempted=switches=restores=0;
        g_usbOrientation[0]=3;poll();poll();
        assert(core.hs==hs && attempted==3 && switches==1 && restores==1);
        g_usbOrientation[0]=UINT32_MAX;poll();
        assert(attempted==((hs&1u)?3u:0u)); // no re-arm while USB2 is attached
    };
    for(unsigned speed=1;speed<=3;++speed) {
        companion((speed<<10)|0x203); // active keyboard, mouse or hub
        companion((speed<<10)|0x263); // suspended
    }
    companion(0x3e0); // Resume during disconnect
    companion(0x603,true); // HID appeared while mapping the PHY
}

void checkOrientationRace() {
    unsigned c0=0,c1=0;
    core={};switches=restores=0;
    g_ec={};g_ec.pending=3;g_ec.dcc=5;
    tick(3);tick(3);
    assert(!g_ec.pending && g_usbOrientation[0]==3 && g_usbOrientation[1]==3);
    // A fresh EC event flips only C0 between the initial and final checks.
    core.onMap=[] {g_ec.pending=1;g_ec.dcc=4;tick(1);};
    serviceExternalUsbC(0,core,c0);
    core.onMap=nullptr;
    assert(g_ec.ack==1 && g_usbOrientation[0]==1 && g_usbOrientation[1]==3);
    assert(!c0 && !switches && !restores);
    // A link takes the SS lane during the failed switch. Neither restore
    // immediately nor retry the same direction when the lane clears.
    core.ssOnFailure=0x1203;
    serviceExternalUsbC(0,core,c0);
    assert(c0==1 && switches==1 && lastIndex==0 && lastState==1 && !restores);
    core={};
    serviceExternalUsbC(0,core,c0);
    assert(switches==1 && !restores);
    // The independent C1 watcher should still act on its original event.
    core.switchOk=true;
    serviceExternalUsbC(1,core,c1);
    assert(c1==3 && switches==2 && lastIndex==1 && lastState==3 && !restores);
}
}
int main() {
    using gaokun::bootarg::externalSsMask;
    assert(externalSsMask()==0);
    daily=1;
    assert(externalSsMask()==1 && gkusb::useExternalSs(true,externalSsMask(),0));
    assert(!gkusb::useExternalSs(true,externalSsMask(),1));
    for (int m=-1;m<=4;++m) {
        overrideMask=m;
        store=0;
        assert(externalSsMask()==unsigned(m<0?1:m>3?0:m));
        for(store=1;store<=2;++store) {
            assert(externalSsMask()==0);
            tick(externalSsMask());
            assert(!g_ec.reads && !g_ec.ack);
        }
    }
    store=0;overrideMask=-1;
    g_ec.pending=2;
    tick(0);tick(4);tick(1,0);tick(1,1,0);
    assert(!g_ec.reads && !g_ec.ack);
    tick(1);
    assert(g_ec.pending==2 && !g_ec.ack && g_usbOrientation[0]==1 && g_usbOrientation[1]==UINT32_MAX);
    g_ec.pending|=1;g_ec.dcc=5;tick(1);
    assert(g_ec.ack==1 && g_ec.pending==2 && g_usbOrientation[0]==3);
    g_ec.ack=0;tick(1);assert(!g_ec.ack);
    tick(3);assert(g_ec.ack==2 && !g_ec.pending && g_usbOrientation[1]==3);
    for(unsigned m=0;m<8;++m)for(unsigned p=0;p<4;++p){
        g_ec.pending=p;g_ec.ack=0;tick(m);
        unsigned want=m<4?(m&p):0;
        assert(g_ec.ack==((want&1)?1:want));
        assert(g_ec.pending==(p&~g_ec.ack));
    }
    for(unsigned d=0;d<16;++d){
        g_ec.pending=1;g_ec.dcc=d;tick(1);
        assert(g_usbOrientation[0]==(d==4?1u:d==5?3u:UINT32_MAX));
    }
    g_ec.pending=1;g_ec.fail=1;g_ec.ack=0;tick(1);
    assert(!g_ec.ack && g_usbOrientation[0]==UINT32_MAX);
    for(unsigned ps=0;ps<=65535;++ps) {
        const unsigned speed=(ps>>10)&15;
        const bool active=(speed==4||speed==5) && (ps&3)==3 && !(ps&(8|16)) && (ps&512) && !(ps&480);
        assert(gkusb::ssControlActive(ps)==active);
        assert(!gkusb::ssControlActive(ps|0x80000000u));
        const unsigned pls=(ps>>5)&15;
        const bool idle=!(ps&(1|2|8|16)) && (pls==0 || pls==4 || pls==5);
        assert(gkusb::idleCompanion(ps)==idle);
        assert(!gkusb::idleCompanion(ps|0x80000000u));
    }
    gkusb::checkHotplug();
    gkusb::checkOrientationRace();
    // Hub downstream port state & hierarchy predicates (USB 2.1 LS/FS/HS + USB 3.1).
    assert(hubPortSuspended(false, 0x0107, 0));
    assert(hubPortSuspended(false, 0x0307, 0)); // USB 2.0 Low-Speed suspended
    assert(hubPortSuspended(false, 0x0507, 0)); // USB 2.0 High-Speed suspended
    assert(!hubPortSuspended(false, 0x0107, 4));
    assert(!hubPortSuspended(false, 0x0103, 0));
    assert(hubPortActive(false, 0x0103) && hubPortActive(false, 0x0303) && hubPortActive(false, 0x0503));
    assert(!hubPortActive(false, 0x0107));
    assert(!hubPortGone(false, 0x0107) && !hubPortGone(false, 0x0307) && !hubPortGone(false, 0x0103));
    assert(hubPortGone(false, 0x0100)); // disconnected
    assert(hubPortGone(false, 0x0101)); // disabled during sleep (PED=0)
    assert(hubPortGone(false, 0x010b)); // over-current
    assert(hubPortGone(false, 0x0003)); // port unpowered
    assert(hubPortSuspended(true, 0x0263, 0));
    assert(!hubPortSuspended(true, 0x0263, 1));
    assert(!hubPortSuspended(true, 0x0203, 0));
    assert(hubPortActive(true, 0x0203) && !hubPortActive(true, 0x0263));
    assert(!hubPortGone(true, 0x0263) && !hubPortGone(true, 0x0203) && !hubPortGone(true, 0x0303));
    assert(hubPortGone(true, 0x02a0));  // disconnected / RxDetect
    assert(hubPortGone(true, 0x0201));  // disabled during sleep (PED=0)
    assert(hubPortGone(true, 0x02c3));  // SS.Inactive
    assert(hubPortIsChild(0x01100000u, 0x01110000u, 1, false));
    assert(hubPortIsChild(0x02200000u, 0x02240000u, 4, true));
    assert(!hubPortIsChild(0x03300000u, 0x03310000u, 1, false));
    assert(!hubPortIsChild(0x01100000u, 0x01210000u, 1, true));
    assert(!hubPortIsChild(0x01100000u, 0x01100000u, 0, false));
    puts("PASS PCS, EC masks, ACK, MUX, USB2, SS control, HID, replug and Hub resume");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'test.cpp'
    path.write_text(test,encoding='utf-8')
    cxx=shutil.which('c++') or 'clang++'
    for source in (path, Path(__file__).with_name('usb_tune_host.cpp')):
        exe=Path(tmp)/(source.stem+'.exe')
        subprocess.run([cxx,'-std=c++17','-Wall','-Wextra','-Werror','-I',str(native),str(source),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
