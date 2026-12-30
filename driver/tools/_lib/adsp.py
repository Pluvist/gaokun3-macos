# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Stage pinned QcomSmem / QcomSmp2p / QcomGlink sources from UniXNU-sheng for Gaokun3 ADSP."""
from __future__ import annotations

from pathlib import Path
import subprocess as sp

from paths import kernel_src_pins
from stack import X

FILES = (
    "QcomSmem.h",
    "QcomSmem.c",
    "QcomSmp2p.h",
    "QcomSmp2p.c",
    "QcomGlink.h",
    "QcomGlink.c",
    "QcomScm.h",
)


def stage(out: Path) -> Path:
    """Extract byte-identical SMEM/SMP2P/GLINK transport files from pinned UniXNU-sheng."""
    dest = out / "adsp"
    dest.mkdir(parents=True, exist_ok=True)
    sheng = X / "src/UniXNU-sheng"
    rev = kernel_src_pins()["UniXNU/UniXNU-sheng"]
    for name in FILES:
        blob = sp.check_output(["git", "-C", str(sheng), "show", f"{rev}:package/{name}"])
        (dest / name).write_bytes(blob)
    from board_drivers import source
    for name in ("QcomGpr.c", "QcomGpr.h", "QcomAudioReach.c", "QcomAudioReach.h"):
        (dest / name).write_text(source("qcom/" + name))
    stage_wsa(dest)
    soundwire(dest, source("GaokunAudio.cpp"))
    capture_route(dest, source("GaokunAudio.cpp"))
    wcd_tx(dest, source("GaokunAudio.cpp"))
    return dest


def sources(out: Path) -> tuple[list[Path], list[str]]:
    """Build sheng transport and R35 AudioReach/GPR with one include directory."""
    dest = stage(out)
    return (
        [dest / "QcomSmem.c", dest / "QcomSmp2p.c", dest / "QcomGlink.c",
         dest / "QcomGpr.c", dest / "QcomAudioReach.c"],
        ["-I" + str(dest)],
    )


def stage_wsa(dest: Path) -> None:
    """Extract only R35's VA fsgen and WSA clock gates, without pins/amp/reset."""
    from board_drivers import source
    import re
    body = source("GaokunAudio.cpp")
    body = body[body.index("eng.va.upd32(0x0000u"):body.index("uint32_t comp1Ctl3")]
    steps = []
    for line in body.splitlines():
        m = re.search(r"eng\.(va|wsa)\.upd32\((0x[0-9A-Fa-f]+)u, (\d+)u, (\d+)u\);",line)
        if not m:
            continue
        macro, off, mask, value = m.groups()
        # wsa_swrm_clock toggles CLK_EN only. Never pulse the SWR reset
        # in a clock probe. VA FS_CNT is pulsed by the board adapter.
        if macro == "wsa" and (int(off, 0),int(mask)) == (8, 2):
            continue
        if macro == "va" and int(off, 0) == 4:
            if value == "3":
                continue
            if mask!="3" or value!="1":
                raise ValueError("review VA frame counter")
        steps.append((int(macro=="wsa"),int(off,0),int(mask),int(value)))
    if [(m,off) for m,off,_,_ in steps] != [(0,0),(0,4),(0,128),(1,136),(1,0),(1,4),(1,8)]:
        raise ValueError("review R35 fsgen/WSA sequence")
    (dest/"WsaClockSteps.inc").write_text("// SPDX-License-Identifier: BSD-2-Clause-Patent\n"+
        "".join("    {%d,0x%x,%d,%d},\n"%step for step in steps))


def soundwire(dest: Path, body: str):
    """Pinned R35 SWR0 transfer routines. Only the board's two WSA devices."""
    def block(a,b):
        i=body.index(a)
        return body[i:body.index(b,i)]
    registers=block("static constexpr uint32_t kSwrCompHwVer", "// 64-sample")
    master=block("struct SwrMaster {", "struct AudioEngine {")
    master=master[:master.rindex("};")+2]
    master=master.replace("struct SwrMaster {", "template<class MmioRegion> struct SwrMaster {")
    master=master.replace("(void)waitWrDone();","if (!waitWrDone()) return -60;")
    master=master.replace("IODelay(", "mmio.delay(").replace("IOSleep(15);", "mmio.delay(15000);")
    if "bool waitWrDone" not in master or "struct SwrPortDesc" not in body:
        raise ValueError("check updated SoundWire master")
    ports=block("  struct SwrPortDesc {", "  for (uint32_t i = 0; i < g_diag.numSlaves")
    (dest/"GaokunSwr.inc").write_text("// SPDX-License-Identifier: BSD-2-Clause-Patent\n"
        "// From Gaokun3-UniXNU R35, GaokunAudio.cpp.\n"+registers+master+"\n"+ports)
    # No GIC consumer here. The R35 master polls status/FIFOs; keep
    # external IRQs masked. Only accept the observed v1.6 register layout.
    setup=block("  static constexpr uint32_t kFrameCtrlVal = (1u << 3) | 7u; // 50 rows x 16 cols\n  eng.swr.", "  uint32_t firstAttachMs = 0;")
    if "kSwrCompCfg, 1u" not in setup or setup.count("kSwrIntMask")!=1:
        raise ValueError("review R35 SWR0 configuration")
    setup=setup.replace("eng.swr.mmio.", "m.").replace("kSwrIntMask, 0x1FFFFu","kSwrIntMask, 0u")
    (dest/"GaokunSwrStart.inc").write_text("// SPDX-License-Identifier: BSD-2-Clause-Patent\n"+setup)
    # R35 stereo RX0/RX1 setup for the WSA 2.1 layout. Keep both paths
    # muted while powering up and use the checked signed RX volume.
    rx=block("  uint32_t comp1Ctl3 = isV25Plus", "  setStage(StSwrInit);")
    rx=rx[:rx.index('  g_diag.wsaCfg0')]
    if rx.count("// PATH_CTL: unmute")!=1 or rx.count("RX_VOL_CTL:")!=1:
        raise ValueError("review WSA digital gain and mute")
    rx=rx.replace('eng.wsa.','wsa.').replace('isV25Plus ? 0x05ECu : ','').replace('isV25Plus ? 0x05FCu : ','')
    rx='\n'.join(x for x in rx.splitlines() if "// PATH_CTL: unmute" not in x)
    rx=rx.replace('0x00u); // RX_VOL_CTL: 0 dB unity digital gain','SpeakerLevel::rxValue);')
    if rx.count('SpeakerLevel::rxValue') != 1:
        raise ValueError("missing WSA gain cap")
    (dest/"GaokunWsaRx.inc").write_text("// SPDX-License-Identifier: BSD-2-Clause-Patent\n"+rx+'\n')


def capture_route(dest: Path, body: str):
    """Extract only the R35 DMIC0/1 pair and VA TX0 sequence. No codec, PA or jack."""
    start = body.index('      va.upd32(0x0094u',body.index('  void powerVaMic('))
    stop = body.index('      g_diag.vaDmicCtl',start)
    route = body[start:stop].replace('IOSleep(', 'io.sleep(')
    if route.count('va.upd32(') != 19 or route.count('va.w32(') != 1:
        raise ValueError("review R35 TX0 programming")
    pins = body[body.index('    lpi.w32(6u * 0x1000u'):body.index('    lpi.w32(8u * 0x1000u')]
    if pins.count('lpi.') != 3:
        raise ValueError("review R35 DMIC01 pinmux")
    require = body.splitlines()[0] + "\n// From Gaokun3-UniXNU R35 GaokunAudio.cpp\n"
    (dest/"R35DmicPins.inc").write_text(require + pins.replace('6u * 0x1000u','0u').replace('7u * 0x1000u','0x1000u'))
    (dest/"R35VaTx.inc").write_text(require + route)


def output_service(out: Path) -> Path:
    """Reuse R35's service and playback reader, with isolated CoreAudio direction checks and no host clock writes."""
    from board_drivers import source
    dest = out/"adsp"
    abi = source("ShengAudioAbi.h")
    (dest/"ShengAudioAbi.h").write_text(abi.replace('"ShengAudio"','"GaokunAudio"'))
    svc = source("ShengAudioService.cpp")
    svc = svc[:svc.index('extern "C" vm_offset_t phystokv')] + '#include <sys/kauth.h>\n#include <kern/task.h>\n' + svc[svc.index('class ShengAudio :'):]
    svc = svc[:svc.index("        if (selector == ShengAudioSetHostClock")] + svc[svc.index("        if (selector > ShengAudioStopInput"):]
    # IOKit connection 0 retains the speaker ABI. Connection 1 belongs to
    # coreaudiod only and has no output controls or writable mappings.
    svc = svc.replace('    task_t owner = nullptr;', '    task_t owner = nullptr;\n    bool inputOnly = false;')
    svc = svc.replace('        if (!IOUserClient::initWithTask', '''        const auto uid = kauth_cred_getuid(kauth_cred_get());
        if (type > 1 || task != current_task() || (uid != 202 && (uid || type))) return false;
        inputOnly = type == 1;
        if (!IOUserClient::initWithTask''')
    svc = svc.replace('        sheng_audio_request(ShengAudioStopOutput);\n        sheng_audio_request(ShengAudioStopInput);',
                      '        sheng_audio_request(inputOnly ? ShengAudioStopInput : ShengAudioStopOutput);')
    svc = svc.replace('        IOBufferMemoryDescriptor *m = sheng_audio_memory(type);', '''        if (inputOnly && owner != current_task()) return kIOReturnNotPermitted;
        if (type != ShengAudioMemoryControl && type != (inputOnly ? ShengAudioMemoryInput : ShengAudioMemoryOutput))
            return kIOReturnBadArgument;
        IOBufferMemoryDescriptor *m = inputOnly ? gaokun_input_memory(type) : sheng_audio_memory(type);''')
    svc = svc.replace('        *options = 0;', '        *options = inputOnly ? kIOMapReadOnly : 0;')
    svc = svc.replace('        if (selector > ShengAudioStopInput', '''        if ((inputOnly && owner != current_task()) || inputOnly != (selector >= ShengAudioStartInput))
            return kIOReturnNotPermitted;
        if (selector > ShengAudioStopInput''')
    svc = svc.replace('class ShengAudio :', 'extern "C" IOBufferMemoryDescriptor *gaokun_input_memory(uint32_t);\nclass ShengAudio :')
    if svc.count('inputOnly')!=9 or 'kIOMapReadOnly' not in svc or 'gaokun_input_memory(type)' not in svc:
        raise ValueError("review R35 user client direction checks")
    svc = svc.replace('class ShengAudio ', 'class GaokunAudio ').replace('ShengAudioUserClient','GaokunAudioUserClient')
    for before,after in [('Structors(ShengAudio','Structors(GaokunAudio'),('OSDynamicCast(ShengAudio,','OSDynamicCast(GaokunAudio,'),
                         ('ShengAudio *audio = OSTypeAlloc(ShengAudio);','GaokunAudio *audio = OSTypeAlloc(GaokunAudio);')]:
        svc=svc.replace(before,after)
    svc=svc.replace('        setProperty("NativeSandboxGrantProcess", "audiomxd,mediaserverd");\n','')
    svc='\n'.join(line for line in svc.splitlines() if "iOS's audio server" not in line)+'\n'
    if any(bad in svc for bad in ('setHostClock','phystokv','pmap_find_pa','NativeSandboxGrantProcess')):
        raise ValueError("review the pinned R35 service")
    (dest/"ShengAudioService.cpp").write_text(svc)
    body=source("GaokunAudio.cpp")
    a=body.index("      uint32_t at =",body.index("} else if (g_outRing && !toneMode)"))
    b=body.index("      // Track late periods",a)
    if body[a:b].count("memcpy(")!=2 or body[a:b].count("memset(")!=2:
        raise ValueError("check R35 playback ring wrap")
    (dest/"R35Period.inc").write_text(body.splitlines()[0]+"\n"+body[a:b])
    a=body.index("static const int16_t kSine64")
    (dest/"R35Sine.inc").write_text(body.splitlines()[0]+"\n"+body[a:body.index('};',a)+2]+"\n")
    return dest/"ShengAudioService.cpp"


def wcd_tx(dest: Path, body: str) -> None:
    """R35's WCD bring-up for the DMIC0/1 supply only. Skip DACs, jack detect and MB2/3."""
    import re
    def seq(a,b):
        i=body.index(a)
        return body[i:body.index(b,i)]
    on = seq("      (void)swrTx.updateReg(dev, 0x3103u", "      // Complete wcd938x_io_init")
    on += seq("      (void)swrTx.updateReg(dev, 0x306Bu", "      (void)swrTx.updateReg(dev, 0x306Eu")
    on += seq("      (void)swrTx.updateReg(dev, 0x3022u, 0x3F", "      (void)swrTx.updateReg(dev, 0x3023u, 0x3F")
    on += seq("      (void)swrTx.updateReg(dev, 0x3409u, 0xF0", "      (void)swrTx.updateReg(dev, 0x3025u, 0xC0")
    actions=[]
    for row in on.splitlines():
        args=re.search(r"updateReg\(dev, (.+?)\);",row)
        if args:
            actions.append("        if (!set("+args[1]+")) return -1;")
        elif "IOSleep(" in row:
            actions.append("        io.mmio.delay("+str(1000*int(row.split("(")[1].split(")")[0]))+");")
        elif row.strip():
            raise ValueError("review R35 WCD bias sequence")
    if len(actions)!=18 or "0x3022u, 0x3Fu, 0x10u" not in on:
        raise ValueError("verify WCD9380 MICB1 voltage (1800 mV)")
    (dest/"R35MicBias.inc").write_text(body.splitlines()[0]+"\n"+"\n".join(actions)+"\n")
