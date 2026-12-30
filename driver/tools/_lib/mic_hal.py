# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Make an independent input-only device from the board's pinned Pipa HAL."""
from pathlib import Path
import plistlib
import subprocess as sp
import tomllib
from paths import ROOT, SOURCES_LOCK, upstream_root

PIN = tomllib.loads(SOURCES_LOCK.read_text())["audio_mic"]["commit"]


def stage(src: Path):
    """Keep Pipa's factory, time base, property handlers and I/O lifecycle."""
    repo = upstream_root() / "UniXNU-sheng-latest"
    if not repo.is_dir():
        raise FileNotFoundError("run python3 tools/fetch.py --audio-mic first")
    helper = sp.check_output(["git","-C",repo,"show",PIN+":hal/ShengAudioMic.h"])
    (src.parent/"ShengAudioMic.h").write_bytes(helper)
    header = ROOT / "board/gaokun3/native/GaokunMicInput.h"
    (src.parent/header.name).write_bytes(header.read_bytes())
    s = src.read_text()

    def swap(a,b):
        nonlocal s
        if a not in s:
            raise ValueError("review Pipa HAL near "+a)
        s=s.replace(a,b)
    def replace_part(a,b,new):
        nonlocal s
        i=s.index(a)
        j=s.index(b,i)
        s=s[:i]+new+s[j:]
    replace_part("// Pipa's speaker","#include <CoreAudio",'''// Pipa HAL with a separate mono input endpoint. No recording on speaker StartIO.
#include "GaokunMicInput.h"
''')
    swap('org.gaokun3.audio','org.gaokun3.microphone')
    swap('GaokunAudio_Create','GaokunMic_Create')
    swap('Gaokun3Speaker','Gaokun3Mic')
    swap('Gaokun3 Speakers','Gaokun3 Microphone')
    swap('kOutStream','kInStream')
    swap('static int16_t *gOut;', 'static const int16_t *gIn;')
    swap('gOut = out;', 'gIn = out;')
    swap('gVolume = 0.0f;', 'gVolume = SHENG_AUDIO_MIC_DEFAULT_SCALAR;')
    swap('outputReady','inputReady')
    for w in ['OutputReady','MemoryOutput','StartOutput','StopOutput']:
        swap('ShengAudio'+w,'ShengAudio'+w.replace('Output','Input'))
    swap('mach_task_self(), 0, &gConnect', 'mach_task_self(), 1, &gConnect')
    swap('kIOMapAnywhere)', 'kIOMapAnywhere | kIOMapReadOnly)')
    swap('SHENG_AUDIO_DIAG_OFFSET+sizeof(ShengAudioDiag)', 'sizeof(ShengAudioControl)')
    swap('SHENG_AUDIO_OUT_CHANNELS','SHENG_AUDIO_IN_CHANNELS')
    swap('c->out_channels','c->in_channels')
    swap('gControl->out_', 'gControl->in_')
    swap('return gControl ? gControl->lead_frames : 2 * SHENG_AUDIO_PERIOD_FRAMES;', 'return SHENG_AUDIO_MIC_LATENCY_FRAMES;')
    swap('latencyFrames() + 2 * SHENG_AUDIO_PERIOD_FRAMES','SHENG_AUDIO_MIC_SAFETY_FRAMES')
    replace_part('        // The service takes a period','        case kAudioDevicePropertySafetyOffset','')
    replace_part('    if (gControl) {\n        ShengAudioDiag', '    return 0;','')
    replace_part('        if (gControl) {\n            ShengAudioDiag','        AudioObjectPropertyAddress changed','')
    replace_part('// The output volume spans', 'static OSStatus setProperty', '''static Float32 toDb(Float32 v) {return sheng_mic_volume_to_db(v);}
static Float32 toScalar(Float32 db) {return sheng_mic_db_to_scalar(db);}

''')
    swap('{kMinDb, 0.0}', '{SHENG_AUDIO_MIC_MIN_DB, SHENG_AUDIO_MIC_MAX_DB}')
    swap('mChannelsPerFrame == 2u','mChannelsPerFrame == 1u')
    swap('scope != kAudioObjectPropertyScopeInput','scope != kAudioObjectPropertyScopeOutput')
    swap('o==kDevice && a->mScope==kAudioObjectPropertyScopeInput','o==kDevice && a->mScope==kAudioObjectPropertyScopeOutput')
    swap('kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeOutput)','kAudioControlPropertyScope: REPLY(AudioObjectPropertyScope, kAudioObjectPropertyScopeInput)')
    swap('kAudioStreamPropertyDirection: REPLY(UInt32, 0)','kAudioStreamPropertyDirection: REPLY(UInt32, 1)')
    swap('kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 1)','kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: REPLY(UInt32, 0)')
    swap('kAudioStreamTerminalTypeSpeaker','kAudioStreamTerminalTypeMicrophone')
    swap('const UInt32 channels = 2;', 'const UInt32 channels = 1;')
    swap('a->mScope == kAudioObjectPropertyScopeInput ? 1 : 2','1')
    swap('kAudioServerPlugInIOOperationWriteMix','kAudioServerPlugInIOOperationReadInput')
    swap('mOutputTime','mInputTime')
    replace_part('static void noteThread','static OSStatus DoIOOperation','')
    replace_part('    // The play position now', 'static OSStatus EndIOOperation', '''    const uint64_t t = (uint64_t)info->mInputTime.mSampleTime;
    const uint64_t end = __atomic_load_n(&gControl->in_written, __ATOMIC_ACQUIRE);
    const uint32_t running = __atomic_load_n(&gControl->state, __ATOMIC_ACQUIRE) & ShengAudioInputRunning;
    const float gain = sheng_mic_linear_gain(gVolume);
    (void)gk_mic_read_frames(gIn, SHENG_AUDIO_RING_FRAMES, end, running, t, frames, gain, main);
    return 0;
}
''')
    if "gControl->out_" in s or "ShengAudioStartOutput" in s or "gOut" in s:
        raise ValueError("unexpected playback path in microphone HAL")
    src.write_text(s)


def test_app(work: Path) -> Path:
    """Build, but do not start, the normal macOS permission-mediated level meter."""
    app = work / "GK3 Mic Check.app"
    exe = app / "Contents/MacOS/MicCheck"
    exe.parent.mkdir(parents=True)
    src = ROOT / "tests/gaokun_mic_levels.m"
    sp.run(["xcrun", "clang", "-Wall", "-Werror", "-O2", "-arch", "arm64", "-fobjc-arc",
            "-fblocks", "-framework", "CoreAudio", "-framework", "Foundation",
            "-framework", "AppKit", "-framework", "AVFoundation", src, "-o", exe], check=True)
    info = dict(CFBundleExecutable=exe.name, CFBundleIdentifier="org.gaokun3.check.input",
                CFBundleName="GK3 Mic Check", CFBundlePackageType="APPL", CFBundleVersion="1",
                CFBundleShortVersionString="1.0",
                NSMicrophoneUsageDescription="仅短测板载麦克风音量和帧数，约两秒后停止，不保存或传输录音。")
    (app / "Contents/Info.plist").write_bytes(plistlib.dumps(info))
    sp.run(["codesign", "-s", "-", "--force", app], check=True)
    sp.run(["codesign", "--verify", "--strict", app], check=True)
    return exe
