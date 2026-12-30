# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the actual generated Publish.cpp pacing path with a simulated device clock."""
import ast
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as folder:
    tmp = Path(folder)
    def read(name):
        return (root / name).read_text(encoding='utf8')
    def emit(name, text):
        path = tmp / name
        path.parent.mkdir(exist_ok=True)
        path.write_text(text, encoding='utf8', newline='\n')
    def part(text, begin, end):
        start = text.index(begin)
        return text[start:text.index(end, start)]
    for name in ('kern/clock.h','kern/thread.h','kern/sched_prim.h','kern/cpu_data.h',
                 'IOKit/IOLib.h','IOKit/IOLocks.h','sys/systm.h'):
        emit(name, '')
    desktop = read('gpu/native/GaokunDesktop.cpp')
    panel = read('gpu/native/GaokunLivePresent.inc')
    stats = read('gpu/native/GaokunStats.inc')
    make = ast.parse(read('tools/_lib/desktop_gpu.py'))
    pace, = [ast.literal_eval(n.value) for n in ast.walk(make) if isinstance(n,ast.Assign)
            and any(isinstance(t,ast.Name) and t.id=='pace_new' for t in n.targets)]
    tail, = [x[1:] for x in read('gpu/native/preflight.patch').splitlines()
             if x.startswith('+        if(!handled)status=connection->live_?')]
    emit('dispatch.inc', pace+'\n'+tail+'\n')
    emit('before.inc', part(desktop, 'static gkproof::Lease trial{};', '\n}\nextern "C" int gaokun_present_seconds'))
    emit('catchup.inc', part(panel, '    bool catchUp(Desktop &s,uint32_t &fence)', '\n#endif'))
    emit('capture.inc', part(panel, 'extern "C" void gaokun_capture_scan(uint32_t target)', '#endif'))
    emit('query.inc', part(stats, 'static bool readGaokunFences', 'extern "C" bool native_adreno_fences(uint32_t *issued'))
    emit('gate.inc', part(stats, 'extern "C" void gaokun_live_resume(void) {','// Only close the check/arm race.').split('#if GK3_DISPLAY_IRQ')[0])
    exe = tmp / "dispatch"
    subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-Wall",
                    "-Wextra", "-Werror", "-Wno-unused-variable", "-DGK3_DISPLAY_IRQ=1",
                    "-DGK3_MAIN=1", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", tmp, "-I", root / "gpu/native", Path(__file__).with_suffix(".cpp"),
                    "-o", exe], check=True)
    subprocess.run([exe], check=True, timeout=20)
