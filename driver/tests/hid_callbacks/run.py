# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the actual GaokunCoverIf lifecycle without a device after make fetch."""
from pathlib import Path
import os
import re
import subprocess
import tempfile
import tomllib

HERE = Path(__file__).resolve().parent
UP = HERE.parents[1]
N = Path("board/gaokun3/native")
BOARD = N / "GaokunBoardHid.cpp"


def read(path, repo, rev):
    return subprocess.check_output(["git", "-C", repo, "show", f"{rev}:{path}"]).decode()


def section(source, start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]


def write(path, text):
    path.write_text(text, encoding="utf-8", newline="\n")


def check_descriptor(keyboard):
    """Parse the exact preprocessed pointer variant used by board_drivers."""
    source = "#define NATIVE_COVER_POINTER 1\n" + section(
        keyboard, "#define FINGER ", "[[maybe_unused]] constexpr uint8_t kKeyboardId")
    body = subprocess.check_output([os.environ.get("CXX", "clang++"), "-E", "-P", "-x", "c++", "-"],
                                   input=source, text=True)
    data = section(body.split("kDescriptor[]", 1)[1], "{", "}")
    raw = bytes(int(value.strip(), 0) for value in data[1:].split(",") if value.strip())
    assert len(raw) == 179
    depth, index, ends, reports = 0, 0, [], []
    while index < len(raw):
        tag = raw[index]
        assert tag != 0xfe
        index += 1 + (0, 1, 2, 4)[tag & 3]
        assert index <= len(raw)
        if tag == 0xa1:
            depth += 1
        elif tag == 0xc0:
            depth -= 1
            assert depth >= 0
            if not depth:
                ends.append(index)
        elif tag == 0x85:
            reports.append(raw[index - 1])
    assert depth == 0 and reports == [5, 6, 0x1a]
    driver = (UP / BOARD).read_text(encoding="utf8")
    size = int(re.search(r"keyboardOnly\s*\?\s*(\d+)\s*:\s*sizeof\(smartCoverDescriptor\)", driver)[1])
    assert ends == [65, size, len(raw)], (size, ends)
    print("PASS cover HID collection boundaries", ends, "reports", reports)


def prepare(tmp):
    # Use the same pure pointer codec slice as tools/_lib/board_drivers.py.
    pins = tomllib.loads((UP / "pins/sources.lock.toml").read_text(encoding="utf8"))
    sheng = UP / ".build/src/UniXNU-sheng"
    pin = pins["kernel_src"]["UniXNU/UniXNU-sheng"]["commit"]
    codec = read("package/Wn8030.c", sheng, pin)
    keyboard = read("package/KeyboardCover.cpp", sheng, pin)
    check_descriptor(keyboard)
    consumer = section(keyboard, "0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x06,", "0xc0,")
    write(tmp / "consumer.inc", "constexpr uint8_t consumerFixture[]={" + consumer + "0xc0};\n")
    put = next(s for s in codec.splitlines() if s.startswith("static void put_le16("))
    write(tmp / "Wn8030.h", read("package/Wn8030.h", sheng, pin))
    write(tmp / "pointer.inc", put + "\n" + codec[codec.index("#define WN8030_SCROLL_COUNTS "):])


def generate(tmp):
    src = (UP / BOARD).read_text(encoding="utf-8")
    write(tmp / "types.inc", section(src, "struct __attribute__((packed)) Request", 'extern "C"') +
          section(src, "typedef void (*UsbCompAction)", "// Exact nonvirtual"))
    mt = section(src, "class GaokunTrackpad final:", "OSDefineMetaClassAndStructors(GaokunTrackpad,")
    write(tmp / "mtstate.inc", section(mt, "    gkpad::Features features", "public:"))
    write(tmp / "mtframe.inc", section(mt, "    void frame(", "    static GaokunTrackpad *make"))
    device = section(src, "IOService *coverDevice(", "bool isCover(") if "IOService *coverDevice(" in src else ""
    write(tmp / "bindings.inc", section(src, "unsigned bound,", "bool prop(") + device)
    write(tmp / "frame.inc", section(src, "    void frame(const uint8_t *bytes", "    static GaokunStylus *make"))
    write(tmp / "send.inc", section(src, "    bool send(const uint8_t *b,", "    static void buttons("))
    # All GaokunCoverIf methods, including start/configure/wake/stop/free.
    cover = section(src, "class GaokunCoverIf final:", "OSDefineMetaClassAndStructors(GaokunCoverIf,")
    dma = '__asm__ volatile("dmb oshld" ::: "memory");'
    assert cover.count(dma) == 2
    stats = src[src.index('extern "C" void gaokun_hid_stats(char *s,size_t n) {'):]
    write(tmp / "cover.inc", cover.replace(dma, "/* host memory, no DMA */") + stats)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as directory:
        tmp = Path(directory)
        prepare(tmp)
        generate(tmp)
        for test in ("callbacks", "lifetime", "if0"):
            exe = tmp / (test+".exe")
            subprocess.run([os.environ.get("CXX", "clang++"), "-std=c++17", "-O1", "-g",
                            "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti",
                            "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                            "-I", tmp, "-I", UP / N, HERE / (test+".cpp"), "-o", exe], check=True)
            subprocess.run([exe], check=True, timeout=25)
