# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline CPU tests, Hexagon cross-build and checks. Never invokes a DSP."""
import os
import argparse
import tempfile
from pathlib import Path
import re
import shutil
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
TMP: Path
OUT: Path
SRC = "tools/npu/DnkDot4.cpp"
WARN = ["-std=c++17", "-Wall", "-Wextra", "-Werror"]
TARGET = ["--target=hexagon", "-ffreestanding", "-fomit-frame-pointer", "-Oz",
          "-fno-exceptions", "-fno-rtti", "-fno-vectorize", "-fno-slp-vectorize"]
HVX = ["-mhvx", "-mhvx-length=128b"]


def run(*args):
    return subprocess.run(args, check=True, stdout=subprocess.PIPE, text=True).stdout


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def host_tests():
    for kind, opts in [("host", ["-O2"]), ("unoptimized", ["-O0", "-ffp-contract=off"]),
                       ("san", ["-O2", "-fsanitize=address,undefined",
                                "-fno-sanitize-recover=all"])]:
        exe = TMP / (kind + (".exe" if os.name == "nt" else ""))
        run("clang++", *WARN, *opts, "-DDNK_HOST_TEST", SRC,
            "tests/test_dnk_dot4.cpp", "-o", exe)
        print(kind, run(exe).strip())
    run("clang++", *WARN, "-target", "arm64e-apple-macos", "-ffreestanding",
        "-fsyntax-only", "-x", "c++-header", "tools/npu/DnkDot4.h")
    for opts in [["-mv65", *HVX], ["-mv69"], ["-mv73"], ["-mv73", *HVX],
                 ["-mv68", "-mhvx=v65", "-mhvx-length=128b"],
                 ["-mv68", "-mhvx", "-mhvx-length=64b"]]:
        proc = subprocess.run(["clang++", *WARN, *TARGET, *opts, "-fsyntax-only", SRC],
                              stderr=subprocess.PIPE, text=True)
        require(proc.returncode != 0 and ("Only the offline" in proc.stderr or
                                         "This variant requires" in proc.stderr),
                "missing revision/width guard")
    print("arm64e header passed, six incompatible compile targets rejected")


def probe_isa():
    # No project guards here. The intrinsic alone cannot identify the CPU.
    source = ("#include <hexagon_types.h>\n"
              "HVX_Vector probe(HVX_Vector a, HVX_Vector b) {"
              "return Q6_Vw_vrmpy_VbVb(a,b);}\n")
    for arch in (65, 68, 73):
        probe = subprocess.run(["clang++", *TARGET, f"-mv{arch}", *HVX,
                                "-x", "c++", "-S", "-emit-llvm", "-", "-o", "-"],
                               text=True, input=source, capture_output=True, check=True)
        require("@llvm.hexagon.V6.vrmpybv.128B(" in probe.stdout and
                f'"target-cpu"="hexagonv{arch}"' in probe.stdout, "unexpected probe IR")
    print("IR-only intrinsic probe: signed vrmpy exposed on v65/v68/v73")


def check_bitcode(bc, hvx):
    ir = run("clang++", "--target=hexagon", "-S", "-emit-llvm", "-x", "ir", bc, "-o", "-")
    features = re.findall(r'"target-features"="([^"]+)"', ir)
    expected = {"+v68", "-long-calls"}
    if hvx:
        expected.update({"+hvxv68", "+hvx-length128b"})
    require('target triple = "hexagon"' in ir and
            re.findall(r'"target-cpu"="([^"]+)"', ir) == ["hexagonv68"] and
            len(features) == 1 and set(features[0].split(",")) == expected and
            ("@llvm.hexagon.V6.vrmpybv.128B(" in ir) == hvx, "wrong bitcode ISA")


# This installation's llvm-objdump lacks Hexagon. A closed dictionary of
# complete little-endian words covers just the reviewed LLVM 23 packets.
# Includes packet parse bits, register choices, offsets and one duplex word.
# Any changed encoding, unexpected packet or extra instruction needs review.
SCALAR = (
    (0x7800C003, "r3 = #0"),
    (0x75034400, "p0 = cmp.eq(r3,#32)"),
    (0x73016084, "r5:4 = combine(r1,#4)"),
    (0x5D0B3FC6, "r7:6 = combine(r0,#0) ; if (p0.new) jumpr:nt r31"),
    (0x1004C00C, "p0 = cmp.eq(r4,#0) ; if (p0.new) jump:nt 0x28"),
    (0xBFE47FE4, "r4 = add(r4,#-1)"),
    (0x9B074028, "r8 = memb(r7++#1)"),
    (0x9B05C029, "r9 = memb(r5++#1)"),
    (0xEF094806, "r6 += mpyi(r9,r8)"),
    (0x59FFFFF8, "jump 0x10"),
    (0xB0004080, "r0 = add(r0,#4)"),
    (0xB0014081, "r1 = add(r1,#4)"),
    (0xB0034023, "r3 = add(r3,#1)"),
    (0x3B82E306, "memw(r2+r3<<#2) = r6"),
    (0x59FFFFE6, "jump 0x04"),
)
VECTOR = (
    (0x2800C000, "v0 = vmem(r0+#0)"),
    (0x1C014020, "v0.w = vrmpy(v0.b,v1.b)"),
    (0x529F4000, "jumpr r31"),
    (0x28014021, "v1.cur = vmem(r1+#0)"),
    (0x2822C024, "vmem(r2+#0) = v0.new"),
)


def check_code(code, hvx):
    expected = VECTOR if hvx else SCALAR
    require(len(code) == 4 * len(expected), "unexpected code length")
    lines = []
    for i, (word, instruction) in enumerate(expected):
        actual, = struct.unpack_from("<I", code, i * 4)
        require(actual == word, f"unreviewed word {actual:08x} at {i * 4:#x}")
        lines.append(f"{i * 4:04x}  {actual:08x}  {instruction}\n")
    return "".join(lines)


def check_object(obj, hvx):
    header = obj.read_bytes()[:52]
    require(header[:7] == b"\x7fELF\x01\x01\x01" and
            struct.unpack_from("<HH", header, 16) == (1, 164) and
            struct.unpack_from("<I", header, 36) == (0x68,), "expected v68 Hexagon ELF32 LE REL")
    nm = run("llvm-nm", "--format=posix", obj)
    require({tuple(s.split()[:2]) for s in nm.splitlines()} ==
            {("dnk_dot4_v1", "T"), ("dnk_descriptor_v1", "R")}, "unexpected symbols")
    report = run("llvm-readobj", "--relocations", "--arch-specific", "--hex-dump=.text.dnk_dot4_v1",
                 "--hex-dump=.rodata.dnk", obj)
    require(re.findall(r"TagName: arch\s+Value: (\d+)", report) == ["68"],
            "wrong Hexagon architecture attribute")
    require(re.search(r"Relocations \[\s*\]", report), "unexpected relocations")

    def section(name):
        dump = report.split("Hex dump of section '" + name + "':\n")[1].splitlines()
        rows = []
        for row in dump:
            if not row.startswith("0x"):
                break
            rows.append(row[11:46])
        return bytes.fromhex("".join(rows))

    desc = b"DNK4" + bytes([1, 16, 68, 128 if hvx else 0, int(hvx), 32, 4, 2, 1, 4, 128, 0])
    require(section(".rodata.dnk") == desc, "incompatible descriptor")
    code = section(".text.dnk_dot4_v1")
    listing = check_code(code, hvx)
    for i in range(len(code)):
        changed = bytearray(code)
        changed[i] ^= 1
        try:
            check_code(changed, hvx)
        except ValueError:
            continue
        raise ValueError("changed machine code accepted")
    return listing


def negative_objects(obj, hvx):
    # Mutate copies of our own offline outputs. Require the intended failure
    # at each layer, even when the other architecture indicators still match.
    original = obj.read_bytes()
    bad = TMP / "mismatch.o"
    desc = original.index(b"DNK4")
    attr = original.index(b"\x04\x44\x0a\x01") + 1
    for offset, value, why in [
        (36, 68, "expected v68 Hexagon"), (36, 0x73, "expected v68 Hexagon"),
        (attr, 73, "wrong Hexagon architecture attribute"),
        (desc + 4, 2, "incompatible descriptor"),
        (desc + 6, 0x68, "incompatible descriptor"),
        (desc + 6, 73, "incompatible descriptor"),
        (desc + 7, 0 if hvx else 128, "incompatible descriptor"),
    ]:
        data = bytearray(original)
        data[offset] = value
        bad.write_bytes(data)
        try:
            check_object(bad, hvx)
        except ValueError as error:
            require(why in str(error), f"unexpected rejection: {error}")
            continue
        raise ValueError(f"accepted inconsistent object at {offset}")
    # A fully valid descriptor for the other variant must still fail code review.
    data = bytearray(original)
    data[desc + 7:desc + 9] = bytes([0, 0] if hvx else [128, 1])
    bad.write_bytes(data)
    try:
        check_object(bad, not hvx)
    except ValueError as error:
        require("unexpected code length" in str(error), "wrong variant rejection")
        return
    raise ValueError("accepted swapped scalar/HVX descriptor")


def build(hvx, lld, objdump):
    name = "dot4_v68_" + ("hvx128" if hvx else "scalar")
    obj, bc = TMP / (name + ".o"), TMP / (name + ".bc")
    flags = [*WARN, *TARGET, "-mv68", *(HVX if hvx else [])]
    run("clang++", *flags, "-emit-llvm", "-c", SRC, "-o", bc)
    check_bitcode(bc, hvx)
    run(lld, "-flavor", "gnu", "-r", "--lto-O2", "-o", obj, bc)
    run(lld, "-flavor", "gnu", "-r", "--lto-O2", "--lto-emit-asm", "-o", TMP / name, bc)
    asm = (TMP / (name + ".lto.s")).read_text()
    require(re.search(r"\.attribute\s+4,\s*68\b", asm), "wrong assembly revision")
    require(("vrmpy(v0.b,v1.b)" if hvx else "mpyi(r9,r8)") in asm, "wrong arithmetic")
    listing = check_object(obj, hvx)
    negative_objects(obj, hvx)
    if objdump:
        extra = ["--mattr=+hvxv68,+hvx-length128b"] if hvx else []
        listing = run("llvm-objdump", "-d", "--mcpu=hexagonv68", *extra, obj)
        require("<unknown>" not in listing and ("vrmpy" if hvx else "mpyi") in listing,
                "llvm-objdump could not decode kernel")
    shutil.copyfile(obj, OUT / obj.name)
    (OUT / (name + ".s")).write_text(asm, encoding="utf-8")
    (OUT / (name + ".dis")).write_text(listing, encoding="utf-8")
    print(name, "IR, ELF attributes, ABI, symbols, machine words and 8 bad objects passed")


def main():
    global TMP, OUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new directory for checked objects")
    args = parser.parse_args()
    OUT = args.out.resolve()
    OUT.mkdir()
    with tempfile.TemporaryDirectory() as scratch:
        TMP = Path(scratch)
        verify()


def verify():
    os.chdir(ROOT)
    os.environ.update(TMP=str(TMP), TEMP=str(TMP), TMPDIR=str(TMP))
    host_tests()
    probe_isa()
    lld = os.environ.get("DNK_LLD") or shutil.which("rust-lld")
    if not lld:
        rustc = Path(run("rustc", "--print", "target-libdir").strip())
        lld = rustc.parent / "bin" / ("rust-lld.exe" if os.name == "nt" else "rust-lld")
    objdump = "hexagon" in run("llvm-objdump", "--version").lower()
    print("Disassembly:", "llvm-objdump + exact words" if objdump else "exact-word subset only")
    for hvx in [False, True]:
        build(hvx, lld, objdump)
    print("Offline only. No DSP execution.")


if __name__ == "__main__":
    main()
