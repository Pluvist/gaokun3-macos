# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Offline Windows CPU fixture. Use trusted local Mesa sources, Python -I -B and clang-mingw."""
import argparse
import ast
from enum import Enum
import hashlib
from io import StringIO
import os
from pathlib import Path
import re
import subprocess
import tempfile
from types import SimpleNamespace
import xml.etree.ElementTree as ET


def read(path):
    return path.read_text(encoding="utf-8")


def put(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(data, encoding="utf-8")


def one(items):
    result, = items
    return result


def enum_header(xml, name):
    enum = one(ET.parse(xml).iterfind(f".//{{*}}enum[@name='{name}']"))
    entries = [v.get("name") + "=" + v.get("value") for v in enum.findall("{*}value")]
    return "#pragma once\nenum " + name + " {" + ", ".join(entries) + "};\n"


def execute_nodes(nodes, namespace):
    # Only use definitions from the local generator, without importing Mako or building Mesa.
    exec(compile(ast.Module(nodes, type_ignores=[]), "<Mesa generator subset>", "exec"), namespace)


def device(common, out):
    script = ast.parse(read(common / "freedreno_dev_info.py"))
    defs = [n for n in script.body if isinstance(n, (ast.ClassDef, ast.FunctionDef))
            and n.name in {"CHIP", "CCUColorCacheFraction", "State", "add_gpus", "GPUId",
                           "Struct", "GPUInfo", "A6xxGPUInfo", "GPUProps"}]
    ns = {"Enum": Enum}
    execute_nodes(defs, ns)
    ns["s"] = ns["State"]()
    db = ast.parse(read(common / "freedreno_devices.py"))
    templates = [n for n in db.body if isinstance(n, ast.Assign)
                 and getattr(n.targets[0], "id", "") in ("a6xx_base", "a6xx_gen4")]
    a690 = one(n for n in db.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)
               and ast.unparse(n.value.func) == "add_gpus" and "GPUId(690)" in ast.unparse(n.value.args[0]))
    # Raw register writes are unused by the CPU layout functions and require generated A6XXRegs.
    info = a690.value.args[1]
    info.keywords = [k for k in info.keywords if k.arg != "raw_magic_regs"]
    execute_nodes([*templates, a690], ns)
    state = ns["s"]
    entry = one(state.gpu_infos)
    if entry.chip != 6 or entry.highest_bank_bit != 16 or entry.num_ccu != entry.num_sp_cores:
        raise ValueError("unexpected Mesa FD690 profile")
    # These are two names for the same union field in freedreno_dev_info.h.
    del entry.num_ccu
    rows = "".join(f'  {{ {{ {dev.gpu_id}, {dev.chip_id:#x} }}, "{dev.name}", &profile }},\n'
                   for dev in state.gpus)
    put(out / "freedreno_devices.h", "#define True true\n#define False false\n"
        + f"static const struct fd_dev_info profile = {entry};\n"
        + "static const struct fd_dev_rec fd_dev_recs[] = {\n" + rows + "};\n")
    # Preserve the actual match and lookup code, omit the environment-based override API.
    lookup, _ = read(common / "freedreno_dev_info.c").split("\nstruct fd_dev_info\nfd_dev_info(")
    put(out / "lookup.c", lookup)
    print(f"Mesa FD690 records={len(state.gpus)} chip={entry.chip} HBB={entry.highest_bank_bit}")


def formats(fmt, out):
    # Only the scalar YAML fields used by the enum generator and these two plain layouts.
    entries = {}
    for record in re.split(r"(?m)^- name: ", read(fmt / "u_format.yaml"))[1:]:
        name = record.splitlines()[0].split()[0]
        fields = dict(re.findall(r"(?m)^  (\w+): +([^#\n]+)", record))
        entries[name] = fields
    formats = [SimpleNamespace(name="PIPE_FORMAT_" + n, layout=f.get("layout", "").strip(),
                               colorspace=f.get("colorspace", "").strip()) for n, f in entries.items()]
    header = StringIO()
    ns = {"sys": SimpleNamespace(stdout3=header)}
    script = ast.parse(read(fmt / "u_format_table.py"))
    execute_nodes([n for n in script.body if isinstance(n, ast.FunctionDef) and
                   (n.name.startswith("collect_") or n.name.startswith("write_format_enum"))], ns)
    ns["write_format_enum"](formats)
    for name, fields in entries.items():
        if "alias" in fields:
            header.write(f"#define PIPE_FORMAT_{fields['alias'].strip()} PIPE_FORMAT_{name}\n")
    put(out / "util/format/u_format_gen.h", "#pragma once\n" + header.getvalue())
    source = ['#include "util/format/u_format.h"', '#include <stdlib.h>',
              'const struct util_format_description *util_format_description(enum pipe_format fmt) {',
              '  switch (fmt) {']
    for name in ("B8G8R8A8_UNORM", "R8G8B8A8_UNORM"):
        f = entries[name]
        block = tuple(map(int, re.findall(r"\d+", f["block"])))
        channels = re.findall(r"UN(\d+)", f["channels"])
        if (f["layout"], f["colorspace"], block, channels) != ("plain", "RGB", (1, 1, 1), ["8"] * 4):
            raise ValueError(f"unexpected format {name}")
        source += [f"  case PIPE_FORMAT_{name}: {{",
                   "    static const struct util_format_description d = {",
                   f'      .format=PIPE_FORMAT_{name}, .name="PIPE_FORMAT_{name}", .short_name="{name.lower()}",',
                   f"      .block={{.width={block[0]}, .height={block[1]}, .depth={block[2]}, .bits={sum(map(int, channels))}}},",
                   f"      .layout=UTIL_FORMAT_LAYOUT_PLAIN, .nr_channels={len(channels)}, .colorspace=UTIL_FORMAT_COLORSPACE_RGB,",
                   "    }; return &d; }"]
    source += ["  default: abort();", "  }", "}"]
    put(out / "formats.c", "\n".join(source) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for key in ("root", "mesa", "llvm", "out"):
        ap.add_argument("--" + key, type=lambda p: Path(p).resolve(), required=True)
    args = ap.parse_args()
    out, mesa, llvm = args.out, args.mesa, args.llvm
    fd = mesa / "src/freedreno"
    test = args.root / "tests/ubwc4_dpu8_rot_host.cpp"
    extra = Path(__file__).resolve().with_name("ubwc4_windows_geometry.cpp")
    out.mkdir(exist_ok=True, parents=True)
    inputs = {test, extra, Path(__file__).resolve(), fd / "fdl/fd6_layout.c", fd / "fdl/freedreno_layout.c",
              fd / "fdl/fd6_tiled_memcpy.cc", fd / "fdl/freedreno_layout.h", fd / "common/freedreno_dev_info.c",
              fd / "common/freedreno_dev_info.py", fd / "common/freedreno_devices.py",
              fd / "common/freedreno_dev_info.h", fd / "registers/adreno/adreno_common.xml",
              fd / "registers/adreno/a6xx_enums.xml", mesa / "src/util/format/u_format.h",
              mesa / "src/util/format/u_format.yaml", mesa / "src/util/format/u_format_table.py"}
    pending = [test]
    while pending:
        source = pending.pop()
        for inc in re.findall(r'(?m)^#include "([^"]+)"', read(source)):
            path = (source.parent / inc).resolve()
            if path.is_relative_to(args.root) and path.is_file() and path not in inputs:
                inputs.add(path)
                pending.append(path)
    inputs.add(args.root / "gpu/display/GaokunUbwc4Layout.h")

    def manifest():
        return "".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.as_posix()}\n" for p in sorted(inputs))

    baseline = manifest()
    put(out / "inputs.sha256", baseline)
    env = dict(os.environ, TMP=str(out), TEMP=str(out), PATH=str(llvm) + os.pathsep + os.environ["PATH"])

    def run(argv):
        print(">", subprocess.list2cmdline([str(a) for a in argv]), flush=True)
        subprocess.run(argv, check=True, cwd=out, env=env)

    # Never add a reused output directory to the include path. A stale GPU or
    # Mesa header there could otherwise override the exact inputs hashed above.
    generated = Path(tempfile.mkdtemp(prefix="generated-", dir=out))
    put(out / "generated_dir.txt", generated.name + "\n")
    device(fd / "common", generated)
    formats(mesa / "src/util/format", generated)
    for file, enum in [("adreno_common", "chip"), ("a6xx_enums", "a6xx_tile_mode")]:
        put(generated / (file + ".xml.h"), enum_header(fd / "registers/adreno" / (file + ".xml"), enum))
    put(generated / "adreno_pm4.xml.h", "/* No PM4 symbols consumed by FDL. */\n")
    put(generated / "fd6_hw.h", '#include "a6xx_enums.xml.h"\n')
    cc, cxx = llvm / "clang.exe", llvm / "clang++.exe"
    run([cxx, "--version"])
    flags = ["-O1", "-g", "-UNDEBUG", "-DMESA_DEBUG=0", "-DHAVE_FUNC_ATTRIBUTE_PACKED=1",
             "-DHAVE_STRUCT_TIMESPEC=1", "-DHAVE_PTHREAD=1", "-DHAVE___BUILTIN_FFS=1", "-DHAVE___BUILTIN_CLZ=1",
             "-DHAVE___BUILTIN_CTZ=1", "-DHAVE___BUILTIN_POPCOUNT=1"]
    flags += ["-I" + str(p) for p in [generated, mesa / "src", mesa / "include", fd, fd / "common"]]
    sanitizers = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"]
    objects = []
    for src in [fd / "fdl/fd6_layout.c", fd / "fdl/freedreno_layout.c", fd / "fdl/fd6_tiled_memcpy.cc",
                generated / "lookup.c", generated / "formats.c", test]:
        driver = [cc, "-std=gnu11"] if src.suffix == ".c" else [cxx, "-std=c++17", "-include", "type_traits"]
        obj = src.stem + ".o"
        run([*driver, *flags, *sanitizers, "-MMD", "-c", src, "-o", obj])
        objects.append(obj)
    exe = out / "rot.exe"
    run([cxx, *objects, *sanitizers, "-Wl,--threads=1", "-o", exe])
    run([exe])
    run([cxx, "-std=c++17", "-include", "type_traits", *flags, *sanitizers, "-I" + str(args.root),
         "-MMD", "-c", extra, "-o", "geometry.o"])
    run([cxx, *objects[:-1], "geometry.o", *sanitizers, "-Wl,--threads=1", "-o", "geometry.exe"])
    run([out / "geometry.exe"])
    if manifest() != baseline:
        raise RuntimeError("input drift during build/test, rerun with a stable source tree")
    print(f"PASS stable input hashes ({len(inputs)} files)")


if __name__ == "__main__":
    main()
