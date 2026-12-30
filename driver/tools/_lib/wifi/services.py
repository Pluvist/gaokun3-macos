"""Build the Tab S8 macOS services with the same module revision as the driver."""
import ctypes
import hashlib
import os
import plistlib
import re
import shutil
import struct
import subprocess as sp
import sys
import uuid
from pathlib import Path
from tempfile import TemporaryDirectory

from .upstream import ROOT, export
from .ath11k import MODULE, MODULE_REV, require

TRUST = "Wifi.trustcache"
SUPPLICANT = "unixnu-wpa_supplicant"
ABSENT = "unixnu-absentd"
CONFIG = "gaokun-wpa.conf"
LABEL = "org.gaokun3.wifi.supplicant"
PLIST = LABEL + ".plist"
FILES = (ABSENT, SUPPLICANT, CONFIG, PLIST, TRUST)
UNIXNU = ROOT / ".build/src/UniXNU"
USR = "/Library/Gaokun3/"


# #15211 installed these files with an exclusive, byte-identical update
# policy. The linker hashes temporary build paths into LC_UUID even when
# stripped text and data are identical. Keep the identity of this one build
# before signing, then require the complete signed image, including its UUID.
SUPPLICANT_UUID = "7db04733-3063-3558-a18c-8b448980f3f0"
SERVICE_SHA256 = {
    SUPPLICANT: "021f5d9c529c519aa66d555e27efd32093fda0a0e914474ede3f09729e0f642f",
    ABSENT: "e94b15899b397a1ffa5228d5b0ca46b322d0a062d788e7861afe60ab9efd6021",
}

# The 26C62 internal backup is a different signed pair from #15211.
# Keep its source pin, programs, public templates and trust entry inseparable.
REUSE_MODULE_REV = "61c3fac122ccfdc54c4adc70eae93c545918928c"
REUSE_TRUST = "ccfa39ce961818f3481d362a2cb6ed2b4e0cd3ddcb4592b1de572ea8329e700b"
REUSE_SERVICES = {
    SUPPLICANT: (763856, SUPPLICANT_UUID, "46f3a0f3c1b9ae0a001c094e33c181fe5d440edbc08103e3b160e665bde9b2f0"),
    ABSENT: (53680, "fa3eeff1-602a-3a4a-93f4-f3710e7c60e2", "1e2a8ad62bd959dbb9b54bebf4b3b02818cab29188163b8213d945facb74a99d"),
}
REUSE_TEMPLATES = {
    CONFIG: "e9c9e9cbef32ebce39046df848cfeb29ac00e96511b31c422d47763a5312532f",
    PLIST: "4278953e5e1a2e1ddb4308870082eb0a52b0adda7f992b61a4ed2749987b85e7",
}


def stable_uuid(exe):
    from osk import image_uuid
    code = exe.read_bytes()
    old = uuid.UUID(image_uuid(code)).bytes
    cmd = struct.pack("<II", 0x1B, 24)
    end = 32 + struct.unpack_from("<I", code, 20)[0]
    header = code[:end]
    require(header.count(cmd + old) == 1, "unexpected supplicant load commands")
    exe.write_bytes(header.replace(cmd + old, cmd + uuid.UUID(SUPPLICANT_UUID).bytes) + code[end:])


def check_installed_services(out):
    for name, expected in SERVICE_SHA256.items():
        signed(out / name)
        if os.environ.get("GK3_PIN_SERVICES") == "1":
            require(hashlib.sha256((out/name).read_bytes()).hexdigest() == expected,
                    f"{name} differs from #15211. A service migration requires separate review.")


def payloads():
    return {
        CONFIG: b"ap_scan=1\n",
        PLIST: plistlib.dumps(dict(Label=LABEL, ProgramArguments=[
            USR+SUPPLICANT, "-Dsheng", "-ien0", "-c"+USR+CONFIG, "-q", "-s"],
            RunAtLoad=True, KeepAlive=True, ThrottleInterval=15,
            StandardOutPath="/dev/null", StandardErrorPath="/dev/null")),
    }


def reuse_services(out, work):
    """Only accept the original signed programs. Never import a live network config."""
    import osk
    source = Path(os.environ["GK3_WIFI_SERVICES"])
    require(os.environ.get("GK3_PIN_SERVICES") != "1", "conflicting #15211 and 26C62 service pins")
    require(source.is_absolute() and source.is_dir() and not source.is_symlink(),
            "invalid Wi-Fi reuse directory")
    require(MODULE_REV == REUSE_MODULE_REV and
            hashlib.sha256((out / osk.EXE).read_bytes()).hexdigest() == osk.REUSE_SHA256 and
            hashlib.sha256((out / osk.PLIST).read_bytes()).hexdigest() == osk.REUSE_PLIST,
            "26C62 Wi-Fi reuse requires the matching driver and keyboard")
    require({n: hashlib.sha256(d).hexdigest() for n, d in payloads().items()} == REUSE_TEMPLATES,
            "26C62 Wi-Fi template drift")
    programs = {}
    for name, (size, identity, digest) in REUSE_SERVICES.items():
        path = source / name
        require(path.is_file() and not path.is_symlink() and path.stat().st_size == size,
                f"invalid Wi-Fi reuse path for {name}")
        code = path.read_bytes()
        require(hashlib.sha256(code).hexdigest() == digest and osk.image_uuid(code) == identity,
                f"unknown 26C62 Wi-Fi executable {name}")
        programs[name] = code
    for name, code in programs.items():
        (work / name).write_bytes(code)
        (work / name).chmod(0o700)


def signed(path):
    sp.run(["codesign", "--verify", "--strict", path], check=True)
    info = sp.check_output(["codesign", "-dvvv", path], stderr=sp.STDOUT, text=True)
    cd = re.search(r"^CDHash=([0-9a-f]{40})$", info, re.M)
    require("thin (arm64e)" in info and cd and "Signature=adhoc" in info, "invalid Wi-Fi signature")
    return cd[1]


def compress(data):
    # /usr/include/compression.h and osfmk/vm/lz4.c use raw, unframed blocks.
    codec = ctypes.CDLL("/usr/lib/libcompression.dylib")
    packed = ctypes.create_string_buffer(len(data))
    original = ctypes.create_string_buffer(len(data) + 1)
    def run(fn, target, source):
        fn.argtypes = (ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t,
                       ctypes.c_void_p, ctypes.c_int)
        fn.restype = ctypes.c_size_t
        return fn(target, len(target), source, len(source), None, 0x101)
    size = run(codec.compression_encode_buffer, packed, data)
    block = packed.raw[:size]
    require(0 < size < len(data) < 2**21 and
            run(codec.compression_decode_buffer, original, block) == len(data) and
            original.raw[:-1] == data, "invalid LZ4 Wi-Fi package")
    return block


def validate(out, kernel=None):
    from desktop_addon import modules
    from osk import TRUST as base
    for name, expected in payloads().items():
        require((out/name).read_bytes()==expected, "unexpected Wi-Fi service configuration")
    hashes = sorted(signed(out/name) for name in FILES[:2])
    original = modules((out/base).read_bytes())
    cache = modules((out/TRUST).read_bytes())
    require(cache[:-1] == original and struct.unpack_from("<I16xI",cache[-1]) == (2,2)
            and cache[-1][24:]==b"".join(bytes.fromhex(cd)+bytes([2,0,0,0]) for cd in hashes),
            "wrong service trust modules")
    if "GK3_WIFI_SERVICES" in os.environ:
        require(hashlib.sha256(cache[-1]).hexdigest() == REUSE_TRUST and
                all(hashlib.sha256((out / n).read_bytes()).hexdigest() == pin
                    for n, (_, _, pin) in REUSE_SERVICES.items()),
                "26C62 Wi-Fi service or module drift")
    if kernel:
        image = Path(kernel).read_bytes()
        raw = (out / SUPPLICANT).read_bytes()
        require(compress(raw) in image and hashlib.sha256(raw).digest() in image and
                all((out/f).read_bytes() in image for f in (ABSENT, CONFIG, PLIST)),
                "Wi-Fi service payload drift")
    print("Verified ath11k supplicant, absentd, launch job and two scoped trust entries")


def stage(out):
    from osk import TRUST as base
    with TemporaryDirectory(dir=out) as tmp:
        t = Path(tmp)
        if "GK3_WIFI_SERVICES" in os.environ:
            reuse_services(out, t)
        else:
            mod = t/"module"
            export(MODULE,MODULE_REV,mod)
            (mod/"deps").symlink_to(MODULE/"deps",target_is_directory=True)
            sp.run([sys.executable,"-B","tools/build-supplicant.py","--target","macos"],cwd=mod,check=True)
            shutil.copyfile(mod/"out/wpa-macos/bin/wpa_supplicant",t/SUPPLICANT)
            sp.run(["strip","-x",t/SUPPLICANT],check=True)
            stable_uuid(t/SUPPLICANT)
            sp.run(["codesign","--force","--sign","-","--pagesize","4096","--identifier",
                    "org.unixnu.wifi.supplicant","--timestamp=none",t/SUPPLICANT],check=True)
            sp.run([sys.executable,"-B",UNIXNU/"scripts/absent-service/build.py",t,"macos27"],check=True)
            shutil.move(t/"bin"/ABSENT,t/ABSENT)
        check_installed_services(t)
        for name,data in payloads().items():
            (t/name).write_bytes(data)
        shutil.copyfile(out/base,t/base)
        sp.run([sys.executable,"-B",UNIXNU/"scripts/trust-append-module.py",t/base,t/TRUST,
                signed(t/SUPPLICANT),signed(t/ABSENT)],check=True)
        validate(t)
        header=t/"GaokunWifiServices.h"
        with header.open("w") as f:
            for i,name in enumerate(FILES[:-1]):
                data=(t/name).read_bytes()
                print("wifi payload",name,len(data),hashlib.sha256(data).hexdigest())
                section = "__DATA,__const"
                if name == SUPPLICANT:
                    digest = ",".join(map(str, hashlib.sha256(data).digest()))
                    f.write(f"static const uint8_t wifiDigest[32]={{{digest}}};\n")
                    f.write(f"static constexpr size_t wifiBytes={len(data)};\n")
                    data = compress(data)
                    section = "__DATA,__data"
                f.write(f'static const uint8_t wifiPayload{i}[] '
                        f'__attribute__((section("{section}")))={{\n')
                for k in range(0,len(data),32):
                    f.write(",".join(map(str,data[k:k+32]))+",\n")
                f.write("};\n")
        for name in (*FILES,header.name):
            (t/name).replace(out/name)
