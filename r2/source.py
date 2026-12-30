"""Verify the exported tree and restore unchanged, pinned upstream data."""
import hashlib
import json
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT / "driver"
URL = "https://github.com/gaokun3/macos.git"


def verify(path, body, expected):
    if hashlib.sha256(body).hexdigest() != expected[0]:
        raise ValueError("source mismatch: " + path)


def main():
    meta = json.loads((ROOT / "r2/source.json").read_bytes())
    for rev in (meta["sha"], meta["upstream"]):
        if not re.fullmatch("[0-9a-f]{40}", rev):
            raise ValueError("invalid source revision")
    sources, missing = meta["source"], set(meta["restore"])
    here = {p.relative_to(DRIVER).as_posix() for p in DRIVER.rglob("*") if p.is_file()}
    if here != set(sources) - missing or not missing <= set(sources):
        raise ValueError("unexpected files or incomplete driver tree")
    for name in sorted(here):
        path = DRIVER / name
        if path.is_symlink():
            raise ValueError("symlink in driver tree")
        verify(name, path.read_bytes(), sources[name])
    with tempfile.TemporaryDirectory() as temp:
        def git(*args):
            return subprocess.check_output(["git", "-C", temp, *args])
        git("init", "-q")
        git("fetch", "--quiet", "--no-tags", "--depth=1", URL, meta["upstream"])
        for name in sorted(missing):
            path = DRIVER / name
            if not (name.startswith("firmware/") or
                    (name.startswith("tests/fixtures/iris/") and name.endswith(".au"))):
                raise ValueError("unexpected data file")
            if ".." in path.parts or not path.resolve().is_relative_to(DRIVER):
                raise ValueError("invalid data path")
            body = git("show", meta["upstream"] + ":" + name)
            verify(name, body, sources[name])
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as f:
                f.write(body)
    print(meta["sha"])


if __name__ == "__main__":
    main()
