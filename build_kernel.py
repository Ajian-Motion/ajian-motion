"""Compile runtime/kernel.c to runtime/kernel.wasm. Only needed after a change to the C file. The result remembers from
which text it was made, so that a test can tell when this was forgotten.

    python build_kernel.py            any clang that knows wasm32, with wasm-ld beside it (LLVM 16 or later)
"""

import hashlib
import os
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
FLAGS = "--target=wasm32 -O3 -msimd128 -mbulk-memory -mnontrapping-fptoint -ffp-contract=off -nostdlib -Wall -Wextra"
LINK = "-Wl,--no-entry -Wl,-z,stack-size=262144 -Wl,--strip-all"


def compiler():
    for name in (os.environ.get("AJIAN_CLANG"), "/opt/homebrew/opt/llvm/bin/clang", "/usr/lib/llvm/bin/clang", shutil.which("clang")):
        if name and Path(name).exists():
            known = subprocess.run([name, "--print-targets"], capture_output=True, text=True).stdout
            if "wasm32" in known:
                return name
    raise SystemExit("No clang that knows wasm32 was found. Name one in AJIAN_CLANG")


def source():
    """A fingerprint of the C file, the same with any line endings."""
    return hashlib.sha256((HERE / "runtime" / "kernel.c").read_bytes().replace(b"\r\n", b"\n")).hexdigest().encode()


if __name__ == "__main__":
    out = HERE / "runtime" / "kernel.wasm"
    subprocess.run([compiler(), *FLAGS.split(), *LINK.split(), "-o", str(out), str(HERE / "runtime" / "kernel.c")], check=True)
    # A section of its own, which every WebAssembly engine skips: id 0, length, name, text.
    name, mark = b"source", source()
    out.write_bytes(out.read_bytes() + bytes([0, 1 + len(name) + len(mark), len(name)]) + name + mark)
    print(f"Built {out.relative_to(HERE)}, {out.stat().st_size} bytes")
