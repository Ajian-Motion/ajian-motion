"""Put the body that can be steered and shoved into one script for a game, and write a small game that uses it.

    python build_live.py              local/ajian-live.js and local/crowd.html
"""

import argparse
import base64
import json
from pathlib import Path

from movement.body import body_info
from movement.format import ROOT, read, rig_info

ABOUT = """/* Ajian Motion: a body to steer and to shove, with balance and weight, in one file. Made by build_live.py.
   How to use it: docs/LIVE.md. Everything in it is under the MIT License. {notice}
   This notice has to stay. */
"""


def script():
    parts = [(ROOT / f"runtime/{name}.js").read_text(encoding="utf-8") for name in ("physics", "kernel", "moves", "steps", "reflexes", "live")]
    kernel = 'const KERNEL="%s";' % base64.b64encode((ROOT / "runtime/kernel.wasm").read_bytes()).decode()
    rig = rig_info()
    slot = {j: i for i, j in enumerate(rig["ids"])}
    files = dict(
        body=body_info(),
        gaits=read(ROOT / "model/gaits.json"),
        reflexes=read(ROOT / "model/reflexes.json"),
        names=rig["names"],
        parents=[slot.get(rig["parent"][j], -1) for j in rig["ids"]],
        rest=[[round(v, 5) for v in rig["rest"][j]] for j in rig["ids"]],
    )
    notice = next(line for line in (ROOT / "LICENSE").read_text(encoding="utf-8").splitlines() if line.startswith("Copyright"))
    # Node's own require and module are kept out of the solver, so it runs the same everywhere.
    solver = "function solver(require,module){\n" + "\n;\n".join([kernel, *parts]) + "\n;return {Steps,Reflexes,Live}}"
    door = "\n".join((ROOT / f"runtime/{name}.js").read_text(encoding="utf-8") for name in ("wear", "world"))
    return "\n".join(
        [
            ABOUT.format(notice=notice),
            door,
            "const AjianLive=World(%s,%s);" % (solver, json.dumps(files, separators=(",", ":"), allow_nan=False)),
            "if(typeof module!=='undefined'&&module.exports)module.exports=AjianLive;else globalThis.AjianLive=AjianLive;",
            "",
        ]
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=ROOT / "local", help="The folder to write to")
    folder = p.parse_args().out
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "ajian-live.js").write_text(script(), encoding="utf-8", newline="\n")
    (folder / "crowd.html").write_text((ROOT / "viewer/crowd.html").read_text(encoding="utf-8"), encoding="utf-8", newline="\n")
    print(f"Built {folder / 'ajian-live.js'}, {(folder / 'ajian-live.js').stat().st_size / 1e6:.1f} MB, and crowd.html beside it")
