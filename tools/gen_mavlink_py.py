"""Generate the Python MAVLink module for the rescueswarm dialect into shared/py/rs_common/dialect/."""
from __future__ import annotations

import sys
from pathlib import Path

from pymavlink.generator import mavgen

ROOT = Path(__file__).resolve().parent.parent
XML = ROOT / "protocol" / "mavlink" / "message_definitions" / "rescueswarm.xml"
OUT = ROOT / "shared" / "py" / "rs_common" / "dialect"


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    opts = mavgen.Opts(output=str(OUT / "rescueswarm.py"), wire_protocol="2.0", language="Python3",
                       validate=True, strict_units=False)
    if not mavgen.mavgen(opts, [str(XML)]):
        print("mavgen failed", file=sys.stderr)
        return 1
    (OUT / "__init__.py").write_text('"""Generated MAVLink dialect (tools/gen_mavlink_py.py). Do not edit."""\n')
    print(f"generated {OUT / 'rescueswarm.py'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
