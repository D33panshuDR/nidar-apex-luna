"""Generate Python protobuf/gRPC modules for proto/rs/v1 into py/ (package `rs.v1`)."""
from __future__ import annotations

import sys
from pathlib import Path

import grpc_tools
from grpc_tools import protoc

ROOT = Path(__file__).resolve().parent.parent
PROTO = ROOT / "protocol" / "proto"
OUT = ROOT / "py"


def main() -> int:
    files = sorted(str(p.relative_to(PROTO)) for p in (PROTO / "rs" / "v1").glob("*.proto"))
    if not files:
        print("no .proto files found", file=sys.stderr)
        return 1
    well_known = Path(grpc_tools.__file__).parent / "_proto"
    args = ["protoc", f"-I{PROTO}", f"-I{well_known}", f"--python_out={OUT}", f"--grpc_python_out={OUT}",
            f"--pyi_out={OUT}", *files]
    rc = protoc.main(args)
    if rc != 0:
        print(f"protoc failed ({rc})", file=sys.stderr)
        return rc
    for pkg in (OUT / "rs", OUT / "rs" / "v1"):
        (pkg / "__init__.py").touch()
    print(f"generated {len(files)} protos into {OUT / 'rs' / 'v1'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
