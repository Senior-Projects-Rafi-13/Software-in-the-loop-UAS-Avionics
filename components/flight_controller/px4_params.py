"""Read config/px4_sil.params (NAME VALUE TYPE # comment)."""
from __future__ import annotations

from pathlib import Path


def load_params(path: str | Path) -> list[tuple[str, float, str]]:
    out = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        name, value, typ = line.split()[:3]
        out.append((name, int(value) if typ == "int" else float(value), typ))
    return out
