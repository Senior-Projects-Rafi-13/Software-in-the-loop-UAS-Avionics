"""Configuration loading: base YAML + scenario overrides (deep merge)."""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Any

import yaml

ROOT = Path(__file__).resolve().parent.parent
BASE_CONFIG = ROOT / "config" / "sil_config.yaml"


def deep_merge(base: dict, override: dict) -> dict:
    """Return a copy of ``base`` with ``override`` merged in recursively."""
    out = copy.deepcopy(base)
    for key, val in (override or {}).items():
        if isinstance(val, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], val)
        else:
            out[key] = copy.deepcopy(val)
    return out


def set_dotted(cfg: dict, dotted: str, value: Any) -> None:
    """Set ``a.b.c=value`` style overrides from the command line."""
    keys = dotted.split(".")
    node = cfg
    for k in keys[:-1]:
        node = node.setdefault(k, {})
    node[keys[-1]] = yaml.safe_load(value) if isinstance(value, str) else value


def load_config(scenario: str | Path | None = None, overrides: list[str] | None = None) -> dict:
    with open(BASE_CONFIG, encoding="utf-8-sig") as f:
        cfg = yaml.safe_load(f)
    cfg["scenario"] = {"name": "nominal", "description": "", "events": [], "expect": {}}
    if scenario:
        path = Path(scenario)
        if not path.exists():
            path = ROOT / "scenarios" / f"{scenario}.yaml"
        with open(path, encoding="utf-8-sig") as f:
            scen = yaml.safe_load(f) or {}
        scen_meta = {
            "name": scen.pop("name", path.stem),
            "description": scen.pop("description", ""),
            "events": scen.pop("events", []),
            "expect": scen.pop("expect", {}),
        }
        cfg = deep_merge(cfg, scen)
        cfg["scenario"] = scen_meta
    for item in overrides or []:
        key, _, val = item.partition("=")
        set_dotted(cfg, key.strip(), val.strip())
    return cfg
