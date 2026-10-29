"""Loads and runs a companion program (the code on the Raspberry Pi).

Programs live in ``programs/`` (or any .py file) and define
``async def main(pi) -> str``. Pick one with ``companion.program`` in the
config, ``--program NAME`` on the command line, or from the run_sim.py menu.
"""
from __future__ import annotations

import importlib
import importlib.util
import logging
from pathlib import Path

from .pi_api import PiAPI, PilotTookControl

log = logging.getLogger("sil.pi")
PROGRAMS_DIR = Path(__file__).resolve().parent / "programs"


def list_programs() -> list[tuple[str, str]]:
    """(name, first line of the docstring) for every program in programs/."""
    import ast
    out = []
    for p in sorted(PROGRAMS_DIR.glob("*.py")):
        if p.name.startswith("_"):
            continue
        doc = ast.get_docstring(ast.parse(p.read_text(encoding="utf-8"))) or ""
        out.append((p.stem, doc.splitlines()[0] if doc else ""))
    return out


def load_program(name: str):
    """Return the ``main`` coroutine function of a program (name in programs/ or a .py path)."""
    path = Path(name)
    if path.suffix == ".py" and path.exists():
        spec = importlib.util.spec_from_file_location(f"companion_program_{path.stem}", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    else:
        mod = importlib.import_module(f"components.onboard_computer.programs.{name}")
    if not hasattr(mod, "main"):
        raise AttributeError(f"companion program '{name}' has no async def main(pi)")
    return mod.main


async def run_program(main, pi: PiAPI) -> str:
    """Run a program; if the pilot / a failsafe takes over, wait for the landing."""
    try:
        result = await main(pi)
        return str(result) if result is not None else "done"
    except PilotTookControl:
        await pi.wait_landed()
        return "pilot_control"
    finally:
        pi.stop_tasks()
