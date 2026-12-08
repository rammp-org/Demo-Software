"""
Load modules from the ROS driver package (rammp_prototype_driver).

Loaded by file path so the GUI uses the source-tree copies without the ROS
workspace sourced; falls back to the installed package otherwise.
"""

import importlib
import importlib.util
import sys
from pathlib import Path

DRIVER_PACKAGE_DIR = (
    Path(__file__).resolve().parents[2]
    / "rammp_prototype_driver"
    / "rammp_prototype_driver"
)

_loaded = {}


def load_driver_module(name: str):
    """Return the driver module `name` (e.g. "curb_height_model"), loading it once."""
    if name not in _loaded:
        path = DRIVER_PACKAGE_DIR / f"{name}.py"
        if path.is_file():
            spec = importlib.util.spec_from_file_location(name, path)
            module = importlib.util.module_from_spec(spec)
            # dataclasses look the defining module up in sys.modules
            sys.modules[spec.name] = module
            try:
                spec.loader.exec_module(module)
            except Exception:
                sys.modules.pop(spec.name, None)
                raise
        else:
            module = importlib.import_module(f"rammp_prototype_driver.{name}")
        _loaded[name] = module
    return _loaded[name]
