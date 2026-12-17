"""Bind to the installed V1 interfaces without modifying the original package."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory

SHARE = Path(get_package_share_directory('warehouse_simulation'))
LIB = Path(get_package_prefix('warehouse_simulation')) / 'lib/warehouse_simulation'
if str(LIB) not in sys.path:
    sys.path.insert(0, str(LIB))


def launch_helpers():
    spec = spec_from_file_location('v1_launch', SHARE / 'launch/_simulation.py')
    helpers = module_from_spec(spec)
    spec.loader.exec_module(helpers)
    return helpers
