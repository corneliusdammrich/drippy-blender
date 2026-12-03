# Drippy - rain on a surface, scrubbable on the timeline.
# Copyright (C) 2026 Cornelius Dammrich
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.
#
# This file is also conveyed by its author, the sole copyright holder,
# under a separate proprietary licence as part of the Drippy plugins for
# Cinema 4D and Houdini. That does not affect your rights under the GPL above.

# Where drippy_core_py comes from: $DRIPPY_CORE_DIR for development, else
# the core the addon carries for this platform and Python, core/win-cp311 for
# Blender 4.2 to 5.0 and core/win-cp313 for 5.1 and later
# (blender/build_module.ps1); on a Mac core/mac-cp311 and core/mac-cp313
# (blender/build_module_mac.sh, Apple Silicon).

import importlib
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
ABI = "cp%d%d" % sys.version_info[:2]
PLATFORM = "mac" if sys.platform == "darwin" else "win"
_core = None


def places():
    found = []
    env = os.environ.get("DRIPPY_CORE_DIR")
    if env:
        found.append(env)
    found.append(os.path.join(HERE, "core", PLATFORM + "-" + ABI))
    return found


def get():
    """The module, loaded once."""
    global _core
    if _core is not None:
        return _core
    for d in places():
        if os.path.isdir(d) and any(n.startswith("drippy_core_py") for n in os.listdir(d)):
            if d not in sys.path:
                sys.path.insert(0, d)
            _core = importlib.import_module("drippy_core_py")
            return _core
    raise ImportError("Drippy: no core for Python %s (looked in %s)" % (ABI, ", ".join(places())))
