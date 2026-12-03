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

# Drippy for Blender: rain on a surface, scrubbable on the timeline.
#
# A thin shell over drippy_core_py, the engine and the host layer in C++
# (docs/hosts/blender.md): this package moves data between Blender and the
# module and draws the panel; every decision is the module's.

bl_info = {
    "name": "Drippy",
    "author": "Cornelius Dammrich",
    "version": (0, 6, 0),
    "blender": (4, 2, 0),
    "location": "Properties > Object > Drippy",
    "description": "Rain on a surface: drops, streaks, drips and splashes, scrubbable on the timeline.",
    "category": "Object",
}

from . import core_loader, props, ops, manual, panels, frame  # noqa: E402

_MODULES = (props, ops, manual, panels, frame)


def register():
    core_loader.get()   # fail here, with where the core was looked for, not on the first frame
    for m in _MODULES:
        m.register()


def unregister():
    for m in reversed(_MODULES):
        m.unregister()
