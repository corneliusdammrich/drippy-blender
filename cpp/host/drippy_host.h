// Drippy - rain on a surface, scrubbable on the timeline.
// Copyright (C) 2026 Cornelius Dammrich
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.
//
// This file is also conveyed by its author, the sole copyright holder,
// under a separate proprietary licence as part of the Drippy plugins for
// Cinema 4D and Houdini. That does not affect your rights under the GPL above.

// The host layer in one header: what every host of the engine shares
// (cpp/CLAUDE.md, "The host layer"). A host includes this and drippy.h, and
// keeps only its own types, its scene file and its UI.
#pragma once

#include "drippy_host_bake.h"
#include "drippy_host_cache.h"
#include "drippy_host_controls.h"
#include "drippy_host_hooks.h"
#include "drippy_host_input.h"
#include "drippy_host_session.h"
#include "drippy_host_texbake.h"
#include "drippy_host_water.h"
