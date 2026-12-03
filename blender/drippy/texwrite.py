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

# The image files of Bake Textures, written through OpenImageIO, which
# Blender 4.2 and later carry: Blender's own images may be touched from its
# main thread only, and the bake writes several files at once from threads
# of its own. Numpy and OpenImageIO only, no bpy, so a check outside
# Blender writes with the very same code.

import os

import numpy as np


def write(path, fmt, depth, data, compression="zip"):
    """One map's image: `data` (size, size, channels) floats with row 0 at
    the bottom, written as it is, with no gamma; values outside 0 to 1 are
    clamped below 32 bit; an EXR compressed by `compression`, OpenEXR's name
    for it. None, or why it could not be written. Called on the bake's
    threads. The format is the file's extension, which the host layer names
    from its table (host::kTexFormats); `fmt`, its number there, says the
    same."""
    import OpenImageIO as oiio
    ext = os.path.splitext(path)[1].lower()
    size, channels = data.shape[0], data.shape[2]
    kind = {8: oiio.UINT8, 16: oiio.UINT16, 32: oiio.FLOAT}[depth]
    spec = oiio.ImageSpec(size, size, channels, kind)
    if ext == ".jpg":
        spec.attribute("Compression", "jpeg:100")
    elif ext == ".exr":
        spec.attribute("compression", compression or "zip")
    out = oiio.ImageOutput.create(path)
    if out is None:
        return "Could not write %s: %s" % (path, oiio.geterror())
    try:
        if not out.open(path, spec):
            return "Could not write %s: %s" % (path, out.geterror())
        # Files run from the top row down; a band at a time, so an 8192
        # texture is not copied whole.
        band = 256
        for top in range(0, size, band):
            bottom = min(size, top + band)
            rows = np.ascontiguousarray(data[size - bottom:size - top][::-1], dtype=np.float32)
            if depth < 32:
                # Rounded here, as Cinema 4D and Houdini round, in single
                # precision: Blender 5.2's OpenImageIO rounds some texels
                # one step the other way (2026-10-07).
                np.clip(rows, 0.0, 1.0, out=rows)
                top_value = np.float32(255.0 if depth == 8 else 65535.0)
                rows = np.floor(rows * top_value + np.float32(0.5)).astype(np.uint8 if depth == 8 else np.uint16)
            if not out.write_scanlines(top, top + rows.shape[0], 0, rows):
                return "Could not write %s: %s" % (path, out.geterror())
    finally:
        out.close()
    return None
