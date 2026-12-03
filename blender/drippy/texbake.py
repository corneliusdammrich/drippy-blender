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

# Bake Textures in Blender: the job from the panel, the surface's UVs, and
# the image files. What a bake does, frame by frame, is the host layer's
# (cpp/host/drippy_host_texbake.h), the same code as Cinema 4D's; the module
# runs it on a thread of its own and hands each image to `write` here
# (docs/superpowers/specs/2026-10-03-texture-bake-design.md).
#
# The images are written by texwrite.py.

import os

import bpy
import numpy as np

from . import core_loader, frame
from .texwrite import write  # noqa: F401  (write is the module's writer)

# The Format menu's identifiers, in the order of the host layer's table
# (host::kTexFormats, the module's tex_formats): each its number there, its
# files' extension and the bits a channel it holds, as every host has them
# (the audit of 2026-11-24, F77).
FORMAT_IDS = ("EXR", "TIFF", "PNG", "JPG")
FORMATS = {fid: (number, ext, tuple(depths))
           for number, (fid, (ext, depths)) in enumerate(zip(FORMAT_IDS, core_loader.get().tex_formats()))}
MAPS = ("wet", "height", "normal", "mask")
CHANNELS = {"wet": 1, "height": 1, "normal": 3, "mask": 1}


def depths(p):
    return FORMATS[p.tex_format][2]


def nearest_depth(p):
    """Depth moved to the nearest one the format holds, as every bake is
    written (host::NearestTexDepth)."""
    return core_loader.get().nearest_tex_depth(FORMATS[p.tex_format][0], int(p.tex_depth))


def surface_tex(objs, depsgraph, uv_name, owner=""):
    """The surface's UVs per triangle corner, in the order the triangles are
    handed to the engine, and per object its name, its smoothing and whether
    it has the UVs asked for (TexInput)."""
    uv_all, obj_all = [], []
    names, phong, has_uv, notes = [], [], [], []
    for k, o in enumerate(objs):
        ev = o.evaluated_get(depsgraph)
        me = ev.to_mesh()
        try:
            # The triangles the water was read with: the Drippy object's own
            # ears (frame.fan_corners).
            ears = frame.Ears(owner=owner)
            tris = frame.triangles(me, ears)
            corners = frame.fan_corners(me, None, ears)
            layer = me.uv_layers.get(uv_name) if uv_name else (
                next((u for u in me.uv_layers if u.active_render), None) or (me.uv_layers[0] if len(me.uv_layers) else None))
            if layer is not None:
                uv = np.empty(2 * len(me.loops), dtype=np.float32)
                layer.data.foreach_get("uv", uv)
                uv = uv.reshape(-1, 2)[corners].reshape(-1, 6)
            else:
                uv = np.zeros((len(tris), 6), dtype=np.float32)
            smooth = np.empty(len(me.polygons), dtype=bool)
            me.polygons.foreach_get("use_smooth", smooth)
        finally:
            ev.to_mesh_clear()
        uv_all.append(uv)
        obj_all.append(np.full(len(tris), k, dtype=np.int32))
        names.append(o.name)
        # Smooth shading as Cinema 4D's Phong tag at its widest; flat faces
        # flat. Blender's sharp edges are not read.
        phong.append(180.0 if smooth.any() else 0.0)
        has_uv.append(layer is not None)
        notes.append("")
    return {
        "uv": np.ascontiguousarray(np.concatenate(uv_all), dtype=np.float32) if uv_all else np.zeros((0, 6), np.float32),
        "object": np.ascontiguousarray(np.concatenate(obj_all), dtype=np.int32) if obj_all else np.zeros(0, np.int32),
        "names": names, "phong": phong, "has_uv": has_uv, "uv_note": notes,
    }


def frame_range(d, scene):
    p = d.drippy
    start, end = frame.frame_range(d, scene)
    if p.tex_range == "CURRENT":
        f = min(max(scene.frame_current, start), end)
        return f, f
    if p.tex_range == "CUSTOM":
        return max(start, p.tex_start), min(end, max(p.tex_start, p.tex_end))
    return start, end


def folder_of(d):
    """The folder in full, or None when it lies beside a .blend not yet
    saved."""
    folder = d.drippy.tex_folder or "//textures"
    if folder.startswith("//") and not bpy.data.filepath:
        return None
    return os.path.normpath(bpy.path.abspath(folder))


def job_of(d, scene):
    p = d.drippy
    number = FORMATS[p.tex_format][0]
    first, last = frame_range(d, scene)
    return {
        "wet": p.tex_wet, "height": p.tex_height, "normal": p.tex_normal, "mask": p.tex_mask,
        "size": int(p.tex_size), "max_height": frame.typed(p.tex_max_height) * frame.scale_length(scene),
        "directx": p.tex_style == "DIRECTX", "antialias": p.tex_antialias, "border": p.tex_border,
        "format": number, "depth": nearest_depth(p),
        "compression": [cid for cid, _ in core_loader.get().exr_compressions()].index(p.tex_compression),
        "folder": folder_of(d) or "", "subfolders": p.tex_subfolders, "name": p.tex_name or "$object",
        "first": first, "last": last,
    }


def estimate(d, scene):
    """The line under End, as every host words it (host::TexOnDisk): the
    most disk space the bake can take, the images uncompressed."""
    p = d.drippy
    first, last = frame_range(d, scene)
    channels = sum(CHANNELS[m] for m in MAPS if getattr(p, "tex_" + m))
    return core_loader.get().tex_on_disk(last - first + 1, int(p.tex_size), channels, nearest_depth(p),
                                    len(frame.surfaces_of(d)) > 1)
