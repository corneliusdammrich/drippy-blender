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

# The properties of a Drippy object: every control the engine exposes, built
# from the module's table (labels, ranges, tooltips, what each opens at), so
# no number is written twice; and the addon's own switches, as the Cinema 4D
# plugin has them.

import bpy
from bpy.props import (BoolProperty, CollectionProperty, EnumProperty, FloatProperty, IntProperty, PointerProperty,
                       StringProperty)

from . import core_loader

# Which kinds of water get a selection row: every kind but Pool, which is
# never drawn since 2026-10-02 (root CLAUDE.md).
POOL = 3


def touched(self, context):
    """A property changed: draw the Drippy object's water again."""
    from . import frame
    frame.touch(self.id_data)


def _format_changed(self, context):
    """A format that cannot hold the depth moves it to the nearest one it
    can, as in Cinema 4D."""
    from . import texbake
    d = str(texbake.nearest_depth(self))
    if self.tex_depth != d:
        self.tex_depth = d


def _surface_poll(self, obj):
    # Not the copies a Drippy object makes beside it, its wet copy or its
    # droplets (F59).
    return (obj.type == "MESH" and not obj.drippy.enabled and "_drippy_wet_of" not in obj
            and "_drippy_droplets_of" not in obj)


def _precision(step):
    digits = 0
    while step < 1.0 and digits < 4:
        step *= 10.0
        digits += 1
    return digits


def control_property(c):
    """A Blender property for one control of the module's table."""
    label, tip = c["label"], c["tip"]
    if c["kind"] == "check":
        return BoolProperty(name=label, description=tip, default=c["opens"] != 0.0, update=touched)
    if c["kind"] == "choice":
        # One of the engine's names, as Cinema 4D's segmented button shows them,
        # its value the name's place (Mode: Standard 0, Big Surface 1).
        items = tuple((str(i), name, tip) for i, name in enumerate(c["labels"]))
        return EnumProperty(name=label, description=tip, items=items, default=str(int(c["opens"])),
                            update=touched)
    if c["kind"] in ("whole", "scene"):
        return IntProperty(name=label, description=tip, default=int(c["opens"]), min=int(c["min"]),
                           max=int(c["max"]), update=touched)
    step = c["step"]
    return FloatProperty(name=label, description=tip, default=c["opens"], min=c["min"], max=c["max"],
                         step=max(1, min(100, int(round(step * 100.0)))), precision=_precision(step),
                         subtype="PERCENTAGE" if c["percent"] else "NONE", update=touched)


def _annotations():
    core = core_loader.get()
    a = {
        "enabled": BoolProperty(name="Drippy", default=False),
        "uid": StringProperty(name="uid", default=""),
        # What it rains on, read and never changed: an object, or every mesh
        # of a collection, as a Null of several under the Cinema 4D generator.
        "surface": PointerProperty(
            name="Surface", type=bpy.types.Object, poll=_surface_poll, update=touched,
            description="The mesh object the rain falls on; it is read and never changed"),
        "surface_collection": PointerProperty(
            name="Collection", type=bpy.types.Collection, update=touched,
            description="Rain on every mesh object of this collection instead, as one surface"),
        # The Cinema 4D plugin's own, beside the engine's controls.
        "surface_offset": FloatProperty(
            name="Surface Offset", subtype="DISTANCE", default=0.0, min=-5.0, max=5.0, soft_min=-1.0, soft_max=1.0,
            description="The water lies on the object moved this far out along its normals, for an object a "
                        "renderer displaces; the object itself is not moved", update=touched),
        "as_instances": BoolProperty(
            name="Droplets as instances", default=False, update=touched,
            description="Condensation and splash droplets as instances instead of triangles of the water: less memory, "
                        "for renders without motion blur"),
        "auto_update": BoolProperty(
            name="Auto Update", default=True, update=touched,
            description="Plan the water in the background as anything changes; off, only Bake plans"),
        "range_mode": EnumProperty(
            name="Frame Range", items=(("SCENE", "Scene", "The scene's frame range"),
                                 ("CUSTOM", "Custom", "The frames below")),
            default="SCENE", update=touched),
        "range_start": IntProperty(name="Start", default=0, update=touched),
        "range_end": IntProperty(name="End", default=72, update=touched),
        "frozen": BoolProperty(name="Frozen", default=False),
        "frozen_frame": IntProperty(name="Static deform at", default=0),
        "age_on": BoolProperty(name="", default=False, update=touched),
        "age_name": StringProperty(name="", default="age", update=touched),
        "drop_id_on": BoolProperty(name="", default=False, update=touched),
        "drop_id_name": StringProperty(name="", default="dropid", update=touched),
        "source_on": BoolProperty(name="", default=False, update=touched),
        "source_name": StringProperty(name="", default="source", update=touched),
        # Cycles blurs a mesh whose triangles change only from an attribute of
        # this name, so it opens at it.
        "velocity_on": BoolProperty(name="", default=False, update=touched),
        "velocity_name": StringProperty(name="", default="velocity", update=touched),
        # The wet map, on a copy of the surface that carries it, since the
        # surface itself is never changed.
        "wet_on": BoolProperty(
            name="Wet", default=False, update=touched,
            description="A copy of the surface carries a point attribute of how wet each place is, wherever water "
                        "is or has been"),
        "wet_name": StringProperty(name="", default="wet", update=touched),
        # Bake Textures, as Cinema 4D's Texture Bake tab has it. None of it
        # moves the water, so none of it draws the water again.
        # Every map off, 1024 and TIFF as a new object opens (Alex,
        # 2026-10-06, F13): nothing heavy is baked by accident.
        "tex_wet": BoolProperty(name="Wet", default=False,
                                description="How wet the surface is, black for dry to white under water"),
        "tex_height": BoolProperty(name="Height", default=False,
                                   description="How high the water stands, black for none to white at Max Height"),
        "tex_max_height": FloatProperty(name="Max Height", subtype="DISTANCE", default=0.005, min=0.00001,
                                        soft_max=0.1, precision=4,
                                        description="The height of water that Height writes as white"),
        "tex_normal": BoolProperty(name="Normal", default=False,
                                   description="The direction of the water's surface, as a tangent-space normal map"),
        "tex_style": EnumProperty(name="Style", items=(
            ("OPENGL", "OpenGL", "For Cycles, EEVEE and most renderers"),
            ("DIRECTX", "DirectX", "For Unreal and other DirectX engines")), default="OPENGL"),
        "tex_mask": BoolProperty(name="Mask", default=False,
                                 description="Where water lies white, everything else black"),
        "tex_size": EnumProperty(name="Size", items=(
            ("1024", "1024 x 1024", ""), ("2048", "2048 x 2048", ""), ("4096", "4096 x 4096", ""),
            ("8192", "8192 x 8192", "")), default="1024"),
        "tex_format": EnumProperty(name="Format", items=(
            ("EXR", "EXR", "32 bit float"), ("TIFF", "TIFF", "8, 16 or 32 bit"), ("PNG", "PNG", "8 or 16 bit"),
            ("JPG", "JPG", "8 bit")), default="TIFF", update=_format_changed),
        "tex_depth": EnumProperty(name="Depth", items=(
            ("8", "8 bit", ""), ("16", "16 bit", ""), ("32", "32 bit", "")), default="32",
            description="The bits per channel; only what the format can hold"),
        "tex_border": IntProperty(name="Pixel Border", default=16, min=0, max=64,
                                  description="How many pixels each UV island is extended outward"),
        "tex_antialias": BoolProperty(name="Antialiasing", default=True,
                                      description="Each pixel measured at its four corners and averaged"),
        "tex_folder": StringProperty(name="Folder", subtype="DIR_PATH", default="//textures",
                                     description="Where the files go; // is the folder of the .blend"),
        "tex_subfolders": BoolProperty(name="Subfolders", default=False,
                                       description="Each map into a folder of its own inside Folder"),
        "tex_name": StringProperty(name="Name", default="$object",
                                   description="The start of each file name; $object is the object's name"),
        "tex_uv": StringProperty(name="UV Map", default="",
                                 description="The UV map to bake through; empty, each object's UV map for rendering"),
        "tex_range": EnumProperty(name="Range", items=(
            ("CACHE", "Cache Range", "The Frame Range of the Cache panel"),
            ("CURRENT", "Current Frame", "The frame shown"),
            ("CUSTOM", "Custom", "From Start to End below, within the Cache panel's Frame Range")), default="CACHE"),
        "tex_start": IntProperty(name="Start", default=0),
        "tex_end": IntProperty(name="End", default=0),
        "tex_status": StringProperty(name="", default=""),
    }
    # A look in one click (F10), set by Apply Preset.
    a["preset"] = EnumProperty(name="Preset", items=[(pid.upper(), label, "") for pid, label, _ in core.presets()],
                               description="A look in one click: Apply Preset sets every control of the look")
    # The Output switches (F20), all on as a new object opens.
    for sid, label, _ in core.output_switches():
        a[sid] = BoolProperty(name=label, default=True, update=touched,
                              description="Off, this water is left out of the output; the rest is as it was")
    compressions = core.exr_compressions()
    a["tex_compression"] = EnumProperty(
        name="Compression", items=[(cid, label, "") for cid, label in compressions],
        default=compressions[core.exr_compression_default()][0],
        description="How an EXR is compressed: the lossless ones keep every value, the lossy ones are smaller")
    for c in core.controls():
        a["c_" + c["id"]] = control_property(c)
    for k, name in enumerate(core.kind_names()):
        if k == POOL:
            continue
        a["sel_on_%d" % k] = BoolProperty(name="", default=False, update=touched)
        a["sel_%d" % k] = StringProperty(name="", default=name, update=touched)
    return a


def source_property(c):
    """A Blender property for one control of a flow source, from the
    module's table (host::SourceLooks), as Cinema 4D's Source tag shows it."""
    label, tip = c["label"], c["tip"]
    if c["kind"] == "check":
        return BoolProperty(name=label, description=tip, default=c["opens"] != 0.0, update=touched)
    if c["kind"] == "choice":
        items = tuple((name.upper(), name, tip) for name in c["labels"])
        return EnumProperty(name=label, description=tip, items=items, default=c["labels"][int(c["opens"])].upper(),
                            update=touched)
    if c["kind"] == "frame":
        # A frame opens at Blender's own new scene's range.
        return IntProperty(name=label, description=tip, default=0 if c["id"] == "start" else 250, update=touched)
    if c["kind"] == "whole":
        return IntProperty(name=label, description=tip, default=int(c["opens"]), min=int(c["min"]),
                           max=int(c["max"]), update=touched)
    return FloatProperty(name=label, description=tip, default=c["opens"], min=c["min"], max=c["max"],
                         subtype="PERCENTAGE" if c["percent"] else "NONE", update=touched)


def _source_annotations():
    a = {
        "name": StringProperty(name="Name", default="Source", update=touched),
        "enabled": BoolProperty(name="", default=True, update=touched,
                                description="Gives water while on, as the switch in Cinema 4D's Sources list"),
        "attribute": StringProperty(name="Faces", default="", update=touched,
                                    description="A face attribute: water comes out where it is on, or by its weight; empty, the whole object"),
    }
    for c in core_loader.get().source_controls():
        a[c["prop"]] = source_property(c)
    return a


# A flow source: water out of the faces a face attribute names, as the Cinema
# 4D Source tag and its entry in the Sources list
# (docs/superpowers/specs/2026-09-30-flow-sources-design.md); its controls are
# built from the module's table, as every host builds them.
SOURCE_DOC = """A flow source: water out of the faces a face attribute names"""


DrippySource = None
DrippyProps = None


def register():
    global DrippyProps, DrippySource
    DrippySource = type("DrippySource", (bpy.types.PropertyGroup,),
                        {"__annotations__": _source_annotations(), "__doc__": SOURCE_DOC})
    bpy.utils.register_class(DrippySource)
    a = _annotations()
    a["sources"] = CollectionProperty(type=DrippySource)
    a["source_index"] = IntProperty(default=0)
    DrippyProps = type("DrippyProps", (bpy.types.PropertyGroup,), {"__annotations__": a})
    bpy.utils.register_class(DrippyProps)
    bpy.types.Object.drippy = PointerProperty(type=DrippyProps)


def unregister():
    del bpy.types.Object.drippy
    bpy.utils.unregister_class(DrippyProps)
    bpy.utils.unregister_class(DrippySource)
