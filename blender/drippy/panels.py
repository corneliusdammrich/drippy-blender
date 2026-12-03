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

# Properties > Object > Drippy, on the Drippy object: its Surface, then one
# sub-panel per Cinema 4D tab, in Cinema 4D's order
# (c4d/res/description/odrippy.res), so the two read alike.

import bpy

from . import core_loader, frame, manual, texbake
from .props import POOL

# Which controls stand on which tab is the host layer's (host::Section), as
# Cinema 4D's odrippy.res lays them out, so the panels are built from the
# module's table and never list a control by hand (the audit of 2026-11-24,
# F71). A name in a list below is a control's id, "@" one of the add-on's
# own properties, and None a heading, the next name its label.


def section(name, big):
    """The ids of section `name`, in order, that show in the Mode `big`
    stands for (Amount in Standard, Amount per m2 and Big Surface's own in
    Big Surface)."""
    return [c["id"] for c in core_loader.get().controls()
            if c["section"] == name and c["shown"] in ("both", "bigsurface" if big else "standard")]


def section_label(name):
    return dict(core_loader.get().sections())[name]


def global_names(big):
    """The Global panel, Mode first: Surface Offset, the add-on's own, under
    Global Scale; then Meshing, and Big Surface's own in that mode
    (docs/superpowers/specs/2026-10-05-big-surface-design.md)."""
    names = []
    for n in section("global", big):
        names.append(n)
        if n == "scale":
            names.append("@surface_offset")
    names += [None, section_label("meshing")] + section("meshing", big)
    own = section("bigsurface", big)
    if own:
        names += [None, section_label("bigsurface")] + own
    return names


# The Fluid panel's sections (the user, 2026-10-06): what were Water and
# Droplets & Splashes, a sub-panel each, Amount, Drop size and Growth in the
# fluid's own.
FLUID_SECTIONS = ("fluid", "condensation", "splashes", "splashstreaks")
# The sections the panels draw, each where Cinema 4D has it.
DRAWN_SECTIONS = {"global", "meshing", "bigsurface", "fluidtop", "cache", "wetsettings"} | set(FLUID_SECTIONS)


def drawn_controls(big):
    """Every control id the panels draw in the Mode `big` stands for."""
    names = global_names(big) + section("fluidtop", big) + section("cache", big) + section("wetsettings", big)
    for s in FLUID_SECTIONS:
        names += section(s, big)
    return [n for n in names if n is not None and not n.startswith("@") and n in
            {c["id"] for c in core_loader.get().controls()}]


# One of a few names, shown as Cinema 4D's segmented buttons are.
def is_choice(name):
    return any(c["id"] == name and c["kind"] == "choice" for c in core_loader.get().controls())


def big_surface_off(p, name):
    """Whether Big Surface greys `name` out: what it does not do, as every
    host does (host::OffInBigSurface)."""
    return p.c_bigsurface == "1" and name in set(core_loader.get().off_in_big_surface())


# Numbers Cinema 4D shows as a plain field rather than a slider.
NO_SLIDER = {"seed"}
def greyed_out(p, name):
    """Whether another control makes `name` do nothing, by the rules every
    host greys out by (host::GreyRules)."""
    for rid, by, value in core_loader.get().grey_rules():
        if rid == name and float(getattr(p, "c_" + by)) == value:
            return True
    return False


def _draw(layout, p, names):
    col = layout.column()
    heading = False
    for n in names:
        if n is None:
            heading = True
            continue
        if heading:
            col.separator()
            col.label(text=n)
            heading = False
            continue
        attr = n[1:] if n.startswith("@") else "c_" + n
        row = col.row()
        if greyed_out(p, n) or big_surface_off(p, n):
            row.active = False
        if is_choice(n):
            if n == "tileoutput":
                # Instances are not built in Blender yet: shown as Cinema 4D
                # has it, greyed out, the copies drawn as geometry meanwhile.
                row.enabled = False
                row.prop(p, attr, expand=True, text="Output (geometry in Blender for now)")
            else:
                row.prop(p, attr, expand=True)
            continue
        # Sliders, as Cinema 4D shows its numbers (REALSLIDER, LONGSLIDER);
        # Seed is a plain field there too.
        row.prop(p, attr, slider=n not in NO_SLIDER)


class DrippyPanel:
    bl_space_type = "PROPERTIES"
    bl_region_type = "WINDOW"
    bl_context = "object"

    @classmethod
    def poll(cls, context):
        return frame.is_drippy(context.object)

    def draw_header_preset(self, context):
        manual.header_button(self)


class DRIPPY_PT_main(DrippyPanel, bpy.types.Panel):
    bl_label = "Drippy"

    def draw(self, context):
        obj = context.object
        p = obj.drippy
        layout = self.layout
        layout.use_property_split = True
        row = layout.row()
        row.active = p.surface_collection is None
        row.prop(p, "surface")
        layout.prop(p, "surface_collection")
        sess = frame.peek_session(obj)
        if sess.baking():
            layout.progress(factor=max(sess.progress(), 0.0), type="BAR", text=frame.status_text(obj))
        else:
            layout.label(text=frame.status_text(obj))


class DRIPPY_PT_global(DrippyPanel, bpy.types.Panel):
    bl_label = "Global"
    bl_parent_id = "DRIPPY_PT_main"

    def draw(self, context):
        p = context.object.drippy
        self.layout.use_property_split = True
        big = p.c_bigsurface == "1"
        names = global_names(big)
        _draw(self.layout, p, names[:1])
        # A look in one click (F10), under Mode as in Cinema 4D.
        row = self.layout.row(align=True)
        row.prop(p, "preset")
        row.operator("drippy.apply_preset", text="Apply Preset")
        _draw(self.layout, p, names[1:])
        if big:
            self.layout.label(text=frame.tile_note(context.object))


class DRIPPY_PT_fluid(DrippyPanel, bpy.types.Panel):
    bl_label = "Fluid"
    bl_parent_id = "DRIPPY_PT_main"

    def draw(self, context):
        p = context.object.drippy
        self.layout.use_property_split = True
        _draw(self.layout, p, section("fluidtop", p.c_bigsurface == "1"))
        self.layout.prop(p, "as_instances")


class FluidSection(DrippyPanel):
    """A section of the Fluid panel, folding as Cinema 4D's groups do."""
    bl_parent_id = "DRIPPY_PT_fluid"
    section_name = ""

    def draw(self, context):
        p = context.object.drippy
        self.layout.use_property_split = True
        _draw(self.layout, p, section(self.section_name, p.c_bigsurface == "1"))


class DRIPPY_PT_fluid_water(FluidSection, bpy.types.Panel):
    bl_label = "Fluid"
    section_name = "fluid"


class DRIPPY_PT_condensation(FluidSection, bpy.types.Panel):
    bl_label = "Condensation"
    section_name = "condensation"


class DRIPPY_PT_splashes(FluidSection, bpy.types.Panel):
    bl_label = "Splashes"
    section_name = "splashes"


class DRIPPY_PT_splash_streaks(FluidSection, bpy.types.Panel):
    bl_label = "Splash streaks"
    section_name = "splashstreaks"


class DRIPPY_UL_sources(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        row = layout.row(align=True)
        row.prop(item, "enabled")
        row.prop(item, "name", text="", emboss=False)
        row.prop(item, "strength", text="")


class DRIPPY_PT_sources(DrippyPanel, bpy.types.Panel):
    bl_label = "Sources"
    bl_parent_id = "DRIPPY_PT_main"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        obj = context.object
        p = obj.drippy
        layout = self.layout
        if big_surface_off(p, "sources"):
            layout.label(text="Big Surface plans no source", icon="INFO")
            layout = layout.column()
            layout.active = False
        row = layout.row()
        row.template_list("DRIPPY_UL_sources", "", p, "sources", p, "source_index", rows=3)
        col = row.column(align=True)
        col.operator("drippy.source_add", icon="ADD", text="")
        col.operator("drippy.source_remove", icon="REMOVE", text="")
        if not any(src.enabled for src in p.sources) and p.c_sourcesonly:
            layout.label(text="Sources Only is on and no source gives water", icon="INFO")
        if not 0 <= p.source_index < len(p.sources):
            return
        src = p.sources[p.source_index]
        layout.use_property_split = True
        surfaces = frame.surfaces_of(obj)
        if surfaces:
            layout.prop_search(src, "attribute", frame.evaluated_data(surfaces[0], context), "attributes")
        else:
            layout.prop(src, "attribute")
        attrs = [frame.evaluated_data(o, context).attributes.get(src.attribute) for o in surfaces] if src.attribute else []
        attr = next((a for a in attrs if a is not None), None)
        if src.attribute and attr is None:
            layout.label(text="No attribute named %s: this source gives no water" % src.attribute, icon="ERROR")
        elif attr is not None and (attr.domain != "FACE" or attr.data_type not in ("BOOLEAN", "FLOAT", "INT")):
            layout.label(text="%s is not a face attribute of on/off or weights: this source gives no water" % src.attribute,
                         icon="ERROR")
        # As the host layer lists a source's controls (host::SourceLooks), as
        # every host shows them; Strength stands in the list above.
        heading = False
        for c in core_loader.get().source_controls():
            if c["id"] == "strength":
                continue
            if c["overrides"] and not heading:
                layout.label(text="Overrides")
                heading = True
            row = layout.row()
            if c["only_with"]:
                row.active = getattr(src, c["only_with"])
            row.prop(src, c["prop"])


class DRIPPY_PT_names(DrippyPanel, bpy.types.Panel):
    bl_label = "Selections & Attributes"
    bl_parent_id = "DRIPPY_PT_main"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        p = context.object.drippy
        col = self.layout.column()
        col.label(text="Output")
        grid = col.grid_flow(columns=2, align=True)
        for sid, _, _ in core_loader.get().output_switches():
            grid.prop(p, sid)
        col.separator()
        col.label(text="Selections (face attributes)")
        for k, name in enumerate(core_loader.get().kind_names()):
            if k == POOL:
                continue
            row = col.row(align=True)
            # The kind's name beside its tick box, as in Cinema 4D, so a
            # renamed field still says which water it holds.
            row.prop(p, "sel_on_%d" % k, text=name.capitalize())
            sub = row.row()
            sub.active = getattr(p, "sel_on_%d" % k)
            sub.prop(p, "sel_%d" % k)
        col.separator()
        col.label(text="Attributes (point attributes)")
        for on, name, label in (("source_on", "source_name", "Source"), ("age_on", "age_name", "Age"),
                                ("drop_id_on", "drop_id_name", "Drop ID"), ("velocity_on", "velocity_name", "Velocity")):
            row = col.row(align=True)
            if on == "source_on" and big_surface_off(p, "sourcemap"):
                row.active = False
            row.prop(p, on, text=label)
            sub = row.row()
            sub.active = getattr(p, on)
            sub.prop(p, name)
        col.separator()
        col.label(text="Wetness (on a copy of the surface)")
        row = col.row(align=True)
        row.prop(p, "wet_on", text="Wet")
        sub = row.row()
        sub.active = p.wet_on
        sub.prop(p, "wet_name")
        if p.wet_on:
            # The copy stands where the surface stands: both drawn, they
            # fight in the viewport and the render.
            col.label(text="Hide the surface: its copy, <name>_wet, carries the map", icon="INFO")
            # The layer withholds the map where the render builds the surface
            # finer than the bake's (review of 2026-09-25, I5; the audit of
            # 2026-11-24, F60).
            col.label(text="A render at a finer modifier level than the bake draws the copy dry", icon="INFO")


class DRIPPY_PT_cache(DrippyPanel, bpy.types.Panel):
    bl_label = "Cache"
    bl_parent_id = "DRIPPY_PT_main"

    def draw(self, context):
        p = context.object.drippy
        layout = self.layout
        row = layout.row(align=True)
        row.operator("drippy.bake")
        row.operator("drippy.clear")
        sess = frame.peek_session(context.object)
        if sess.baking():
            layout.progress(factor=max(sess.progress(), 0.0), type="BAR", text=frame.status_text(context.object))
        else:
            layout.label(text=frame.status_text(context.object))
        row = layout.row(align=True)
        if p.frozen:
            row.operator("drippy.unfreeze")
            row.label(text="Static deform at frame %d" % p.frozen_frame)
        else:
            row.operator("drippy.freeze")
        layout.use_property_split = True
        layout.prop(p, "auto_update")
        layout.prop(p, "range_mode")
        sub = layout.column(align=True)
        sub.active = p.range_mode == "CUSTOM"
        sub.prop(p, "range_start")
        sub.prop(p, "range_end")
        _draw(layout, p, section("cache", p.c_bigsurface == "1"))


class DRIPPY_PT_log(DrippyPanel, bpy.types.Panel):
    """What the bakes did, newest last, as the Bake window shows it in
    Cinema 4D."""
    bl_label = "Log"
    bl_parent_id = "DRIPPY_PT_cache"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        col = self.layout.column(align=True)
        lines = frame.peek_session(context.object).log(14).strip().splitlines()
        for line in lines or ["Nothing yet."]:
            col.label(text=line)


def draw_status_bar(self, context):
    """A bar in Blender's status bar for each bake running, with an X that
    stops it, as Blender shows its own bakes and renders."""
    running = frame.jobs(context.scene) if context.scene else []
    for d, what, share in running:
        row = self.layout.row(align=True)
        sub = row.row(align=True)
        sub.ui_units_x = 14
        name = d.name if len(running) > 1 else "Drippy"
        sub.progress(factor=share, type="BAR", text="%s: %s %d%%" % (name, what, int(share * 100)))
        op = row.operator("drippy.cancel_bake", text="", icon="X", emboss=False)
        op.name = d.name


class DRIPPY_PT_wet(DrippyPanel, bpy.types.Panel):
    bl_label = "Texture Bake"
    bl_parent_id = "DRIPPY_PT_main"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        d = context.object
        p = d.drippy
        layout = self.layout
        row = layout.row(align=True)
        if frame.peek_session(d).texture_baking() or p.uid in frame._tex_waiting:
            row.operator("drippy.cancel_textures", icon="CANCEL")
        else:
            row.operator("drippy.bake_textures", icon="RENDER_STILL")
        status = frame.textures_status(d)
        running = [job for job in frame.jobs(context.scene) if job[0] == d and job[1] != "Baking"]
        if running:
            layout.progress(factor=running[0][2], type="BAR", text=status)
        elif status:
            layout.label(text=status)

        col = layout.column()
        col.label(text="Maps")
        col.prop(p, "tex_wet")
        row = col.row()
        row.prop(p, "tex_height")
        sub = row.row()
        sub.active = p.tex_height
        sub.prop(p, "tex_max_height")
        row = col.row()
        row.prop(p, "tex_normal")
        sub = row.row()
        sub.active = p.tex_normal
        sub.prop(p, "tex_style")
        col.prop(p, "tex_mask")

        layout.use_property_split = True
        layout.separator()
        layout.label(text="Image")
        layout.prop(p, "tex_size")
        layout.prop(p, "tex_format")
        # Only the depths the format holds, as in Cinema 4D.
        split = layout.split(factor=0.4, align=True)
        split.alignment = "RIGHT"
        split.label(text="Depth")
        row = split.row(align=True)
        for depth in texbake.depths(p):
            row.prop_enum(p, "tex_depth", str(depth))
        # EXR only, greyed out for the other formats, as in Cinema 4D.
        sub = layout.row()
        sub.active = p.tex_format == "EXR"
        sub.prop(p, "tex_compression")
        layout.prop(p, "tex_border")
        layout.prop(p, "tex_antialias")

        layout.separator()
        layout.label(text="Output")
        layout.prop(p, "tex_folder")
        layout.prop(p, "tex_subfolders")
        layout.prop(p, "tex_name")
        surfaces = frame.surfaces_of(d)
        if surfaces:
            layout.prop_search(p, "tex_uv", frame.evaluated_data(surfaces[0], context), "uv_layers")
        else:
            layout.prop(p, "tex_uv")

        layout.separator()
        layout.label(text="Frames")
        layout.prop(p, "tex_range")
        sub = layout.column(align=True)
        sub.active = p.tex_range == "CUSTOM"
        sub.prop(p, "tex_start")
        sub.prop(p, "tex_end")
        layout.label(text=texbake.estimate(d, context.scene))


class DRIPPY_PT_wet_settings(DrippyPanel, bpy.types.Panel):
    bl_label = "Wet Settings"
    bl_parent_id = "DRIPPY_PT_wet"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        p = context.object.drippy
        layout = self.layout
        layout.use_property_split = True
        # They draw the baked Wet map and the wet map on the surface's copy
        # alike, and nothing while neither is on.
        layout.active = p.tex_wet or p.wet_on
        _draw(layout, p, section("wetsettings", p.c_bigsurface == "1"))


_CLASSES = (DRIPPY_PT_main, DRIPPY_PT_global, DRIPPY_PT_fluid, DRIPPY_PT_fluid_water, DRIPPY_PT_condensation,
            DRIPPY_PT_splashes, DRIPPY_PT_splash_streaks, DRIPPY_PT_sources,
            DRIPPY_PT_names, DRIPPY_PT_cache, DRIPPY_PT_log, DRIPPY_PT_wet, DRIPPY_PT_wet_settings)


def register():
    bpy.utils.register_class(DRIPPY_UL_sources)
    for c in _CLASSES:
        bpy.utils.register_class(c)
    bpy.types.STATUSBAR_HT_header.append(draw_status_bar)


def unregister():
    bpy.types.STATUSBAR_HT_header.remove(draw_status_bar)
    for c in reversed(_CLASSES):
        bpy.utils.unregister_class(c)
    bpy.utils.unregister_class(DRIPPY_UL_sources)
