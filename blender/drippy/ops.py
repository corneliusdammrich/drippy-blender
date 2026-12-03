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

# The buttons: Add > Drippy, Bake, Bake Textures and its Cancel, Clear, Freeze,
# Unfreeze, Add and Remove Source.

import bpy
import numpy as np

from . import core_loader, frame


def _drippy_object(context):
    obj = context.object
    return obj if obj is not None and obj.type == "MESH" and obj.drippy.enabled else None


class DRIPPY_OT_add(bpy.types.Operator):
    """Rain on a surface: a Drippy object that is the water and carries its settings; the selected mesh becomes its Surface"""
    bl_idname = "drippy.add"
    bl_label = "Drippy"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT"

    def execute(self, context):
        surface = context.active_object
        mesh = bpy.data.meshes.new("Drippy")
        obj = bpy.data.objects.new("Drippy", mesh)
        context.collection.objects.link(obj)
        p = obj.drippy
        p.enabled = True
        p.uid = frame.new_uid()
        # Every control kept on the object, so a later add-on's defaults do not
        # change this scene (F11).
        frame.keep_controls(obj)
        # The water is written in the world: the object stays at its origin.
        obj.lock_location = obj.lock_rotation = obj.lock_scale = (True, True, True)
        if surface is not None and surface.type == "MESH" and not surface.drippy.enabled:
            p.surface = surface
        for o in context.selected_objects:
            o.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        frame.lock_interface(context.scene)
        frame.update(obj, context.scene)
        return {"FINISHED"}


def read_motion(context, obj, start, end, subs, ears=None):
    """Every point of the surface at every frame and subframe of the range,
    in the world and in metres, and the keyed controls (Growth) at every
    frame, handed to the module as they are read; whether the surface moves,
    or None and a reason it cannot be read. Steps the scene on the main
    thread, the one place Blender evaluates it.

    The module collects them as every host's are (host::Sampler): one pose
    while every pose equals the first, since a still surface's every pose was
    held before it was found still, 1.2 GB for a 524,000 polygon sphere over
    97 frames (the audit of 2026-10-07, H11), and handed to Bake as they are,
    never copied (L2).

    The first pose read, the bake's first sample, is the one `ears` (fresh)
    has a concave polygon's ears worked out from (frame.fan_corners), and
    every later pose keeps them."""
    scene = context.scene
    sl = frame.scale_length(scene)
    was, was_sub = scene.frame_current, scene.frame_subframe
    sess = frame.session_for(obj)
    sess.drop_motion()
    sess.begin_motion(start, end, subs)
    keyed = core_loader.get().keyed_controls()
    wm = context.window_manager
    frames = end - start + 1
    objs = frame.surfaces_of(obj)
    frame._reading_motion = True
    try:
        if not bpy.app.background:
            wm.progress_begin(0, frames)
        for f in range(start, end + 1):
            for sub in range(subs if f < end else 1):
                scene.frame_set(f, subframe=sub / subs)
                first = f == start and sub == 0
                pts, tris, _, _, _ = frame.read_surface(objs, context.evaluated_depsgraph_get(), sl, with_position=True,
                                                        ears=ears if first else None)
                controls = {cid: frame.typed(getattr(obj.drippy, "c_" + cid)) for cid in keyed}
                if not sess.motion_pose(np.ascontiguousarray(pts, dtype=np.float64), tris, controls):
                    sess.drop_motion()
                    return None, "The surface's polygons change at frame %d, so its motion cannot be read: Bake needs the same mesh at every frame." % f
            if not bpy.app.background:
                wm.progress_update(f - start)
    finally:
        frame._reading_motion = False
        scene.frame_set(was, subframe=was_sub)
        if not bpy.app.background:
            wm.progress_end()
    # An object that stands still hands no samples: only the keyed controls
    # read with them count then.
    return sess.motion_moves(), None


class DRIPPY_OT_bake(bpy.types.Operator):
    """Plan the water over the whole range once and keep it, saved with the file; a moving object is read frame by frame first"""
    bl_idname = "drippy.bake"
    bl_label = "Bake"

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return obj is not None and bool(frame.surfaces_of(obj)) and not frame.peek_session(obj).baking()

    def execute(self, context):
        why = start_bake(context, context.object)
        if why:
            self.report({"ERROR"}, why)
            return {"CANCELLED"}
        return {"FINISHED"}


def start_bake(context, obj):
    """Bake the water of `obj` on a thread of its own, its surface's motion
    read first; None, or why it could not start."""
    scene = context.scene
    frame.update(obj, scene)   # the surface as it stands now
    start, end = frame.frame_range(obj, scene)
    ears = frame.Ears(owner=obj.drippy.uid, fresh=True)
    moves, why = read_motion(context, obj, start, end, max(1, obj.drippy.c_subframes), ears)
    if moves is None:
        return why
    if ears.seen:
        # Concave polygons clipped into ears from the range's start: the
        # surface read again with them, so the object the bake is made on and
        # every frame after hold the triangles of the bake's first sample.
        entry = frame._sessions[obj.drippy.uid]
        entry.bake_layouts = frozenset(ears.seen)
        entry.last_read = None
        frame.update(obj, scene)
    # A surface that stands still over the range is baked on its pose in the
    # range, not on the frame the timeline stands at, which may lie outside
    # it (the audit of 2026-11-24, F61).
    # The bake takes the surface the session holds when it starts, so the
    # timeline goes back only after: going back first read the outside pose
    # again.
    back = None
    if not moves and scene.frame_current != start:
        back = (scene.frame_current, scene.frame_subframe)
        scene.frame_set(start)
        frame.update(obj, scene)
    sess = frame.session_for(obj)
    started = sess.bake(frame.ask_for(obj, scene, False), True)
    if back is not None:
        scene.frame_set(back[0], subframe=back[1])
    if not started:
        return "Drippy could not start the bake: " + sess.log(1)
    frame._ensure_timer()
    return None


class DRIPPY_OT_bake_textures(bpy.types.Operator):
    """Bake the wet map, the water's height and normal, and its mask through the surface's UVs, one image a map a frame; the water is baked first when there is no bake of it"""
    bl_idname = "drippy.bake_textures"
    bl_label = "Bake Textures"

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return (obj is not None and bool(frame.surfaces_of(obj)) and not frame.peek_session(obj).texture_baking()
                and obj.drippy.uid not in frame._tex_waiting)

    def execute(self, context):
        # Headless (a script, a farm) it waits for the bake; in a window it
        # runs on and the panel shows how far it is.
        why = frame.start_textures(context.object, context.scene, wait=bpy.app.background)
        if why:
            context.object.drippy.tex_status = why
            self.report({"ERROR"}, why)
            return {"CANCELLED"}
        return {"FINISHED"}


class DRIPPY_OT_cancel_bake(bpy.types.Operator):
    """Stop this bake"""
    bl_idname = "drippy.cancel_bake"
    bl_label = "Cancel"
    bl_options = {"INTERNAL"}

    name: bpy.props.StringProperty()

    def execute(self, context):
        d = bpy.data.objects.get(self.name)
        if d is not None and frame.is_drippy(d):
            frame.cancel_bake(d)
        return {"FINISHED"}


class DRIPPY_OT_cancel_textures(bpy.types.Operator):
    """Stop Bake Textures after the frame being written; the files written stay"""
    bl_idname = "drippy.cancel_textures"
    bl_label = "Cancel"

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return obj is not None and (frame.peek_session(obj).texture_baking() or obj.drippy.uid in frame._tex_waiting)

    def execute(self, context):
        frame.cancel_textures(context.object)
        return {"FINISHED"}


class DRIPPY_OT_apply_preset(bpy.types.Operator):
    """Set every control of the look to the preset's; the surface's own values stay"""
    bl_idname = "drippy.apply_preset"
    bl_label = "Apply Preset"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return _drippy_object(context) is not None

    def execute(self, context):
        obj = context.object
        p = obj.drippy
        for pid, _, values in core_loader.get().presets():
            if pid.upper() != p.preset:
                continue
            for cid, value in values.items():
                attr = "c_" + cid
                if not hasattr(p, attr):
                    continue
                now = getattr(p, attr)
                if isinstance(now, bool):
                    setattr(p, attr, value != 0.0)
                elif isinstance(now, int):
                    setattr(p, attr, int(round(value)))
                elif isinstance(now, str):
                    setattr(p, attr, str(int(round(value))))
                else:
                    setattr(p, attr, value)
        frame.update(obj, context.scene)
        return {"FINISHED"}


class DRIPPY_OT_clear(bpy.types.Operator):
    """Forget the bake: the water is planned again as anything changes"""
    bl_idname = "drippy.clear"
    bl_label = "Clear"

    @classmethod
    def poll(cls, context):
        return _drippy_object(context) is not None

    def execute(self, context):
        obj = context.object
        frame.session_for(obj).clear()
        frame.remove_bytes(obj, frame.BAKE_KEY)
        frame._unread.get(obj.drippy.uid, set()).discard(frame.BAKE_KEY)
        frame.touch(obj)
        return {"FINISHED"}


class DRIPPY_OT_freeze(bpy.types.Operator):
    """Hold the water as it is at this frame, riding and deforming with the object as it moves; falling drops, raindrops and splash droplets in the air are left out, thrown condensation and beads are held"""
    bl_idname = "drippy.freeze"
    bl_label = "Static Deform"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return obj is not None and not obj.drippy.frozen

    def execute(self, context):
        obj = context.object
        obj.drippy.frozen = True
        obj.drippy.frozen_frame = context.scene.frame_current
        frame.session_for(obj).forget_held()
        frame.update(obj, context.scene)
        return {"FINISHED"}


class DRIPPY_OT_unfreeze(bpy.types.Operator):
    """Let the water run on again"""
    bl_idname = "drippy.unfreeze"
    bl_label = "Release"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return obj is not None and obj.drippy.frozen

    def execute(self, context):
        obj = context.object
        obj.drippy.frozen = False
        frame.update(obj, context.scene)
        return {"FINISHED"}


class DRIPPY_OT_source_add(bpy.types.Operator):
    """A flow source: water comes out of the faces a face attribute names, between a Start and an End"""
    bl_idname = "drippy.source_add"
    bl_label = "Add Source"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return _drippy_object(context) is not None

    def execute(self, context):
        obj = context.object
        p = obj.drippy
        src = p.sources.add()
        src.name = "Source %d" % len(p.sources)
        # Its own dice, as a new Source tag draws in Cinema 4D.
        src.seed = int(np.random.randint(0, 1000000))
        src.start, src.end = context.scene.frame_start, context.scene.frame_end
        # The first boolean face attribute the artist made, if any.
        for a in (a for o in frame.surfaces_of(obj) for a in frame.evaluated_data(o, context).attributes):
            if a.domain == "FACE" and a.data_type == "BOOLEAN" and not a.name.startswith((".", "sharp_")):
                src.attribute = a.name
                break
        p.source_index = len(p.sources) - 1
        frame.touch(obj)
        return {"FINISHED"}


class DRIPPY_OT_source_remove(bpy.types.Operator):
    """Take the flow source away"""
    bl_idname = "drippy.source_remove"
    bl_label = "Remove Source"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = _drippy_object(context)
        return obj is not None and 0 <= obj.drippy.source_index < len(obj.drippy.sources)

    def execute(self, context):
        p = context.object.drippy
        p.sources.remove(p.source_index)
        p.source_index = min(p.source_index, len(p.sources) - 1)
        frame.touch(context.object)
        return {"FINISHED"}


def menu(self, context):
    self.layout.operator(DRIPPY_OT_add.bl_idname, icon="MOD_FLUIDSIM")


_CLASSES = (DRIPPY_OT_apply_preset, DRIPPY_OT_add, DRIPPY_OT_bake, DRIPPY_OT_bake_textures, DRIPPY_OT_cancel_textures, DRIPPY_OT_cancel_bake, DRIPPY_OT_clear, DRIPPY_OT_freeze, DRIPPY_OT_unfreeze,
            DRIPPY_OT_source_add, DRIPPY_OT_source_remove)


def register():
    for c in _CLASSES:
        bpy.utils.register_class(c)
    bpy.types.VIEW3D_MT_add.append(menu)


def unregister():
    bpy.types.VIEW3D_MT_add.remove(menu)
    for c in reversed(_CLASSES):
        bpy.utils.unregister_class(c)
