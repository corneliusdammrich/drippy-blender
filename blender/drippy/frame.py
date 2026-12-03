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

# What a frame does in Blender: read each Drippy object's Surface, ask the
# module for its water at the frame shown, and write the water into the
# Drippy object's own mesh. The module decides which plan answers, how far
# ahead it plans, the moment between frames, Freeze; this only moves arrays.
#
# The Drippy object IS the water, as the Cinema 4D generator is: it carries
# the settings, the bake and the held frame, and names its Surface, a mesh
# object or a collection of them, which is read and never changed.
#
# Space: points go to the module in metres, turned and scaled as the surface
# stands in the world, without the position of its first object, which is
# handed apart (`offset`), so moving the surface plans nothing; gravity is
# the world's down. A moving bake's samples carry the position, and its water
# comes back in the world (`own_position` False). The Drippy object stands
# at the world's origin and holds the water in scene units.

import hashlib
import threading
from dataclasses import dataclass, field

import bpy
import numpy as np
from mathutils import Matrix

from . import core_loader

# On the Drippy object, as bytes in the .blend: its bake, and the frame Freeze
# holds. A leading underscore keeps them out of Custom Properties, where a
# bake of hundreds of megabytes was shown as an editable text field.
BAKE_KEY = "_drippy_bake"
HELD_KEY = "_drippy_held"
# Beside the bake: the layouts of polygons and corners it was made with
# (layout_key), whose concave polygons take their ears from its first sample
# in every session (fan_corners).
BAKE_LAYOUTS_KEY = "_drippy_bake_layouts"
# The most bytes in one property: Blender keeps a byte property's length in a
# 32-bit int, so a bake of 2 GiB or more is kept as _drippy_bake_0, _1, ...
# (the audit of 2026-11-24, F10). A check sets it smaller.
BYTES_PER_PROPERTY = 1 << 30
# Which controls an object keeps, stamped on it: Blender stores a property only
# once it is set, so a control left alone followed whatever the installed
# add-on shipped, and a new shipped default changed every saved .blend (the
# audit of 2026-11-24, F11). 1: every control written. Raise it with a shipped
# default that changes, and set that control for older objects in migrate.
CONTROLS_KEY = "_drippy_controls"
CONTROLS_VERSION = 1
# On a copy of a surface object that carries the wet map: the uid of its
# Drippy object, and the surface it copies.
WET_OF = "_drippy_wet_of"
WET_SURFACE = "_drippy_surface"


@dataclass
class Entry:
    """What the add-on keeps of one Drippy object beside its module session:
    the surface and the sources it last handed the module, the Big Surface
    note of the last frame and the last reading of the surface."""
    session: object
    points: object = None              # the surface's points, as handed to set_object
    tris: object = None
    stamp: object = None               # the sources' values and Surface Offset then
    strengths: list = field(default_factory=list)   # each source's strength per triangle then
    tile_note: str = ""
    last_read: object = None           # (what was read, read_surface's answer)
    bake_layouts: frozenset = frozenset()   # the layouts the moving bake was made with (Ears)


_sessions: dict[str, Entry] = {}           # uid -> what is kept of that Drippy object
_owners: dict[str, str] = {}              # uid -> the name of the object it belongs to
# uid -> the keys whose bytes this add-on could not read: kept on the object
# and written back by a save, so a .blend made by a newer Drippy keeps its bake
# when an older one opens and saves it (the audit of 2026-11-24, F149).
_unread: dict[str, set] = {}
_rendering = False
_reading_motion = False
_pending = set()            # names of Drippy objects touched since their water was drawn
_idle = 0                   # rounds of the clock with nothing running
_tex_waiting = set()        # uids whose Bake Textures waits for the water's bake
_bar_shown = False          # a bake's bar was in the status bar at the last tick
# Drippy objects whose surface was edited or moved since it was last read
# (on_depsgraph): only these, and a surface that can change with time, are
# read again (the audit of 2026-10-07, H10).
_surface_changed = set()


# --- what Blender holds ----------------------------------------------------

def scale_length(scene):
    s = scene.unit_settings.scale_length
    return s if s > 0.0 else 1.0


def fps(scene):
    return scene.render.fps / (scene.render.fps_base or 1.0)


def frame_range(obj, scene):
    p = obj.drippy
    if p.range_mode == "CUSTOM":
        return p.range_start, max(p.range_start, p.range_end)
    return scene.frame_start, max(scene.frame_start, scene.frame_end)


def is_drippy(o):
    return o is not None and o.type == "MESH" and o.drippy.enabled


def drippy_objects(scene):
    return [o for o in scene.objects if is_drippy(o)]


def surfaces_of(d):
    """The mesh objects the Drippy object `d` rains on: its Collection's, in
    the order of their names so it never changes, else its Surface."""
    p = d.drippy
    if p.surface_collection is not None:
        return sorted((o for o in p.surface_collection.all_objects
                       if o.type == "MESH" and not is_drippy(o) and WET_OF not in o and DROPLETS_OF not in o),
                      key=lambda o: o.name_full)
    s = p.surface
    # Never a wet copy: raining on it, write_wet made a copy of the copy and
    # removed the one picked (the audit of 2026-11-24, F59).
    return ([s] if s is not None and s.type == "MESH" and not is_drippy(s) and DROPLETS_OF not in s
            and WET_OF not in s else [])


def new_uid():
    return "%016x" % (int.from_bytes(np.random.bytes(8), "little"))


def own_uids(scene):
    """A duplicated Drippy object carries its original's uid: it gets one of
    its own, at once, so the two never share water or a bake; the object the
    uid was first given to keeps it (the review of 2026-10-05). One made with
    Alt+D shares its original's mesh, which both would write: it gets a mesh
    of its own."""
    holders = {}
    # Over every scene of the file: a copy put into another scene, or an
    # object appended from another file, kept its uid and shared a session and
    # a bake with the first (the audit of 2026-11-24, F62). A linked object
    # keeps its uid; its library owns it.
    for obj in bpy.data.objects:
        if not is_drippy(obj) or obj.library is not None:
            continue
        holders.setdefault(obj.drippy.uid, []).append(obj)
        if obj.data.users > 1 and obj.library is None:
            obj.data = obj.data.copy()
    for uid, objs in holders.items():
        if len(objs) < 2:
            continue
        owner = _owners.get(uid)
        keep = next((o for o in objs if o.name_full == owner), objs[0])
        # The others get uids of their own and keep their bytes: on an object
        # appended from another file they are its own bake, not yet read; a
        # copy made in this session has none.
        for o in objs:
            if o is not keep:
                o.drippy.uid = new_uid()


def session_for(obj):
    p = obj.drippy
    if not p.uid:
        p.uid = new_uid()
    _owners.setdefault(p.uid, obj.name_full)
    entry = _sessions.get(p.uid)
    if entry is None:
        entry = Entry(core_loader.get().Session())
        _sessions[p.uid] = entry
        unread = set()
        data = get_bytes(obj, BAKE_KEY)
        if data and not entry.session.load_bake(data):
            unread.add(BAKE_KEY)
        layouts = obj.get(BAKE_LAYOUTS_KEY)
        if data and isinstance(layouts, str) and layouts:
            entry.bake_layouts = frozenset(layouts.split(","))
        held = get_bytes(obj, HELD_KEY)
        if p.frozen and held and not entry.session.load_held(held):
            unread.add(HELD_KEY)
        if unread:
            _unread[p.uid] = unread
        # Read once: kept on the object they went into every undo step, a
        # bake of a gigabyte made each step take half a second (the audit of
        # 2026-10-07, M2). Written again at each save. Bytes that could not
        # be read stay, for the save to write back.
        drop_bytes(obj)
    return entry.session


_blank = []


def peek_session(obj):
    """`obj`'s session where there is one, else an empty one that holds
    nothing, for a panel's draw, the status bar and an operator's poll:
    Blender forbids writing ID data there, and making a session gives the
    object a uid and takes its bake's bytes off it (the audit of 2026-11-24,
    F65). The clock makes the real one."""
    entry = _sessions.get(obj.drippy.uid) if obj.drippy.uid else None
    if entry is not None:
        return entry.session
    _ensure_timer()
    if not _blank:
        _blank.append(core_loader.get().Session())
    return _blank[0]


def get_bytes(obj, key):
    """The bytes kept under `key`, in one property or in parts; None for none.
    Parts are copied one at a time into one bytearray of their sum: joined,
    every part and its copy were alive beside the whole, about three times
    the bake."""
    data = obj.get(key)
    if isinstance(data, (bytes, bytearray)) and len(data) > 0:
        return bytes(data)
    sizes = []
    while True:
        part = obj.get("%s_%d" % (key, len(sizes)))
        if not isinstance(part, (bytes, bytearray)):
            break
        sizes.append(len(part))
        del part
    if not sizes:
        return None
    whole = bytearray(sum(sizes))
    at = 0
    for k, n in enumerate(sizes):
        whole[at:at + n] = obj.get("%s_%d" % (key, k))
        at += n
    return whole


def remove_bytes(obj, key):
    """The property `key` and its parts gone."""
    if key in obj:
        del obj[key]
    k = 0
    while "%s_%d" % (key, k) in obj:
        del obj["%s_%d" % (key, k)]
        k += 1


def drop_bytes(obj):
    """The bake and the held frame off the object, once they are in its
    session: they live in the .blend, and on the object only while it is
    saved. Bytes this add-on could not read stay (F149)."""
    if obj.library is not None:
        return
    for key in (BAKE_KEY, HELD_KEY):
        if key not in _unread.get(obj.drippy.uid, ()):
            remove_bytes(obj, key)
            if key == BAKE_KEY and BAKE_LAYOUTS_KEY in obj:
                del obj[BAKE_LAYOUTS_KEY]


def fans(me):
    """Each polygon's fan of triangles: how many each has, and where each
    polygon starts among the corners."""
    start = np.empty(len(me.polygons), dtype=np.int32)
    me.polygons.foreach_get("loop_start", start)
    total = np.empty(len(me.polygons), dtype=np.int32)
    me.polygons.foreach_get("loop_total", total)
    return start, np.maximum(total - 2, 0)


def corner_verts(me):
    corners = np.empty(len(me.loops), dtype=np.int32)
    me.attributes[".corner_vert"].data.foreach_get("value", corners)
    return corners


def triangles(me, ears=None, at=0, here=None):
    """The mesh's polygons as triangles, each a fan from its first corner:
    a quad (a, b, c, d) is (a, b, c) and (a, c, d), as Cinema 4D hands its
    quads to the engine; a concave polygon of more than four corners by its
    ears (fan_corners, which takes `ears`, `at` and `here`). Not Blender's
    loop triangles: those came out in another order for the same sphere on
    every run (measured 2026-10-04), and the shower amplifies any difference
    into other water."""
    corners = corner_verts(me)
    return np.ascontiguousarray(corners[fan_corners(me, corners, ears, at, here)], dtype=np.int32)


# The polygons of more than four corners by the layout of a mesh's polygons
# and corners (layout_key): the rows of fan_corners they fill and their
# corners there, worked out from one pose and kept for every later one.
# Clipped at each pose, a deforming surface would change its triangles from
# frame to frame, and Bake refuse it or its bake fit no frame where they
# changed. By the Drippy object's uid and the layout; the last few only;
# forgotten when a file opens.
_ears = {}
EARS_KEPT = 64


@dataclass
class Ears:
    """Which pose a layout's ears are worked out from where none are kept.
    `fresh`: from the pose read now, in the world as Bake's samples hold it
    (`here`), whatever is kept: Bake's first sample. `layouts`: the layouts a
    kept moving bake was made with, whose ears come from its first sample,
    `first_sample()` (the whole surface's points, every object's one after
    another), so every session reads them alike. `seen`: the layouts read.
    `owner`: the Drippy object's uid, whose ears they are: two Drippy objects
    on one layout each keep their own, as each bake was made with its own."""
    owner: str = ""
    fresh: bool = False
    layouts: frozenset = frozenset()
    first_sample: object = None
    seen: list = field(default_factory=list)


def layout_key(start, count, corners):
    """A layout of polygons and corners as a name that is the same in every
    session (Python's own hash of bytes is not)."""
    h = hashlib.blake2b(digest_size=16)
    for a in (np.array([len(count)], dtype=np.int64), start, count, corners):
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def fan_corners(me, corners=None, ears=None, at=0, here=None):
    """The corners (loops) of each triangle `triangles` hands in, three a
    row: the one place polygons are triangulated, so the texture bake's UVs
    stay on the triangles. A fan from each polygon's first corner, but for a
    concave polygon of more than four corners, which is clipped into its
    ears by the module (host::PolygonTriangles), as Houdini clips it: fanned,
    a Text object made mesh or a Boolean result got triangles across its
    notch (F56). Every polygon keeps its count of triangles, two fewer than
    its corners.

    The ears are worked out once for the mesh's layout and kept (_ears): from
    the pose `ears` names (`here` this mesh's points in the world, `at` where
    they start in the whole surface), else from the mesh's own points."""
    start, count = fans(me)
    first = np.repeat(start, count)
    # i = 1 .. total - 2 within each polygon.
    row = np.cumsum(count) - count
    offsets = np.arange(int(count.sum()), dtype=np.int32) - np.repeat(row, count) + 1
    tri = np.stack([first, first + offsets, first + offsets + 1], axis=1)
    big = np.nonzero(count > 2)[0]
    if len(big) == 0:
        return tri
    if corners is None:
        corners = corner_verts(me)
    layout = layout_key(start, count, corners)
    if ears is not None:
        ears.seen.append(layout)
    name = (ears.owner if ears is not None else "", layout)
    kept = None if ears is not None and ears.fresh else _ears.get(name)
    if kept is None:
        nv = len(me.vertices)
        pose = None
        if ears is not None and ears.fresh and here is not None:
            pose = here
        elif ears is not None and layout in ears.layouts and ears.first_sample is not None:
            whole = ears.first_sample()
            if whole is not None and at + nv <= len(whole):
                pose = whole[at:at + nv]
        if pose is None:
            co = np.empty(3 * nv, dtype=np.float32)
            me.vertices.foreach_get("co", co)
            pose = co.reshape(-1, 3)
        n = count[big] + 2
        loops = np.repeat(start[big], n) + np.arange(int(n.sum()), dtype=np.int32) - np.repeat(np.cumsum(n) - n, n)
        pts = np.ascontiguousarray(np.asarray(pose)[corners[loops]], dtype=np.float64)
        local = core_loader.get().polygon_triangles(pts, np.ascontiguousarray(n, dtype=np.int32))
        per = count[big]
        rows = np.repeat(row[big], per) + np.arange(int(per.sum()), dtype=np.int32) - np.repeat(np.cumsum(per) - per, per)
        kept = (rows, local + np.repeat(start[big], count[big])[:, None])
        _ears.pop(name, None)
        if len(_ears) >= EARS_KEPT:
            _ears.pop(next(iter(_ears)))
        _ears[name] = kept
    tri[kept[0]] = kept[1]
    return tri


def face_weights(me, name):
    """A face attribute's value per triangle (1 for a boolean that is on),
    or None where the mesh has no face attribute of that name."""
    a = me.attributes.get(name)
    if a is None or a.domain != "FACE":
        return None
    if a.data_type == "BOOLEAN":
        v = np.empty(len(me.polygons), dtype=bool)
        a.data.foreach_get("value", v)
        v = v.astype(np.float32)
    elif a.data_type in ("FLOAT", "INT"):
        v = np.empty(len(me.polygons), dtype=np.float32 if a.data_type == "FLOAT" else np.int32)
        a.data.foreach_get("value", v)
        v = v.astype(np.float32)
    else:
        return None
    return np.ascontiguousarray(np.repeat(v, fans(me)[1]))


def read_surface(objs, depsgraph, sl, with_position=False, sources=(), ears=None):
    """The surface's evaluated meshes as the module takes one: points (N, 3)
    in metres, turned and scaled as each stands in the world, with the first
    one's position only when asked (the others stand where they are from
    it); the triangles (M, 3), one object's after another's; each face
    attribute named in `sources` per triangle, None where no object has it;
    the first object's evaluated matrix; and how many points each object
    gave.

    The evaluated objects' matrices, not the scene's: a render evaluates its
    own copy of the scene, and the original keeps the viewport's frame (the
    review of 2026-10-05).

    `ears` says which pose a concave polygon's ears come from (Ears,
    fan_corners)."""
    all_pts, all_tris = [], []
    # Each name once: two sources naming one attribute appended its weights
    # twice per object, and the second object's water took the first's (the
    # audit of 2026-11-24, F58).
    sources = list(dict.fromkeys(sources))
    weights = {name: [] for name in sources}
    found = set()
    first = None
    base = 0
    for obj in objs:
        ev = obj.evaluated_get(depsgraph)
        me = ev.to_mesh()
        try:
            co = np.empty(3 * len(me.vertices), dtype=np.float32)
            me.vertices.foreach_get("co", co)
            m = np.array(ev.matrix_world, dtype=np.float64)
            pts = co.reshape(-1, 3).astype(np.float64) @ m[:3, :3].T
            if first is None:
                first = ev.matrix_world.copy()
                if with_position:
                    pts += m[:3, 3]
            else:
                # Where it stands from the first; the first itself is left as
                # it was turned, with nothing added and taken away again.
                pts += m[:3, 3] - (0.0 if with_position else np.array(first.translation, dtype=np.float64))
            pts = pts * sl
            tris = triangles(me, ears, base, pts)
            for name in sources:
                w = face_weights(me, name) if name else np.ones(len(tris), dtype=np.float32)
                if w is not None:
                    found.add(name)
                weights[name].append(w if w is not None else np.zeros(len(tris), dtype=np.float32))
        finally:
            ev.to_mesh_clear()
        all_pts.append(pts)
        all_tris.append(tris + base)
        base += len(pts)
    if first is None:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int32), {name: None for name in sources}, None, []
    pts = np.ascontiguousarray(np.concatenate(all_pts))
    tris = np.ascontiguousarray(np.concatenate(all_tris), dtype=np.int32)
    return pts, tris, {name: np.ascontiguousarray(np.concatenate(weights[name])) if name in found else None
                       for name in sources}, first, [len(p) for p in all_pts]


def typed(v):
    """The number the artist typed, from Blender's single-precision copy of
    it: 0.005 is held as 0.0049999999, and Cinema 4D, which keeps 0.005,
    then planned other water and baked another Height map (check_c4d_controls,
    2026-10-05). The shortest decimal that is the same single-precision
    number is the one typed, for any value of up to seven digits."""
    return float(str(np.float32(v)))


def values_of(obj):
    p = obj.drippy
    out = {}
    for c in core_loader.get().controls():
        if c["kind"] == "scene":
            continue
        v = getattr(p, "c_" + c["id"])
        out[c["id"]] = float(int(v)) if c["kind"] == "choice" else typed(v)
    return out


def growth_curve(obj, start, end):
    """The Growth control at every frame of the range, from its F-curve, as
    Bake reads it frame by frame; empty when it has no F-curve, or when NLA or
    a driver may move it, which only Bake reads. What tells a bake of a keyed
    Growth that its keys moved (the audit of 2026-11-24, F40)."""
    ad = obj.animation_data
    if ad is None or ad.action is None or len(ad.nla_tracks) > 0 or len(ad.drivers) > 0:
        return []
    curves = getattr(ad.action, "fcurves", None)
    if curves is None:
        # Blender 5's layered actions keep their curves per slot.
        from bpy_extras import anim_utils
        bag = anim_utils.action_get_channelbag_for_slot(ad.action, ad.action_slot)
        curves = bag.fcurves if bag is not None else None
    fc = curves.find("drippy.c_rain") if curves is not None else None
    if fc is None:
        return []
    return [typed(fc.evaluate(f)) for f in range(start, end + 1)]


def ask_for(obj, scene, interactive):
    p = obj.drippy
    start, end = frame_range(obj, scene)
    rate = fps(scene)
    ask = {
        "growth": growth_curve(obj, start, end),
        "values": values_of(obj),
        "seed": p.c_seed,
        "fps": rate,
        "frame_start": start,
        "frame_end": end,
        "current_frame": scene.frame_current,
        "now": (scene.frame_current + scene.frame_subframe) / rate,
        "interactive": interactive,
        "rendering": _rendering,
        "auto_update": p.auto_update,
        # Droplets as instances: the module hands them as matrices, and
        # write_droplets puts them on <name>_droplets through Geometry Nodes.
        "as_instances": p.as_instances,
        # The kinds of water the Output switches leave out (F20).
        "hidden": float(sum(kinds for sid, _, kinds in core_loader.get().output_switches()
                            if not getattr(p, sid))),
        "kind": any(getattr(p, "sel_on_%d" % k, False) for k in range(len(core_loader.get().kind_names()))),
        "age": p.age_on,
        "drop_id": p.drop_id_on,
        "velocity": p.velocity_on,
        # Where water came out of a source, for its map and its selections,
        # whenever there is one, as in Cinema 4D.
        "source": any(src.enabled for src in p.sources),
        # The wet map, at the surface's points, for its copy.
        "wet": p.wet_on,
        "freezing": p.frozen,
        "frozen_frame": p.frozen_frame,
    }
    return ask


# --- the water into Blender --------------------------------------------------

def write_water(obj, result, sl, at):
    """Into the Drippy object's own mesh; `at`: where the surface's first
    object stands, its evaluated matrix."""
    p = obj.drippy
    mesh = obj.data
    if mesh.is_editmode:
        return   # the artist is editing it; drawn again when they leave
    mesh.clear_geometry()
    pts = result["points"]
    tris = result["tris"]
    if len(tris) == 0:
        mesh.update()
        return
    if result["own_position"]:
        pts = pts + np.array(at.translation, dtype=np.float64) * sl
    co = (pts / sl).astype(np.float32).ravel()
    mesh.vertices.add(len(pts))
    mesh.loops.add(3 * len(tris))
    mesh.polygons.add(len(tris))
    # Straight into the attributes: a hundred times faster than through
    # vertices and loops (docs/superpowers/specs/2026-10-04-blender-addon-design.md).
    mesh.attributes["position"].data.foreach_set("vector", co)
    mesh.attributes[".corner_vert"].data.foreach_set("value", tris.ravel())
    mesh.polygons.foreach_set("loop_start", np.arange(0, 3 * len(tris), 3, dtype=np.int32))
    kind = result["kind"]
    if kind is not None:
        for k, name in enumerate(core_loader.get().kind_names()):
            if hasattr(p, "sel_on_%d" % k) and getattr(p, "sel_on_%d" % k):
                a = mesh.attributes.new(getattr(p, "sel_%d" % k) or name, "BOOLEAN", "FACE")
                a.data.foreach_set("value", kind == k)
    # A selection per flow source, of the triangles most of whose water is
    # its, named after it, as in Cinema 4D.
    if result["source_of"] is not None:
        for k, name in enumerate(result["source_names"]):
            a = mesh.attributes.new("source: " + name, "BOOLEAN", "FACE")
            a.data.foreach_set("value", result["source_of"] == k)
    for on, name, key in ((p.age_on, p.age_name or "age", "age"), (p.drop_id_on, p.drop_id_name or "dropid", "drop_id"),
                          (p.source_on, p.source_name or "source", "source")):
        if on and result[key] is not None:
            mesh.attributes.new(name, "FLOAT", "POINT").data.foreach_set("value", result[key])
    if p.velocity_on and result["velocity"] is not None:
        # Scene units a second; the engine hands out metres a second.
        v = (result["velocity"] / sl).astype(np.float32).ravel()
        mesh.attributes.new(p.velocity_name or "velocity", "FLOAT_VECTOR", "POINT").data.foreach_set("vector", v)
    mesh.update()
    if obj.matrix_world != Matrix.Identity(4):
        obj.matrix_world = Matrix.Identity(4)


def clear_water(obj):
    if not obj.data.is_editmode and len(obj.data.vertices):
        obj.data.clear_geometry()
        obj.data.update()


def status_text(obj):
    if not surfaces_of(obj):
        return "Pick a Surface for the rain"
    # As every host words it (host::Session::StatusLine).
    return "Status: " + peek_session(obj).status_line()


def source_value(src, c):
    """A flow source's control `c` (the module's source_controls) as the
    panel shows it, a percentage in per cent; the module takes it into the
    engine's units."""
    v = getattr(src, c["prop"])
    if c["kind"] == "choice":
        return float(src.bl_rna.properties[c["prop"]].enum_items[v].value)
    if c["kind"] == "value":
        return typed(v)
    return float(v)


def sources_for(d, weights):
    """The flow sources switched on, as the module takes them: each its
    panel's values by the host layer's ids and its strength per triangle
    (`weights`), `weights` by face attribute name. A source whose attribute
    the surface lacks gives no water, as a tag naming no selection."""
    out = []
    looks = core_loader.get().source_controls()
    for src in d.drippy.sources:
        if not src.enabled:
            continue
        w = weights.get(src.attribute)
        if w is None:
            continue
        entry = {"name": src.name, "weights": w}
        entry.update({c["id"]: source_value(src, c) for c in looks})
        out.append(entry)
    return out


def can_change_with_time(o):
    """Whether anything can move or deform `o` between two frames without the
    depsgraph saying so: animation or drivers on it or its mesh, a modifier, a
    constraint, shape keys, a parent (which may move)."""
    data = o.data
    # A rigid body moves without a key, a modifier or a parent: its water hung
    # where the object was at the first frame read (the audit of 2026-11-24,
    # F146).
    return (o.animation_data is not None or len(o.modifiers) > 0 or len(o.constraints) > 0 or o.parent is not None
            or getattr(o, "rigid_body", None) is not None
            or (data is not None and (data.animation_data is not None or getattr(data, "shape_keys", None) is not None)))


def evaluated_data(o, context):
    """`o`'s mesh as the water reads it: after its modifiers. The panels and
    Add Source read the original mesh, and a face attribute a Geometry Nodes
    modifier made was called missing while it gave water (the audit of
    2026-11-24, F153)."""
    return o.evaluated_get(context.evaluated_depsgraph_get()).data


def surface_for(obj, objs, depsgraph, sl, attributes):
    """read_surface's answer for `obj`'s surface, read again only where it
    changed or can change with time, or in a render; otherwise the last one:
    read on every frame, an unchanged surface was three quarters of a
    scrubbed frame (the audit of 2026-10-07, H10)."""
    entry = _sessions[obj.drippy.uid]
    key = ([o.name_full for o in objs], tuple(attributes), sl)
    last = entry.last_read
    if (_rendering or last is None or last[0] != key or obj.name in _surface_changed
            or any(can_change_with_time(o) for o in objs)):
        # A kept moving bake's layouts take their ears from its first sample.
        ears = Ears(owner=obj.drippy.uid, layouts=entry.bake_layouts, first_sample=entry.session.bake_first_sample)
        read = read_surface(objs, depsgraph, sl, sources=attributes, ears=ears)
        entry.last_read = (key, read)
        _surface_changed.discard(obj.name)
        return read
    return last[1]


def update(obj, scene, depsgraph=None, interactive=None):
    """Draw `obj`'s water at the frame shown."""
    if _reading_motion or not is_drippy(obj):
        return None
    if interactive is None:
        interactive = not bpy.app.background and not _rendering
    if depsgraph is None:
        depsgraph = bpy.context.evaluated_depsgraph_get()
    sl = scale_length(scene)
    sess = session_for(obj)
    entry = _sessions[obj.drippy.uid]
    live = [src for src in obj.drippy.sources if src.enabled]
    objs = surfaces_of(obj)
    pts, tris, weights, at, counts = surface_for(obj, objs, depsgraph, sl, [src.attribute for src in live])
    if len(tris) == 0:
        clear_water(obj)
        return None
    sources = sources_for(obj, weights)
    # Surface Offset is applied in the module, so the points read stay the
    # same when it moves: in the stamp, or the slider reached the engine only
    # when the surface changed (the audit of 2026-11-24, F08).
    offset = typed(obj.drippy.surface_offset) * sl
    stamp = repr(([(k, v) for d in sources for k, v in d.items() if k != "weights"], offset))
    # A new object only when it changed: building it costs a pass over it.
    changed = (entry.points is None or not np.array_equal(entry.points, pts) or not np.array_equal(entry.tris, tris)
               or entry.stamp != stamp
               or any(not np.array_equal(a["weights"], b) for a, b in zip(sources, entry.strengths)))
    if changed:
        # The points are already turned and sized as the surface stands; the
        # scale goes on only to say a moving bake was made at another size,
        # rounded so the float32 length of a turning matrix (1.0 at one angle,
        # 0.99999994 at the next) does not make every frame another object
        # and drop the bake (the audit of 2026-11-24, F09).
        size = tuple(round(v, 5) for v in at.to_scale())
        sess.set_object(pts, tris, (0.0, 0.0, -9.81), tuple(np.array(at.translation) * sl), size, offset, sources)
        entry.points, entry.tris, entry.stamp = pts, tris, stamp
        entry.strengths = [d["weights"] for d in sources]
    result = sess.frame(ask_for(obj, scene, interactive))
    if result is None:
        return None
    entry.tile_note = result["tile_note"]
    if result["drawn"]:
        write_water(obj, result, sl, at)
        if obj.drippy.wet_on:
            write_wet(obj, objs, counts, result["wet"], depsgraph, changed)
        write_droplets(obj, result, sl, at)
    if not obj.drippy.as_instances:
        remove_droplets(obj)
    if not obj.drippy.wet_on and not _rendering:
        remove_wet_copies(obj)
    if _rendering and obj.drippy.wet_on and result["drawn"] and result.get("wet") is None \
            and not getattr(update, "warned_wet", False):
        update.warned_wet = True
        print("Drippy: this render builds the surface finer than the bake, so its wet copy is drawn dry; bake with the levels the render uses.")
    if result["planned_for_render"] and not getattr(update, "warned", False):
        update.warned = True
        print("Drippy: rendering without a cache, so each frame plans up to itself. Bake for speed.")
    if result["planned"]:
        _ensure_timer()
    return result


# On the object holding a Drippy object's droplets as instances: its uid.
DROPLETS_OF = "_drippy_droplets_of"
DROPLETS_TREE = "Drippy droplets"


def droplets_object(d):
    return next((o for o in bpy.data.objects if o.get(DROPLETS_OF) == d.drippy.uid), None)


def remove_droplets(d):
    o = droplets_object(d)
    if o is not None:
        remove_object(o)


def remove_object(o):
    """An object the add-on made, and its mesh where nothing else uses it."""
    mesh = o.data
    bpy.data.objects.remove(o)
    if mesh is not None and mesh.users == 0:
        bpy.data.meshes.remove(mesh)


def _droplets_tree():
    """Geometry Nodes that put a copy of the condensation lens on every
    condensation point and of the splash droplet on every splash point, each
    turned and sized by its point's rotation and scale: the shapes ride in
    the same mesh, marked by `condensation_shape` and `splash_shape`."""
    tree = bpy.data.node_groups.get(DROPLETS_TREE)
    if tree is not None:
        return tree
    tree = bpy.data.node_groups.new(DROPLETS_TREE, "GeometryNodeTree")
    tree.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    tree.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    n, link = tree.nodes, tree.links.new
    given, out = n.new("NodeGroupInput"), n.new("NodeGroupOutput")

    def named(name, kind):
        a = n.new("GeometryNodeInputNamedAttribute")
        a.data_type = kind
        a.inputs["Name"].default_value = name
        return a.outputs["Attribute"]
    join = n.new("GeometryNodeJoinGeometry")
    for shape, points in (("condensation_shape", "condensation"), ("splash_shape", "splash")):
        sep = n.new("GeometryNodeSeparateGeometry")
        sep.domain = "POINT"
        link(given.outputs[0], sep.inputs["Geometry"])
        link(named(shape, "BOOLEAN"), sep.inputs["Selection"])
        put = n.new("GeometryNodeInstanceOnPoints")
        link(given.outputs[0], put.inputs["Points"])
        link(named(points, "BOOLEAN"), put.inputs["Selection"])
        link(sep.outputs["Selection"], put.inputs["Instance"])
        link(named("rotation", "QUATERNION"), put.inputs["Rotation"])
        link(named("scale", "FLOAT_VECTOR"), put.inputs["Scale"])
        link(put.outputs["Instances"], join.inputs[0])
    link(join.outputs[0], out.inputs[0])
    return tree


def _quaternions(r):
    """Rotation matrices (n, 3, 3), columns the axes, as quaternions w, x, y, z."""
    w = np.sqrt(np.maximum(0.0, 1.0 + r[:, 0, 0] + r[:, 1, 1] + r[:, 2, 2])) / 2.0
    x = np.sqrt(np.maximum(0.0, 1.0 + r[:, 0, 0] - r[:, 1, 1] - r[:, 2, 2])) / 2.0
    y = np.sqrt(np.maximum(0.0, 1.0 - r[:, 0, 0] + r[:, 1, 1] - r[:, 2, 2])) / 2.0
    z = np.sqrt(np.maximum(0.0, 1.0 - r[:, 0, 0] - r[:, 1, 1] + r[:, 2, 2])) / 2.0
    x = np.copysign(x, r[:, 2, 1] - r[:, 1, 2])
    y = np.copysign(y, r[:, 0, 2] - r[:, 2, 0])
    z = np.copysign(z, r[:, 1, 0] - r[:, 0, 1])
    return np.stack((w, x, y, z), axis=1)


def write_droplets(d, result, sl, at):
    """Droplets as instances: condensation and splash droplets as copies of their
    two shapes on an object of its own, `<name>_droplets`, through Geometry
    Nodes, as Cinema 4D hands out instances of the same shapes. A point per
    droplet carries `rotation`, `scale` and `kind` (0 condensation, 1 splash)."""
    if "mist_shape" not in result:
        return
    name = d.name + "_droplets"
    o = droplets_object(d)
    if o is None:
        mesh = bpy.data.meshes.new(name)
        o = bpy.data.objects.new(name, mesh)
        o[DROPLETS_OF] = d.drippy.uid
        for coll in d.users_collection or (bpy.context.scene.collection,):
            coll.objects.link(o)
        mod = o.modifiers.new("Drippy droplets", "NODES")
        mod.node_group = _droplets_tree()
    mesh = o.data
    mesh.clear_geometry()
    places = np.concatenate((result["mist"], result["splash"])).reshape(-1, 4, 3)
    nm = len(result["mist"])
    (mp, mt), (sp, st) = result["mist_shape"], result["splash_shape"]
    pos = places[:, 0]
    if result["own_position"]:
        pos = pos + np.array(at.translation, dtype=np.float64) * sl
    axes = np.transpose(places[:, 1:], (0, 2, 1))   # columns the axes
    size = np.linalg.norm(axes, axis=1)
    turn = axes / np.where(size > 0.0, size, 1.0)[:, None, :]
    if len(turn):
        flip = np.linalg.det(turn) < 0.0
        turn[flip, :, 2] *= -1.0
        size[flip, 2] *= -1.0
    shape_pts = np.concatenate((mp, sp)).reshape(-1, 3)
    co = np.concatenate((shape_pts, pos / sl)).astype(np.float32)
    nshape, n = len(shape_pts), len(places)
    tris = np.concatenate((mt, st + len(mp))).reshape(-1, 3).astype(np.int32)
    mesh.vertices.add(len(co))
    mesh.loops.add(3 * len(tris))
    mesh.polygons.add(len(tris))
    mesh.attributes["position"].data.foreach_set("vector", co.ravel())
    mesh.attributes[".corner_vert"].data.foreach_set("value", tris.ravel())
    mesh.polygons.foreach_set("loop_start", np.arange(0, 3 * len(tris), 3, dtype=np.int32))
    every = nshape + n

    def put(attr, kind, values, field="value"):
        mesh.attributes.new(attr, kind, "POINT").data.foreach_set(field, values)
    for attr, lo, hi in (("condensation_shape", 0, len(mp)), ("splash_shape", len(mp), nshape),
                         ("condensation", nshape, nshape + nm), ("splash", nshape + nm, every)):
        m = np.zeros(every, dtype=bool)
        m[lo:hi] = True
        put(attr, "BOOLEAN", m)
    quat = np.zeros((every, 4), dtype=np.float32)
    quat[:, 0] = 1.0
    if n:
        quat[nshape:] = _quaternions(turn)
    put("rotation", "QUATERNION", quat.ravel())
    scale = np.ones((every, 3), dtype=np.float32)
    scale[nshape:] = size / sl
    put("scale", "FLOAT_VECTOR", scale.ravel(), "vector")
    kinds = np.full(every, -1, dtype=np.int32)
    kinds[nshape:nshape + nm] = 0
    kinds[nshape + nm:] = 1
    put("kind", "INT", kinds)
    mesh.update()
    if o.matrix_world != Matrix.Identity(4):
        o.matrix_world = Matrix.Identity(4)


def tile_note(obj):
    """What Big Surface copies of the water shown, as every host says it."""
    entry = _sessions.get(obj.drippy.uid)
    return entry.tile_note if entry is not None and entry.tile_note else "Not planned yet"


def wet_copies(d):
    return [o for o in bpy.data.objects if o.get(WET_OF) == d.drippy.uid]


def remove_wet_copies(d, keep=()):
    for c in wet_copies(d):
        if c not in keep:
            remove_object(c)


def write_wet(d, objs, counts, wet, depsgraph, rebuilt):
    """The wet map on a copy of each surface object, `<name>_wet`: the
    surface itself is never changed, so a copy of it as Blender shows it,
    with its materials, carries the map, standing where it stands. Made anew
    when the surface changed shape, else only the map and its place are
    written. No map on a moving bake, which has none yet."""
    p = d.drippy
    name = p.wet_name or "wet"
    have = {c.get(WET_SURFACE): c for c in wet_copies(d)}
    at = 0
    kept = []
    for s, n in zip(objs, counts):
        c = have.pop(s, None)
        ev = s.evaluated_get(depsgraph)
        if c is None or rebuilt or len(c.data.vertices) != n:
            mesh = bpy.data.meshes.new_from_object(ev, preserve_all_data_layers=True, depsgraph=depsgraph)
            mesh.name = s.name + "_wet"
            if c is None:
                c = bpy.data.objects.new(s.name + "_wet", mesh)
                c[WET_OF] = p.uid
                c[WET_SURFACE] = s
                for coll in s.users_collection or (bpy.context.scene.collection,):
                    coll.objects.link(c)
            else:
                old = c.data
                c.data = mesh
                if old.users == 0:
                    bpy.data.meshes.remove(old)
            # Materials linked to the object rather than its mesh, as the
            # surface has them.
            for i, slot in enumerate(s.material_slots):
                if slot.link == "OBJECT" and i < len(c.material_slots):
                    c.material_slots[i].link = "OBJECT"
                    c.material_slots[i].material = slot.material
        if c.matrix_world != ev.matrix_world:
            c.matrix_world = ev.matrix_world.copy()
        a = c.data.attributes.get(name)
        if a is not None and (a.domain != "POINT" or a.data_type != "FLOAT"):
            c.data.attributes.remove(a)
            a = None
        if wet is not None and len(wet) >= at + n:
            if a is None:
                a = c.data.attributes.new(name, "FLOAT", "POINT")
            a.data.foreach_set("value", np.ascontiguousarray(wet[at:at + n], dtype=np.float32))
        elif a is not None:
            c.data.attributes.remove(a)
        c.data.update()
        kept.append(c)
        at += n
    if not _rendering:
        remove_wet_copies(d, keep=kept)


def update_all(scene, depsgraph=None):
    own_uids(scene)
    for obj in drippy_objects(scene):
        update(obj, scene, depsgraph)


def touch(obj):
    """A control changed: the water is drawn again soon, once however many
    changed together."""
    if not isinstance(obj, bpy.types.Object) or not is_drippy(obj):
        return
    _pending.add(obj.name)
    _ensure_timer()


# --- the clock ---------------------------------------------------------------

def _tick():
    """Main thread: draw again what was touched or whose plan landed, and
    keep the panel's status moving while a plan runs."""
    global _idle, _rendering
    # A render draws on its own thread and owns the water meanwhile: two
    # threads writing one mesh can crash Blender (the review of 2026-10-05).
    # A render that failed between its start and its end (a movie writer
    # that would not start) sent neither end, and the flag held the clock
    # still for good (the audit of 2026-11-24, F64): Blender is asked.
    if _rendering and not bpy.app.is_job_running("RENDER"):
        _rendering = False
    if _rendering:
        return 0.25
    scene = bpy.context.scene
    busy = False
    if scene:
        own_uids(scene)
    # Lock Interface for every scene holding a Drippy object, however it came
    # there (appended, linked, pasted): set only by Add and on opening, a
    # render could change the mesh while the viewport drew it (F66).
    for sc in bpy.data.scenes:
        if sc.library is None and not sc.render.use_lock_interface and drippy_objects(sc):
            lock_interface(sc)
    for obj in drippy_objects(scene) if scene else []:
        sess = session_for(obj)
        landed = sess.take_landed()
        if obj.name in _pending or landed:
            _pending.discard(obj.name)
            update(obj, scene)
        if sess.progress() >= 0.0:
            busy = True
        if textures_tick(obj, scene):
            busy = True
    _pending.clear()
    if scene:
        remove_orphan_copies(scene)
    redraw_status_bar(bool(scene) and bool(jobs(scene)))
    if busy:
        _idle = 0
        for window in bpy.context.window_manager.windows:
            for area in window.screen.areas:
                if area.type in ("PROPERTIES", "VIEW_3D"):
                    area.tag_redraw()
        return 0.1
    # One more round after the last plan ended: a plan clears its progress
    # just before it says it landed, and stopping at once could miss that.
    _idle += 1
    return 0.1 if _idle < 2 else None


def remove_orphan_copies(scene):
    """Wet copies whose Drippy object is gone, deleted or with Wet off, and
    droplets objects whose Drippy object is gone."""
    uids = {d.drippy.uid for d in drippy_objects(scene) if d.drippy.wet_on}
    for c in [o for o in scene.objects if WET_OF in o and o.get(WET_OF) not in uids]:
        remove_object(c)
    owners = {d.drippy.uid for d in drippy_objects(scene)}
    for c in [o for o in scene.objects if DROPLETS_OF in o and o.get(DROPLETS_OF) not in owners]:
        remove_object(c)


# --- Bake Textures ----------------------------------------------------------

def start_textures(d, scene, wait=False):
    """Bake Textures for `d`: at once from the bake of this water, or after
    baking the water first, as Cinema 4D does. None, or why it cannot."""
    from . import ops, texbake
    if texbake.folder_of(d) is None:
        return "Bake Textures: save the .blend first, or give the folder in full."
    if not any(getattr(d.drippy, "tex_" + m) for m in texbake.MAPS):
        return "Bake Textures: tick at least one map."
    depsgraph = bpy.context.evaluated_depsgraph_get()
    # In a window the frame plans on its thread, as the viewport does: drawn
    # as headless it planned on Blender's main thread and froze it (F151).
    update(d, scene, depsgraph, interactive=not bpy.app.background)
    sess = session_for(d)
    tex = texbake.surface_tex(surfaces_of(d), depsgraph, d.drippy.tex_uv, d.drippy.uid)
    said = sess.bake_textures(ask_for(d, scene, False), texbake.job_of(d, scene), tex, texbake.write, wait)
    if said == "no bake":
        if d.drippy.uid in _tex_waiting:
            return "Bake Textures: the water's bake did not finish."
        why = ops.start_bake(bpy.context, d)
        if why:
            return why
        d.drippy.tex_status = "Baking the water first"
        _tex_waiting.add(d.drippy.uid)
        if wait:
            import time
            while sess.baking():
                time.sleep(0.05)
            sess.take_landed()
            why = start_textures(d, scene, wait=True)
            _tex_waiting.discard(d.drippy.uid)
            return why
        _ensure_timer()
        return None
    if said != "started":
        return "Bake Textures: " + said
    d.drippy.tex_status = "Baking textures"
    if wait:
        say_outcome(d)
    else:
        _ensure_timer()
    return None


def textures_tick(d, scene):
    """The clock's share of Bake Textures: start it once the water's bake it
    waited for has landed, and say how it ended. True while one runs."""
    sess = session_for(d)
    uid = d.drippy.uid
    if uid in _tex_waiting:
        if sess.baking():
            return True
        if not sess.has_bake():
            _tex_waiting.discard(uid)
            d.drippy.tex_status = "Cancelled while the water was baked"
            return False
        # Still waiting while it starts: a bake that does not fit the water
        # is said, not baked again for ever.
        why = start_textures(d, scene)
        _tex_waiting.discard(uid)
        if why:
            d.drippy.tex_status = why
        return sess.texture_baking()
    say_outcome(d)
    return sess.texture_baking()


def say_outcome(d):
    """How the last Bake Textures ended, in its status line, as Cinema 4D
    words it; once."""
    sess = session_for(d)
    done = sess.texture_outcome()
    if done is None:
        return
    from . import texbake
    p = d.drippy
    maps = sum(1 for m in texbake.MAPS if getattr(p, "tex_" + m))
    if not done["started"] and done["cancelled"]:
        p.tex_status = "Cancelled while the water was baked"
    elif not done["started"] or done["failed"]:
        p.tex_status = done["why"] or sess.log(1).strip()
    elif done["cancelled"]:
        p.tex_status = "Cancelled after %d of %d frames, %d files" % (done["frames"], done["of"], done["files"])
    else:
        p.tex_status = "Baked %d frames, %d maps, %d files" % (done["frames"], maps, done["files"])


def cancel_textures(d):
    sess = session_for(d)
    if d.drippy.uid in _tex_waiting:
        _tex_waiting.discard(d.drippy.uid)
        sess.cancel()
        d.drippy.tex_status = "Cancelled while the water was baked"
    sess.cancel_textures()


def jobs(scene):
    """The bakes running, for the status bar: (Drippy object, what it does,
    the share done)."""
    out = []
    for d in drippy_objects(scene):
        sess = peek_session(d)
        if d.drippy.uid in _tex_waiting:
            out.append((d, "Baking the water first", max(sess.progress(), 0.0)))
        elif sess.texture_baking():
            out.append((d, "Baking textures", max(sess.texture_progress(), 0.0)))
        elif sess.baking():
            out.append((d, "Baking", max(sess.progress(), 0.0)))
    return out


def redraw_status_bar(shown):
    """Blender draws its status bar again only when told: setting its text
    tells it (status_text_set), which nothing else an addon can reach does.
    Only while a bar is there, and once more as it goes."""
    global _bar_shown
    if shown or _bar_shown:
        for window in bpy.context.window_manager.windows:
            window.workspace.status_text_set(None)
    _bar_shown = shown


def cancel_bake(d):
    """The X beside a bake's bar: Bake Textures stops, or the water's bake,
    which keeps the bake there was."""
    sess = session_for(d)
    if d.drippy.uid in _tex_waiting or sess.texture_baking():
        cancel_textures(d)
    elif sess.baking():
        sess.cancel()


def textures_status(d):
    sess = peek_session(d)
    if d.drippy.uid in _tex_waiting:
        share = sess.progress()
        return "Baking the water first %d%%" % int(max(share, 0.0) * 100)
    share = sess.texture_progress()
    if share >= 0.0:
        return "Baking textures %d%%" % int(share * 100)
    return d.drippy.tex_status


def _ensure_timer():
    """The clock, from the main thread only and never during a render;
    asked of Blender rather than remembered, since File > Open removes every
    timer (the review of 2026-10-05)."""
    global _idle
    if _rendering or threading.current_thread() is not threading.main_thread():
        return
    _idle = 0
    if not bpy.app.timers.is_registered(_tick):
        bpy.app.timers.register(_tick, first_interval=0.05)


def lock_interface(scene):
    """Blender runs frame handlers on one thread and draws the viewport on
    another, and changing a mesh in a handler during a render can crash it
    without Lock Interface (FLIP Fluids does the same). Set as soon as the
    scene has water: the render reads it before its own handlers run.
    Never on a linked scene: its settings are its library's, and writing
    one raised, which in the clock stopped its timer for good."""
    if scene.library is None and not scene.render.use_lock_interface:
        scene.render.use_lock_interface = True


# --- handlers -------------------------------------------------------------------

@bpy.app.handlers.persistent
def on_frame(scene, depsgraph=None):
    if _reading_motion:
        return
    update_all(scene, depsgraph)


@bpy.app.handlers.persistent
def on_depsgraph(scene, depsgraph):
    if _reading_motion:
        return
    changed = set()
    for u in depsgraph.updates:
        idb = getattr(u.id, "original", None)
        # A surface edited or moved, or a collection given or losing one;
        # never a Drippy object, whose own water written every frame would
        # draw it again for ever.
        if isinstance(idb, bpy.types.Collection) or (
                isinstance(idb, bpy.types.Object) and idb.type == "MESH" and not is_drippy(idb) and WET_OF not in idb
                and DROPLETS_OF not in idb
                and (u.is_updated_geometry or u.is_updated_transform)):
            changed.add(idb)
    if not changed:
        return
    for d in drippy_objects(scene):
        if d.drippy.surface_collection in changed or any(o in changed for o in surfaces_of(d)):
            _pending.add(d.name)
            _surface_changed.add(d.name)
            _ensure_timer()


@bpy.app.handlers.persistent
def on_render_init(scene, *args):
    global _rendering
    _rendering = True


@bpy.app.handlers.persistent
def on_render_done(scene, *args):
    global _rendering
    _rendering = False


@bpy.app.handlers.persistent
def on_save(*args):
    for scene in bpy.data.scenes:
        for obj in drippy_objects(scene):
            # A linked object is its library's to save; one that fails must
            # not keep the others' bakes out of the file.
            if obj.library is not None:
                continue
            try:
                save_object(obj, scene)
            except Exception as e:  # noqa: BLE001
                print("Drippy: the bake of %s was not saved: %s" % (obj.name, e))


@bpy.app.handlers.persistent
def on_saved(*args):
    """The bytes written into the file leave the object again."""
    for scene in bpy.data.scenes:
        for obj in drippy_objects(scene):
            drop_bytes(obj)


def put_bytes(obj, key, data):
    """`data` into the property `key`, or the property gone for None.
    Removed first: Blender cuts a byte property it already has at its first
    zero byte when it is set again, so a second save kept a few bytes of the
    bake (measured on 4.2 and 5.2, 2026-10-05)."""
    remove_bytes(obj, key)
    if data is None:
        return
    if len(data) <= BYTES_PER_PROPERTY:
        obj[key] = data
        return
    for k, at in enumerate(range(0, len(data), BYTES_PER_PROPERTY)):
        obj["%s_%d" % (key, k)] = data[at:at + BYTES_PER_PROPERTY]


def save_object(obj, scene=None):
    sess = session_for(obj)
    unread = _unread.get(obj.drippy.uid, set())
    bake = sess.save_bake(ask_for(obj, scene or bpy.context.scene, False))
    # Bytes this add-on could not read are written back as they are, until a
    # bake of its own replaces them (F149).
    if bake is not None or BAKE_KEY not in unread:
        put_bytes(obj, BAKE_KEY, bake)
        unread.discard(BAKE_KEY)
        layouts = _sessions[obj.drippy.uid].bake_layouts
        if bake is not None and layouts:
            obj[BAKE_LAYOUTS_KEY] = ",".join(sorted(layouts))
        elif BAKE_LAYOUTS_KEY in obj:
            del obj[BAKE_LAYOUTS_KEY]
    # The held frame with the scene, so it opens frozen without a
    # bake or any plan, as in Cinema 4D.
    held = sess.save_held(obj.drippy.frozen_frame) if obj.drippy.frozen else None
    if held is not None or HELD_KEY not in unread:
        put_bytes(obj, HELD_KEY, held)
        unread.discard(HELD_KEY)


def keep_controls(obj):
    """Every control written onto the object, so it keeps its values when a
    later add-on ships other ones (F11), and the object stamped."""
    p = obj.drippy
    for c in core_loader.get().controls():
        name = "c_" + c["id"]
        if hasattr(p, name) and p.get(name) is None:
            setattr(p, name, getattr(p, name))
    obj[CONTROLS_KEY] = CONTROLS_VERSION


def migrate(obj):
    """Controls an older .blend held, turned into what stands for them now:
    Whole Surface, which Sources Only turned the other way round (Alex and
    the user, 2026-10-06, F03). Kept only where it was changed, so off."""
    p = obj.drippy
    whole = p.get("c_wholesurface")
    if whole is not None:
        p.c_sourcesonly = not bool(whole)
        del p["c_wholesurface"]
    # An object from before the stamp keeps the values it opens with now,
    # which are what this add-on ships (F11). Those are what shipped when it
    # was saved only for a file from v0.4.0 on: a control left alone in an
    # older file takes today's value, which may differ from the one it was
    # saved under.
    if obj.library is None and obj.get(CONTROLS_KEY, 0) < CONTROLS_VERSION:
        keep_controls(obj)


@bpy.app.handlers.persistent
def on_load(*args):
    global _rendering
    _sessions.clear()
    _owners.clear()
    _unread.clear()
    _pending.clear()
    # Nothing of the file before carries over: a render flag left set held
    # the clock still (F64), a Bake Textures left waiting started by itself
    # in the next file (F147).
    _rendering = False
    _tex_waiting.clear()
    _surface_changed.clear()
    # Worked out again from the poses this file names (fan_corners).
    _ears.clear()
    for obj in bpy.data.objects:
        if is_drippy(obj):
            migrate(obj)
    for scene in bpy.data.scenes:
        if scene.library is None and drippy_objects(scene):
            lock_interface(scene)
        for obj in drippy_objects(scene):
            session_for(obj)



@bpy.app.handlers.persistent
def on_undo(*args):
    """Every Drippy object drawn again by the clock after an undo or redo."""
    for obj in bpy.data.objects:
        if is_drippy(obj):
            _pending.add(obj.name)
    _ensure_timer()


_HANDLERS = (
    ("frame_change_post", on_frame),
    ("depsgraph_update_post", on_depsgraph),
    ("render_init", on_render_init),
    ("render_complete", on_render_done),
    ("render_cancel", on_render_done),
    ("save_pre", on_save),
    ("save_post", on_saved),
    # A save that failed takes the bytes off the objects as well: left on, a
    # bake was held twice and copied into every undo step (F152).
    ("save_post_fail", on_saved),
    ("load_post", on_load),
    # Undo and redo run no control's update: the water of other controls
    # stayed on screen (F150).
    ("undo_post", on_undo),
    ("redo_post", on_undo),
)



def register():
    for name, fn in _HANDLERS:
        if hasattr(bpy.app.handlers, name):
            getattr(bpy.app.handlers, name).append(fn)


def unregister():
    if bpy.app.timers.is_registered(_tick):
        bpy.app.timers.unregister(_tick)
    for name, fn in _HANDLERS:
        lst = getattr(bpy.app.handlers, name, [])
        if fn in lst:
            lst.remove(fn)
    # Each bake and held frame back onto its object before the sessions go:
    # disabled, reloaded or reinstalled, the add-on dropped them, and the next
    # save wrote a file without them (the audit of 2026-11-24, F63).
    for obj in getattr(bpy.data, "objects", ()):
        try:
            if is_drippy(obj) and obj.library is None and obj.drippy.uid in _sessions:
                scene = obj.users_scene[0] if obj.users_scene else bpy.context.scene
                save_object(obj, scene)
        except Exception as e:  # noqa: BLE001
            print("Drippy: the bake of %s was not kept: %s" % (obj.name, e))
    for entry in _sessions.values():
        entry.session.cancel()
    _sessions.clear()
