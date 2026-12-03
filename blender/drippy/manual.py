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

# The Drippy manual in Blender: a question mark in every panel's header and
# F1 over a control open the manual in the browser, at that panel's section.
#
# The site is the Blender build of the one manual (`pnpm run build:blender`
# in the repo's manual/ writes blender/manual-site/; a page's `host: blender`
# picks it), served from 127.0.0.1 by a small server of its own, as the
# Cinema 4D plugin serves its build and Edgy's add-on serves its own.
# Blender has no HTML view of its own, so the system browser shows it, as
# Blender's own F1 does; headless, the address is printed instead.

import http.server
import os
import threading

import bpy

PREFERRED_PORT = 8798   # 8797 Drippy in Cinema 4D, 8794 and 8795 Edgy

# The release zip carries the site inside the add-on; a checkout has it at
# blender/manual-site. realpath first: through the development junction the
# add-on folder resolves back to the repo.
_HERE = os.path.dirname(os.path.realpath(__file__))
_CANDIDATES = (
    os.path.join(_HERE, "manual-site"),
    os.path.abspath(os.path.join(_HERE, "..", "manual-site")),
)

PAGE = "objects/drippy-blender"
SOURCE_PAGE = "objects/drippy-source-blender"

# Panel class name -> its section of the manual.
ROUTES = {
    "DRIPPY_PT_main": PAGE + "/surface",
    "DRIPPY_PT_global": PAGE + "/global",
    "DRIPPY_PT_fluid": PAGE + "/fluid",
    "DRIPPY_PT_fluid_water": PAGE + "/fluid",
    "DRIPPY_PT_condensation": PAGE + "/fluid",
    "DRIPPY_PT_splashes": PAGE + "/fluid",
    "DRIPPY_PT_splash_streaks": PAGE + "/fluid",
    "DRIPPY_PT_sources": PAGE + "/sources",
    "DRIPPY_PT_names": PAGE + "/selections--attributes",
    "DRIPPY_PT_cache": PAGE + "/cache",
    "DRIPPY_PT_log": PAGE + "/cache",
    "DRIPPY_PT_wet": PAGE + "/texture-bake",
    "DRIPPY_PT_wet_settings": PAGE + "/texture-bake",
}

_server = None
_port = None
_lock = threading.Lock()


def site_dir():
    """The first place that holds a built site, else None."""
    env = os.environ.get("DRIPPY_MANUAL_DIR")
    for path in ((env,) if env else ()) + _CANDIDATES:
        if os.path.isfile(os.path.join(path, "index.html")):
            return path
    return None


def _open_external(handler):
    """/__open?u=<http(s) address>: a link out of the manual, opened in the
    system browser with a 204, as Cinema 4D's manual server does
    (c4d/drippy_manual_host.py, open_external; the link is
    manual/src/pages/ContentPage.tsx). A popup blocker cannot stop it.
    True when the request was this one."""
    import urllib.parse
    import webbrowser
    parts = urllib.parse.urlsplit(handler.path)
    if parts.path != "/__open":
        return False
    url = urllib.parse.parse_qs(parts.query).get("u", [""])[0]
    if urllib.parse.urlsplit(url).scheme not in ("http", "https") or any(c in url for c in "\r\n"):
        handler.send_error(400, "not a web address")
        return True
    webbrowser.open(url)
    handler.send_response(204)
    handler.end_headers()
    return True


class _Server(http.server.ThreadingHTTPServer):
    # Without it a second Blender could bind the port the first one listens
    # on rather than falling back to a free one.
    allow_reuse_address = False


def start_server():
    """The server, started once; its port. RuntimeError when no site is
    built."""
    global _server, _port
    with _lock:
        if _server is not None:
            return _port
        site = site_dir()
        if site is None:
            raise RuntimeError("The Drippy manual is not built: run `pnpm run build:blender` in the repo's "
                               "manual folder, which writes blender/manual-site")

        class Handler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=site, **kwargs)

            def log_message(self, *args):
                pass

            def do_GET(self):
                if not _open_external(self):
                    super().do_GET()

        try:
            server = _Server(("127.0.0.1", PREFERRED_PORT), Handler)
        except OSError:
            server = _Server(("127.0.0.1", 0), Handler)
        _server, _port = server, server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return _port


def stop_server():
    global _server, _port
    with _lock:
        if _server is not None:
            _server.shutdown()
            _server.server_close()
            _server = _port = None


def url_for(route=""):
    return "http://127.0.0.1:%d/" % start_server() + ("#/" + route if route else "")


def open_manual(route=""):
    url = url_for(route)
    if bpy.app.background:
        print("Drippy manual: %s" % url)
    else:
        import webbrowser
        webbrowser.open(url)
    return url


def _field_routes():
    """(pattern, route) for F1: each control to the section of the panel
    that draws it, a source's fields to the source page."""
    from . import panels
    out = []
    # Both Modes' controls, as the host layer places them (panels.section).
    glob = panels.global_names(False) + panels.global_names(True)
    fluid = [n for big in (False, True) for s in ("fluidtop",) + panels.FLUID_SECTIONS for n in panels.section(s, big)]
    for names, panel in ((glob, "DRIPPY_PT_global"), (fluid, "DRIPPY_PT_fluid")):
        # Headings in the lists are capitalised; controls are ids.
        fields = [n[1:] if n.startswith("@") else "c_" + n for n in names if n and not n[0].isupper()]
        out.append((r"^bpy\.types\.DrippyProps\.(%s)$" % "|".join(fields), ROUTES[panel]))
    out += [
        (r"^bpy\.types\.DrippyProps\.(surface|surface_collection)$", ROUTES["DRIPPY_PT_main"]),
        (r"^bpy\.types\.DrippyProps\.as_instances$", ROUTES["DRIPPY_PT_fluid"]),
        (r"^bpy\.types\.DrippyProps\.(sources|source_index)$", ROUTES["DRIPPY_PT_sources"]),
        (r"^bpy\.types\.DrippyProps\.(sel_|age_|drop_id_|source_on|source_name|velocity_|wet_)",
         ROUTES["DRIPPY_PT_names"]),
        (r"^bpy\.types\.DrippyProps\.(c_wetreach|c_wetdry)$", ROUTES["DRIPPY_PT_wet_settings"]),
        (r"^bpy\.types\.DrippyProps\.tex_", ROUTES["DRIPPY_PT_wet"]),
        (r"^bpy\.types\.DrippySource\.(own_|run_speed|length|height|streaks_stay)", SOURCE_PAGE + "/overrides"),
        (r"^bpy\.types\.DrippySource\.", SOURCE_PAGE + "/source"),
        # The Cache panel's own switches and anything not named above.
        (r"^bpy\.types\.DrippyProps\.", ROUTES["DRIPPY_PT_cache"]),
    ]
    return out


def _manual_map():
    """Blender's F1 asks this on every press; no site, no match."""
    try:
        port = start_server()
    except RuntimeError:
        return "", ()
    return "http://127.0.0.1:%d/#/" % port, tuple(_field_routes())


def header_button(panel):
    """The question mark in a panel's header, to its section."""
    op = panel.layout.operator("drippy.open_manual", text="", icon="HELP", emboss=False)
    op.route = ROUTES[type(panel).__name__]


class DRIPPY_OT_open_manual(bpy.types.Operator):
    bl_idname = "drippy.open_manual"
    bl_label = "Drippy Manual"
    bl_description = "Open the Drippy manual in the browser, at this panel"
    bl_options = {"INTERNAL"}

    route: bpy.props.StringProperty(default="")

    def execute(self, context):
        try:
            url = open_manual(self.route)
        except RuntimeError as e:
            self.report({"ERROR"}, str(e))
            return {"CANCELLED"}
        self.report({"INFO"}, "Opened %s" % url)
        return {"FINISHED"}


def register():
    bpy.utils.register_class(DRIPPY_OT_open_manual)
    bpy.utils.register_manual_map(_manual_map)


def unregister():
    bpy.utils.unregister_manual_map(_manual_map)
    bpy.utils.unregister_class(DRIPPY_OT_open_manual)
    stop_server()
