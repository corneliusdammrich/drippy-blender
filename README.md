# Drippy for Blender

Version 0.6.0.

[Drippy](https://corneliusdammrich.com) puts realistic rain on a surface: droplets that sit still, droplets that run down at different speeds, streaks behind them, drops that merge, and drips that hang and fall from overhangs.
It is procedural, not a fluid simulation, and every frame can be scrubbed on the timeline.

This repository is the complete source of the Drippy add-on for Blender (4.2 LTS and later, Windows and Apple Silicon Macs) and of `drippy_core_py`, the compiled Python module the add-on loads and does all of its work in.
It is published so that everyone who receives the add-on and its compiled module also receives their source, as the GNU General Public License requires.

The Drippy plugins for Cinema 4D and Houdini are separate commercial products and are not part of this repository or its licence.

## What is here

```
blender/drippy/     the add-on (Python)
blender/module/     the nanobind module and its CMake build
blender/build_module.ps1      the Windows build script, unchanged from the product repository
blender/build_module_mac.sh   the Mac build script, likewise
cpp/source/         the engine
cpp/host/           the host layer the module is built on
```

The C++ files are exactly the ones the module compiles in; the export that writes this repository computes them from the build.

## Building

Requirements on Windows:

- Windows, Visual Studio 2022 with the C++ workload, CMake 3.20 or newer, git.
- A python.org CPython of the version the target Blender bundles (Blender's own Python carries no headers):
  CPython 3.11 for Blender 4.2 to 5.0 (`cp311`), CPython 3.13 for Blender 5.1 and later (`cp313`).
- Network access on the first configure: CMake fetches [nanobind](https://github.com/wjakob/nanobind) v2.14.0.

```powershell
powershell -File blender\build_module.ps1                 # both cp311 and cp313
powershell -File blender\build_module.ps1 -Python 3.11    # one
```

Or by hand:

```powershell
cmake -S blender\module -B blender\build\cp311 -DPython_EXECUTABLE=<path to python 3.11> -DDRIPPY_VERSION=0.6.0
cmake --build blender\build\cp311 --config Release
```

The script copies the module to `blender\drippy\core\win-cp3xx\`, where the add-on loads it from.
A compiled Python module is tied to one CPython ABI, so the cp311 and cp313 modules are different binaries from identical source.
The module links the C++ runtime statically, because Blender loads its own older one before any add-on.

On an Apple Silicon Mac, with the Xcode command line tools, CMake 3.20 or newer, git and the python.org CPython of each version:

```bash
bash blender/build_module_mac.sh <path to python3.11> <path to python3.13>
```

The script copies each module to `blender/drippy/core/mac-cp3xx/`, where the add-on loads it from on a Mac.

To install, zip the `blender\drippy` folder (with its `core` folder) and use Install from Disk in Blender's add-on preferences.

## Version

`VERSION.txt` and the git tag name the Drippy release this source corresponds to.
Every release is one commit here, so the source of any shipped add-on is the tag with the same version.

## Licence

GPL-3.0-or-later.
The full text is in `LICENSE`, and every source file carries the notice.

The author is the sole copyright holder and also conveys the engine and host-layer files under a separate proprietary licence as part of the Drippy plugins for Cinema 4D and Houdini.
That does not affect your rights under the GPL: what you received here, you received under the GPL.

Third-party components and their licences are listed in `THIRD-PARTY-LICENSES.txt`.

## Contributing

This repository does not accept pull requests: it is regenerated from the product repository on every release, so anything committed here directly would be overwritten, and the dual licence above holds only while one person holds the copyright to all of this code.
Bug reports and questions are welcome through [corneliusdammrich.com](https://corneliusdammrich.com).
Fork it, of course - that is what the licence is for.
