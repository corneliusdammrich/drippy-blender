# Builds drippy_core_py, the engine and the host layer as a Python module,
# for the Pythons Blender bundles: 3.11 (Blender 4.2 to 5.0) and 3.13 (5.1
# and later). Each into blender\build\<cp3xx>, the module then copied to
# blender\drippy\core\win-<cp3xx>\, where the addon loads it from.
#
# Usage: blender\build_module.ps1 [-Python 3.11|3.13|all]
param([string]$Python = "all")
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot

function Find-Python([string]$dotVer) {
    $xy = $dotVer -replace '\.', ''
    foreach ($exe in @((Join-Path $env:LOCALAPPDATA "Programs\Python\Python$xy\python.exe"), "C:\Program Files\Python$xy\python.exe")) {
        if (Test-Path $exe) { return $exe }
    }
    $viaLauncher = & py "-$dotVer" -c "import sys; print(sys.executable)" 2>$null
    if ($viaLauncher -and (Test-Path $viaLauncher)) { return $viaLauncher }
    throw "Python $dotVer not found"
}

# The private repo's one version file; the public source (export_public.py)
# carries no c4d/ and has the same version in VERSION.txt instead.
$versionH = Join-Path $here "..\c4d\source\drippy_version.h"
$version = if (Test-Path $versionH) {
    (Select-String -Path $versionH -Pattern 'DRIPPY_VERSION\s+"([^"]+)"').Matches[0].Groups[1].Value
} else {
    (Get-Content (Join-Path $here "..\VERSION.txt") -TotalCount 1).Trim()
}
$pythons = if ($Python -eq "all") { @("3.11", "3.13") } else { @($Python) }
foreach ($dotVer in $pythons) {
    $exe = Find-Python $dotVer
    $tag = "cp" + ($dotVer -replace '\.', '')
    $build = Join-Path $here "build\$tag"
    $cmakeArgs = @("-S", (Join-Path $here "module"), "-B", $build, "-DPython_EXECUTABLE=$exe", "-DDRIPPY_VERSION=$version")
    & cmake @cmakeArgs
    if ($LASTEXITCODE -ne 0) { throw "cmake configure failed for $tag" }
    & cmake --build $build --config Release
    if ($LASTEXITCODE -ne 0) { throw "build failed for $tag" }
    $pyd = Get-ChildItem $build -Recurse -Filter "drippy_core_py*.pyd" | Where-Object { $_.FullName -match '\\Release\\' } | Select-Object -First 1
    if (-not $pyd) { throw "no drippy_core_py*.pyd under $build" }
    $dest = Join-Path $here "drippy\core\win-$tag"
    New-Item -ItemType Directory -Force $dest | Out-Null
    Copy-Item $pyd.FullName $dest -Force
    # A build that ran is current, whatever it found to do: copied, the
    # module keeps its link time, and after an edit that links nothing anew
    # check_addon called it older than its sources however often it was built.
    (Get-Item (Join-Path $dest $pyd.Name)).LastWriteTimeUtc = [DateTime]::UtcNow
    # The module must import nothing but Python and the system: a C++ runtime
    # import would bind to Blender's older one (CMakeLists.txt).
    # Not found, the refusal was skipped without a word (F161).
    $dumpbin = Get-ChildItem "C:\Program Files\Microsoft Visual Studio" -Recurse -Filter dumpbin.exe -ErrorAction SilentlyContinue | Where-Object { $_.FullName -match 'Hostx64\\x64' } | Select-Object -First 1
    if (-not $dumpbin) { throw "no dumpbin.exe (Visual Studio's Hostx64\x64): the module's imports cannot be checked" }
    $imports = & $dumpbin.FullName /dependents (Join-Path $dest $pyd.Name) | Where-Object { $_ -match '\.dll' } | ForEach-Object { $_.Trim() }
    $bad = $imports | Where-Object { $_ -match '^(msvcp|vcruntime|api-ms-win-crt)' }
    if ($bad) { throw "$($pyd.Name) imports a C++ runtime: $($bad -join ', ')" }
    Write-Host "built $tag -> $dest\$($pyd.Name)"
}
