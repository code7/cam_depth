# Build the unified launcher as a Nuitka standalone application.
#
# Usage (from D:\work\cam_depth):
#   powershell -ExecutionPolicy Bypass -File .\build_launcher.ps1
#   powershell -ExecutionPolicy Bypass -File .\build_launcher.ps1 -Console  # keep console for tracebacks
#   powershell -ExecutionPolicy Bypass -File .\build_launcher.ps1 -OneFile
#
# Output: build_nuitka\launcher.dist\CamDepth.exe (ship the whole folder, not just the exe)
#
# Nuitka writes its caches to %LOCALAPPDATA%\Nuitka by default, which can be
# denied or locked. Redirect to the project folder via NUITKA_CACHE_DIR.
#
# NOTE: keep this file ASCII-only. Windows PowerShell 5.1 reads BOM-less files
# as ANSI, and non-ASCII comments can corrupt the argument list.

param(
    [switch]$Console,
    [switch]$OneFile
)

$ErrorActionPreference = 'Stop'

$Root   = Split-Path -Parent $MyInvocation.MyCommand.Path
$Python = 'D:\work\wood_process\.venv\Scripts\python.exe'
$Vcam   = 'D:\work\wood_process\.venv\Lib\site-packages\vcamera'

if (-not (Test-Path $Python)) { throw "Python not found: $Python" }
if (-not (Test-Path $Vcam))   { throw "vcamera package not found: $Vcam" }

$env:NUITKA_CACHE_DIR = Join-Path $Root '.nuitka-cache'

$mode = if ($Console) { 'force' } else { 'disable' }

$nuitkaArgs = @(
    '-m', 'nuitka',
    '--standalone',
    '--assume-yes-for-downloads',
    '--enable-plugin=tk-inter',
    "--windows-console-mode=$mode",
    '--output-dir=build_nuitka',
    '--output-filename=CamDepth.exe',
    # Services are dispatched by name, so include the packages explicitly.
    '--include-package=services',
    '--include-package=frontend',
    '--include-package=common',
    '--include-package=vcamera',
    # Config file must ship next to the exe: services resolve ROOT\config.
    '--include-data-dir=config=config',
    # Camera SDK native DLLs / description files are not import-detectable.
    "--include-data-files=$Vcam\*.dll=vcamera/",
    "--include-data-files=$Vcam\*.xml=vcamera/"
)

if ($OneFile) {
    $nuitkaArgs = $nuitkaArgs | Where-Object { $_ -ne '--standalone' }
    $nuitkaArgs += '--onefile'
}

$nuitkaArgs += 'launcher.py'

Write-Host "NUITKA_CACHE_DIR = $env:NUITKA_CACHE_DIR"
Write-Host "Building: $Python $($nuitkaArgs -join ' ')"

Push-Location $Root
try {
    & $Python @nuitkaArgs
    if ($LASTEXITCODE -ne 0) { throw "Nuitka build failed, exit code $LASTEXITCODE" }
} finally {
    Pop-Location
}

$exe = if ($OneFile) {
    Join-Path $Root 'build_nuitka\CamDepth.exe'
} else {
    Join-Path $Root 'build_nuitka\launcher.dist\CamDepth.exe'
}

# ---------------------------------------------------------------- verify
if (-not (Test-Path $exe)) { throw "Build reported success but exe is missing: $exe" }

if (-not $OneFile) {
    $dist      = Split-Path -Parent $exe
    $cfgFile   = Join-Path $dist 'config\cam_config.enc'
    $vcamDlls  = @(Get-ChildItem (Join-Path $dist 'vcamera\*.dll') -ErrorAction SilentlyContinue)
    $tclOk     = Test-Path (Join-Path $dist 'tcl\init.tcl')

    if (-not (Test-Path $cfgFile))       { throw "Missing config in dist: $cfgFile" }
    if ($vcamDlls.Count -lt 20)          { throw "vcamera DLLs missing from dist (found $($vcamDlls.Count))" }
    if (-not $tclOk)                     { throw "Tcl runtime missing from dist (needed by tkinter)" }

    $totalMb = [math]::Round(((Get-ChildItem $dist -Recurse -File | Measure-Object Length -Sum).Sum / 1MB), 1)
    Write-Host "Verified: config=ok vcamera_dlls=$($vcamDlls.Count) tcl=ok size=${totalMb}MB"
}

Write-Host "Build complete: $exe"
