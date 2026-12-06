# Builds the mission preview page from DC-7's linked run at the 0 deg tower. Run from anywhere:
#     powershell -File tools\make_preview.ps1
# Writes vtvl_preview.html (generated, not committed) at the repository root. With -Publish it also copies it to
# preview\vtvl_preview.html, the copy kept in the repository so anyone who clones it can open the page locally.
# The 3D models are optional (E3-A1 visual stand-ins). They are looked up in your Downloads folder by name; pass
# -Ship / -Earth / -Moon to use other files. A model that is not found is left out, and the page draws a simple shape
# (or a plain Earth / Moon) instead.
param(
    [string]$Ship  = "$HOME\Downloads\spacex_starship_ship_24__booster_7_v4.glb",
    [string]$Earth = "$HOME\Downloads\Earth_1_12756.glb",
    [string]$Moon  = "$HOME\Downloads\moon.glb",
    [string]$Build = "build\windows-msvc\Release",
    [string]$Out   = "vtvl_preview.html",
    [switch]$Publish
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$models = @()
foreach ($m in @(@("--glb", $Ship, "Starship"), @("--earth-glb", $Earth, "Earth"), @("--moon-glb", $Moon, "Moon"))) {
    if (Test-Path $m[1]) { $models += @($m[0], $m[1]) }
    else { Write-Warning "$($m[2]) model not found ($($m[1])): the page is built without it" }
}
$exe = Join-Path $root "$Build\vtvl_orbit.exe"
if (-not (Test-Path $exe)) { Write-Error "vtvl_orbit not found under ${Build}: build the project first (see README)" }
Push-Location (Join-Path $root "python")
try {
    python -m vtvl.preview_earth_moon --build-dir (Join-Path $root $Build) --out (Join-Path $root $Out) --dc7 @models
    if ($LASTEXITCODE -ne 0) { Write-Error "the preview build failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}
if ($Publish) {
    $dest = Join-Path $root "preview"
    New-Item -ItemType Directory -Force $dest | Out-Null
    Copy-Item (Join-Path $root $Out) (Join-Path $dest "vtvl_preview.html") -Force
    Write-Host "copied to preview\vtvl_preview.html: commit and push it to update the repository's copy"
}
