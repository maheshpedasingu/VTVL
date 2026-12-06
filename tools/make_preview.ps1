# Builds the preview page (vtvl_preview.html, generated: never committed) from DC-7's linked run at the 0 deg tower,
# with the owner's visual stand-in models (E3-A1). Run from anywhere:  powershell -File tools\make_preview.ps1
# The models are looked up in the Downloads folder by name; pass -Ship / -Earth / -Moon to use other files.
param(
    [string]$Ship  = "$HOME\Downloads\spacex_starship_ship_24__booster_7_v4.glb",
    [string]$Earth = "$HOME\Downloads\Earth_1_12756.glb",
    [string]$Moon  = "$HOME\Downloads\moon.glb",
    [string]$Build = "build\windows-msvc\Release",
    [string]$Out   = "vtvl_preview.html"
)
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
foreach ($f in @($Ship, $Earth, $Moon)) {
    if (-not (Test-Path $f)) { Write-Error "model not found: $f (pass -Ship, -Earth or -Moon)" }
}
$plan = Join-Path $root "runs\dc3_glide_study\margin_481.267.csv"
$rbc = Join-Path $root "runs\rbc"
if (-not (Test-Path $plan)) { Write-Error "DC-3's plan not found: $plan (it comes with VTVL_DC3_gate.zip)" }
if (-not (Test-Path (Join-Path $rbc "R2200_S500_run1"))) { Write-Error "the RB-c vehicle not found under $rbc (VTVL_DC3_glide.zip)" }
Push-Location (Join-Path $root "python")
try {
    python -m vtvl.preview_earth_moon --build-dir (Join-Path $root $Build) --out (Join-Path $root $Out) --dc7 `
        --dc3-plan $plan --rbc $rbc --glb $Ship --earth-glb $Earth --moon-glb $Moon
    if ($LASTEXITCODE -ne 0) { Write-Error "the preview build failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}
