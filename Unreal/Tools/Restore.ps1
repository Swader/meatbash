param([string]$Engine="$HOME\Epic Games\UE_5.9\Engine")
$ErrorActionPreference='Stop'
Set-Location "$PSScriptRoot\.."
$base=(Resolve-Path '..').Path
$ref=Join-Path $base '.git\references-mb\meatbash-bell-street'
if (!(Test-Path "$ref\.git")) {
    git -c credential.helper= -c "credential.helper=!gh auth git-credential" clone --no-checkout https://github.com/Swader/meatbash-bell-street.git $ref
    if ($LASTEXITCODE) {throw 'Bell Street private source is required'}
    git -C $ref checkout --detach 5ffdcc8
    if ($LASTEXITCODE) {throw 'Could not resolve the art revision'}
}
$revision=git -C $ref rev-parse --short=7 HEAD
if ($revision -ne '5ffdcc8') {throw "The art checkout is at $revision. Preserve local changes and provide revision 5ffdcc8 to Tools/Art.ps1."}
& "$PSScriptRoot\Build.ps1" -Engine $Engine
if ($LASTEXITCODE) {throw 'Editor build failed'}
& "$PSScriptRoot\Art.ps1" -Art "$ref\src\art" -Engine $Engine
if ($LASTEXITCODE) {throw 'Media import failed'}
