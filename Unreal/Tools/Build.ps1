param([string]$Engine = "$HOME\Epic Games\UE_5.9\Engine", [switch]$Game)
$ErrorActionPreference = 'Stop'
$project = (Resolve-Path "$PSScriptRoot\..\Meatbash.uproject").Path
if (Test-Path -LiteralPath "$PSScriptRoot/../Saved/Retention.json" -PathType Leaf) {
    & node "$PSScriptRoot/Retention.mjs" --automatic
    if ($LASTEXITCODE) {throw 'Could not verify local playtest retention'}
}
$target = if ($Game) {'Meatbash'} else {'MeatbashEditor'}
& "$Engine\Build\BatchFiles\Build.bat" $target Win64 Development "-Project=$project" -WaitMutex -NoHotReloadFromIDE
exit $LASTEXITCODE
