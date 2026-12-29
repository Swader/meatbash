param([string]$Engine="$HOME\Epic Games\UE_5.9\Engine",
      [string]$Target="$PSScriptRoot\..\Builds\Playtest")
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..").Path
$Target=[IO.Path]::GetFullPath($Target)
& "$Engine\Build\BatchFiles\RunUAT.bat" BuildCookRun -WaitForUATMutex -ubtargs=-WaitMutex "-project=$root\Meatbash.uproject" -noP4 -unattended -platform=Win64 -clientconfig=Development -build -cook -map=/Engine/Maps/Entry -stage -NoBootstrapExe -pak -archive "-archivedirectory=$target" -utf8output
if ($LASTEXITCODE) {throw "UE packaging failed with exit code $LASTEXITCODE"}
$launcher="$target\Launch-$([Guid]::NewGuid().ToString('N')).exe"
& "$PSScriptRoot\StageBootstrap.ps1" -Build "$target\Windows" -Engine $Engine -Output $launcher
[IO.File]::Move($launcher,"$target\Windows\Meatbash.exe",$true)
Copy-Item -LiteralPath "$root\Credits.txt" -Destination "$target\Windows\Credits.txt"
if (Test-Path -LiteralPath "$PSScriptRoot/../Saved/Retention.json" -PathType Leaf) {
    & node "$PSScriptRoot/Retention.mjs" --automatic
    if ($LASTEXITCODE) {throw 'Could not verify local playtest retention'}
}
