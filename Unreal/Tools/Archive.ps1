# Local Win64 handoff. Exclude all saves, automation output and raw captures.
param([string]$Build="$PSScriptRoot\..\Builds\Playtest\Windows",
      [string]$Archive="$PSScriptRoot\..\Builds\Meatbash-Win64.zip")
$ErrorActionPreference='Stop'
$root=(Resolve-Path -LiteralPath $Build).Path
if (!(Test-Path -LiteralPath "$root\Meatbash.exe")) { throw "No packaged game at $root" }
if (Test-Path -LiteralPath $Archive) { throw "Choose a new archive name. $Archive already exists." }
$files = @{}
foreach ($item in (Get-ChildItem -LiteralPath $root -File -Recurse)) {
    $relative = [IO.Path]::GetRelativePath($root,$item.FullName).Replace('\','/')
    if ($relative -match '(^|/)Saved/' -or $item.Extension -eq '.pdb') {continue}
    $files[$relative]=$item.FullName
}
$readme=Get-Content -LiteralPath "$PSScriptRoot\..\README.md" -Raw
$quick=$readme.Substring($readme.IndexOf('| Action | Key |'))
$quick=$quick.Substring(0,$quick.IndexOf('## ', $quick.IndexOf('### Campaign')+13)-1)
$guide="# Meatbash • Bell Street" + [Environment]::NewLine + [Environment]::NewLine +
    "Private Windows playtest with graphic fictional violence. Extract the whole archive and start Meatbash.exe. Leave Engine and Meatbash next to it. Press Escape for the six slots. The campaign starts in slot 1. Changes to each street save separately. The game can slow down during a large collapse." +
    [Environment]::NewLine + [Environment]::NewLine + $quick
$guide | Set-Content -LiteralPath "$PSScriptRoot\..\Builds\Play.md" -Encoding utf8
$files['Play.md']=(Resolve-Path -LiteralPath "$PSScriptRoot\..\Builds\Play.md").Path
$zip=[IO.Compression.ZipFile]::Open($Archive,[IO.Compression.ZipArchiveMode]::Create)
try {
    foreach ($pair in $files.GetEnumerator()) {
        [void][IO.Compression.ZipFileExtensions]::CreateEntryFromFile($zip,$pair.Value,$pair.Key,[IO.Compression.CompressionLevel]::Fastest)
    }
} finally { $zip.Dispose() }
$zip=[IO.Compression.ZipFile]::OpenRead($Archive)
try {
    if($zip.Entries.Count -ne $files.Count){throw 'Entry count mismatch'}
    foreach ($entry in $zip.Entries) {
        $stream=$entry.Open()
        try {
            $actual=Get-FileHash -InputStream $stream -Algorithm SHA256
            $expected=Get-FileHash -LiteralPath $files[$entry.FullName] -Algorithm SHA256
            if ($actual.Hash -ne $expected.Hash) {throw "Mismatch at $($entry.FullName)"}
        } finally { $stream.Dispose() }
    }
} finally { $zip.Dispose() }
Write-Output "Verified $($files.Count) files"
Get-FileHash -LiteralPath $Archive -Algorithm SHA256 | Format-List
