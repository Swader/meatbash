# Mirror UE 5.9 WinPlatform.Automation.cs StageBootstrapExecutable for Win64.
# Its automatic bootstrap cannot pass extra arguments. Mimalloc must be
# selected by the command line before the engine reads any project INI.
param([Parameter(Mandatory)][string]$Build,
      [Parameter(Mandatory)][string]$Engine,
      [Parameter(Mandatory)][string]$Output)
$ErrorActionPreference='Stop'
$uat="$Engine\Binaries\DotNET\AutomationTool"
$null=[Reflection.Assembly]::LoadFrom("$uat\EpicGames.Core.dll")
$null=[Reflection.Assembly]::LoadFrom("$uat\AutomationScripts\Platforms\Windows\net10.0\Win.Automation.dll")
$relative='Meatbash\Binaries\Win64\Meatbash.exe'
$game=(Resolve-Path -LiteralPath "$Build\$relative").Path
$arguments='Meatbash -mimalloc'
$iconFile="$PSScriptRoot\..\Build\Windows\Application.ico"
$icon=if(Test-Path -LiteralPath $iconFile){[GroupIconResource]::FromIco($iconFile)}else{[GroupIconResource]::FromExe($game)}
if(!$icon -or !$icon.Icons.Count){throw "Missing game icon on $game"}

# Output must be a new staging file. Keep the game and engine originals intact.
$resources=@{201=$relative;202=$arguments;205=''}
if(Test-Path -LiteralPath "$Build\Engine\Extras\Redist\en-us\GameInputRedist.msi"){$resources[206]=''}
[IO.File]::Copy("$Engine\Binaries\Win64\BootstrapPackagedGame-Win64-Shipping.exe",$Output,$false)
$writer=[ModuleResourceUpdate]::new($Output,$false)
try {
    $writer.SetIcons(101,$icon)
    foreach($id in $resources.Keys){
        $writer.SetData($id,[ResourceType]::RawData,[Text.Encoding]::Unicode.GetBytes($resources[$id]+[char]0))
    }
} finally { $writer.Dispose() }

$reader=[ModuleResourceLibary]::new($Output)
try {
    foreach($id in $resources.Keys){
        $actual=[Text.Encoding]::Unicode.GetString($reader.ReadResource($id,[ResourceType]::RawData))
        if($actual -cne ($resources[$id]+[char]0)){throw "Bootstrap resource $id failed verification in $Output"}
    }
} finally { $reader.Dispose() }
$published=[GroupIconResource]::FromExe($Output)
if($published.Icons.Count -ne $icon.Icons.Count){throw "Missing bootstrap icons in $Output"}
for($i=0;$i -lt $icon.Icons.Count;$i++){
    if(![Linq.Enumerable]::SequenceEqual($icon.Icons[$i].Data,$published.Icons[$i].Data)){
        throw "Failed to verify bootstrap icon $i in $Output"
    }
}
Write-Host "Verified $relative with arguments $arguments and $($icon.Icons.Count) icons"
