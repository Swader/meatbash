# Export the marked 132-frame failure or the entire street run, including first use of assets.
param([string]$Engine="$HOME\Epic Games\UE_5.9\Engine",[switch]$ExportOnly,[string]$Folder="$PSScriptRoot/../Saved/Insights",
      [ValidateSet("Stress","Profile")][string]$Mode="Stress",[string]$Build,[switch]$NamedEvents)
$ErrorActionPreference='Stop'
$root=(New-Item $Folder -ItemType Directory -Force).FullName
$name=if($Mode -eq 'Stress') {'Market'} else {'Street'}
$trace=Join-Path $root "$name.utrace"
if(!$ExportOnly) {
if(Test-Path $trace) {throw "Choose a new folder for the next capture."}
if ($Build) {
    & "$PSScriptRoot/VerifyPackage.ps1" -Build $Build -Modes @($Mode) -LogDirectory $root -TracePath $trace -NamedEvents:$NamedEvents
} else {
    & "$PSScriptRoot/Run.ps1" $Mode -Engine $Engine -TracePath $trace -NamedEvents:$NamedEvents
    Copy-Item "$PSScriptRoot/../Saved/$Mode.log" $root
}
}
if(!(Test-Path $trace)){throw "No UE trace in $root"}
$exe="$Engine\Binaries\Win64\UnrealInsights.exe"
$exports=[ordered]@{
    Timers='ExportTimerStatistics'
    Events='ExportTimingEvents'
    Threads='ExportThreads'
    Names='ExportTimers'
}
foreach($task in $exports.Keys) {
    $file=Join-Path $root "$task.csv"
    # Insights accepts a path relative to the process working directory
    # only in some contexts. Use its fully qualified project path.
    $target=$file.Replace('\','/')
    $log=Join-Path $root "$task.log"
    if($ExportOnly -and (Test-Path $file)) { continue }
    $cmd=$exports[$task]
    $region=if($Mode -eq 'Stress' -and $task -in 'Timers','Events'){' -region=MarketFailure'}else{''}
    $argsList=@("-OpenTraceFile=`"$trace`"","-abslog=`"$log`"",'-NoUI','-AutoQuit','-unattended',
        "-ExecOnAnalysisCompleteCmd=`"TimingInsights.$cmd $target$region`"")
    $process=Start-Process -FilePath $exe -ArgumentList $argsList -WorkingDirectory $root -WindowStyle Hidden -PassThru -Wait
    if($process.ExitCode -or !(Test-Path $file)){throw "Cannot export $file. Check $log"}
    Get-Item $file|Select-Object Name,Length
}
