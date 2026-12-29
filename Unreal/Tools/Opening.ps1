param([switch]$Packaged, [int[]]$Rates=@(24,30,60,90,120),
      [string]$Build="$PSScriptRoot/../Builds/Playtest/Windows",
      [string]$LogDirectory="$PSScriptRoot/../Saved")
$ErrorActionPreference='Stop'
$failed=@()
$root=(Resolve-Path "$PSScriptRoot/..").Path
$logs=(New-Item $LogDirectory -ItemType Directory -Force).FullName
$base=if($Packaged){'PackageTrial'}else{'Trial'}
foreach ($fps in $Rates) {
    $source=if($Packaged){"$logs/$base.log"}else{"$root/Saved/$base.log"}
    $start=[DateTime]::UtcNow
    try {
        if($Packaged){& "$PSScriptRoot/VerifyPackage.ps1" -Modes Trial -TrialFPS $fps -Build $Build -LogDirectory $logs}
        else {& "$PSScriptRoot/Run.ps1" Trial -TrialFPS $fps}
    } catch {
        Write-Warning $_.Exception.Message
        $failed+=$fps
    } finally {
        if ((Test-Path $source) -and ((Get-Item $source).LastWriteTimeUtc -ge $start)) {
            Copy-Item -LiteralPath $source -Destination "$logs/$base-$fps.log"
            Select-String -Path $source -Pattern 'STREET TRIAL' | ForEach-Object {"$fps Hz   $($_.Line)"}
        }
    }
}
if ($failed.Count) {throw "Opening failed at $($failed -join ', ') FPS."}
