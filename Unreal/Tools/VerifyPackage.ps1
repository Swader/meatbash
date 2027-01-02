param([string]$Build="$PSScriptRoot\..\Builds\Playtest\Windows",
      [ValidateRange(1,240)][int]$TrialFPS=24,
      [switch]$CaptureGpu,[switch]$CrashDetails,
      [switch]$WaterSight,[switch]$Orbit,
      [int]$Observe=-1,
      [ValidateSet(8,100,32000)][int]$CrowdMass=8,
      [ValidateRange(4,120)][int]$CrowdSeconds=20,
      [switch]$Corner,[switch]$Hatch,[switch]$Snack,[switch]$Latch,[switch]$Cable,[switch]$Leap,[switch]$Hang,[switch]$Flank,[switch]$Kick,[switch]$LimbSweep,[switch]$MawClimb,[switch]$StriderClimb,[switch]$Traverse,[switch]$Pendulum,[switch]$Crossing,[switch]$Circuit,[switch]$Gait,[switch]$GiantGait,[switch]$GiantStrikes,[switch]$Duel,[switch]$Defence,
      [string]$TuningFile,
      [ValidateSet("Write","Read","Profile","Stress","Trial","Menu","Controls","Film","Breach","Cover","Collapse","Flood","Surge","SurgeProfile","Arrival","Finale","Raid","Forms","Wings","Glides","Masonry","Sidewalk","Counter","Wreck","Titan","TitanProfile","Crowd","Fauna")]
      [string[]]$Modes=@("Write","Read","Profile"),
      [string]$Evidence="$PSScriptRoot/../Evidence",
      [string]$LogDirectory="$PSScriptRoot/../Saved",
      [string]$TracePath,[switch]$NamedEvents)
$ErrorActionPreference='Stop'
if ($TracePath -and ($Modes.Count -ne 1 -or $Modes[0] -notin 'Profile','Stress' -or (Test-Path -LiteralPath $TracePath))) {
    throw 'Choose one benchmark and a new trace file.'
}
$logs=(New-Item -ItemType Directory -Force $LogDirectory).FullName
$executable=(Resolve-Path "$Build\Meatbash.exe").Path
foreach ($mode in $Modes) {
    $record=$mode -in 'Controls','Film','Breach','Cover','Collapse','Flood','Surge','Arrival','Finale','Forms','Raid','Wings','Glides','Masonry','Sidewalk','Counter','Wreck','Titan','Crowd','Fauna'
    $log=Join-Path $logs "Package$mode.log"
    $flags=@('-unattended','-RenderOffscreen','-windowed','-ResX=1440','-ResY=810','-nosplash','-NoScreenMessages',"-abslog=$log")
    if ($CrashDetails) {
        if (!$record) {throw 'Use crash diagnostics only for a recording. They affect timings.'}
        $flags+=@('-rdgevents=3','-dred','-nvaftermathresources','-nvaftermathmarkers','-nvAftermathDumpShaderDebugInfo','-nvAftermathShaderErrorReporting')
    }
    if ($mode -eq 'TitanProfile') {$flags+=@('-StreetTitan','-StreetProfile')}
    elseif ($mode -eq 'SurgeProfile') {$flags+=@('-StreetSurge','-StreetProfile')}
    else {$flags+="-Street$mode"}
    $flags+=@(& "$PSScriptRoot/ControlRoute.ps1" -Mode $Mode -Corner:$Corner -Hatch:$Hatch -Snack:$Snack -Latch:$Latch -Cable:$Cable -Leap:$Leap -Hang:$Hang -Flank:$Flank -Kick:$Kick -MawClimb:$MawClimb -StriderClimb:$StriderClimb -Traverse:$Traverse -Pendulum:$Pendulum -Crossing:$Crossing -Circuit:$Circuit -Gait:$Gait -GiantGait:$GiantGait -GiantStrikes:$GiantStrikes -Duel:$Duel -Defence:$Defence -Orbit:$Orbit)
    if ($mode -eq 'Crowd') {$flags+=@("-CrowdMass=$CrowdMass","-CrowdSeconds=$CrowdSeconds")}
    if ($WaterSight) {
        if ($Mode -ne 'Surge') { throw 'Use -WaterSight with Surge.' }
        $flags+='-WaterSight'
    }
    if ($LimbSweep) {
        if ($Mode -notin 'Wings','Controls','Surge','Breach') {
            throw 'Use -LimbSweep with Wings, Controls, Surge or Breach.'
        }
        $flags+='-StreetLimbSweep'
    }
    if ($Observe -ge 0) {
        if ($mode -notin 'Arrival','Titan','Breach') {throw 'Use the pedestrian view for Arrival, Titan or Breach.'}
        $flags+="-StreetObserve=$Observe"
    }
    if ($NamedEvents) {
        if (!$TracePath) {throw 'Use named events only with a trace.'}
        $flags+='-statnamedevents'
    }
    if ($TracePath) {$flags+=@('-trace=cpu,frame,region,bookmark',('-tracefile="'+$TracePath+'"'))}
    if ($TuningFile) {
        if ($mode -in 'Read','Write','Menu') {throw 'Regression tests use isolated settings.'}
        $flags+='-StreetTuning="'+(Resolve-Path -LiteralPath $TuningFile).Path+'"'
    }
    if ($record) {$flags+=@('-UseFixedTimeStep','-fps=24','-DeterministicAudio')}
    else {
        $flags+='-nosound'
        if ($mode -in 'Stress','Menu','SurgeProfile','TitanProfile') {$flags+=@('-benchmark','-fps=24')}
        elseif ($mode -ne 'Profile') {$flags+='-NullRHI'}
    }
    if ($mode -eq 'Menu') {$flags+='-benchmarkseconds=20'}
    if ($mode -eq 'Trial') {$flags+=@('-benchmark',"-fps=$TrialFPS")}
    if($CaptureGpu -and $mode -eq 'Stress') {
        # Flush while the scene is still running. Instrumented timings
        # are kept separate from normal test results.
        $flags+=@('-csvCaptureFrames=346','-csvGpuStats','-csvCompression=0')
        $start=[DateTime]::UtcNow
    }
    $process=Start-Process -FilePath $executable -ArgumentList $flags -WorkingDirectory $Build -WindowStyle Hidden -PassThru -Wait
    if ($process.ExitCode) {throw "Packaged $mode exited with $($process.ExitCode). See $log"}
    $expected=if ($record) {'Street ready'} elseif ($mode -eq 'Menu') {'STREET MENU PASS'} elseif ($mode -eq 'Trial') {'STREET TRIAL PASS'} elseif ($mode -eq 'Profile') {'Street profile 360 frames'} elseif ($mode -eq 'SurgeProfile') {'Street surge 186 frames'} elseif ($mode -eq 'TitanProfile') {'Street titan 1152 frames'} elseif ($mode -eq 'Stress') {'Street failure 132 frames'} else {"STREET CHECK $mode PASS"}
    if (!(Select-String -Quiet -Path $log -Pattern $expected)) {throw "Missing $expected in $log"}
    & "$PSScriptRoot/CheckRuntime.ps1" -Log $log
    if ($mode -eq 'Stress' -and !(Select-String -Quiet -Pattern 'Span fractured' -Path $log)) {
        throw 'No structural failure in the stress run'
    }
    if ($mode -eq 'Stress') {
        node "$PSScriptRoot/Market.mjs" $log
        if ($LASTEXITCODE) {throw 'Incomplete or inconsistent market timings'}
    }
    if ($mode -eq 'Trial') {& "$PSScriptRoot/CheckTrial.ps1" -Log $log}
    if($CaptureGpu -and $mode -eq 'Stress') {
        $csv=Get-ChildItem "$Build/Meatbash/Saved/Profiling" -Recurse -Filter '*.csv' |
            Where-Object LastWriteTimeUtc -ge $start | Sort-Object LastWriteTimeUtc -Descending | Select-Object -First 1
        if (!$csv) {throw "The GPU profile did not produce a CSV"}
        Copy-Item -LiteralPath $csv.FullName -Destination "$logs/Collapse.csv"
    }
    if ($record) {
        $clip=if($mode -eq 'Titan' -and $Observe -ge 0){'Contact'}else{$mode}
        & "$PSScriptRoot/Encode.ps1" -Mode $clip -Observe $Observe -CrowdSeconds $CrowdSeconds -Log $log -Folder "$Build/Meatbash/Saved/$mode" -Evidence $Evidence
        if ($Mode -eq 'Arrival' -and $Observe -eq 0 -and !$TuningFile) {
            & "$PSScriptRoot/CheckAsphalt.ps1" -Log $log -Video "$Evidence/Arrival.mp4"
            node "$PSScriptRoot/CheckGait.mjs" $log
            if ($LASTEXITCODE) {throw 'The runner failed the gait check.'}
        }
        if ($mode -eq 'Controls' -and !$Hatch -and !$TuningFile) {
            node "$PSScriptRoot/CheckControls.mjs" $log
            if ($LASTEXITCODE) {throw 'Packaged controls failed'}
        }
        if ($Mode -eq 'Masonry') {
            node "$PSScriptRoot/CheckWrist.mjs" $log
            if ($LASTEXITCODE) {throw 'Wrist left its contact during the masonry replay'}
        }
        if ($LimbSweep -or $Mode -in 'Controls','Surge','Wings','Glides') {
            node "$PSScriptRoot/CheckClearance.mjs" $log
            if ($LASTEXITCODE) {throw 'The final packaged player mesh failed the clearance check.'}
            if ($Mode -eq 'Wings' -or $StriderClimb -or $MawClimb -or $Latch -or $Leap -or $Cable) {
                node "$PSScriptRoot/CheckSupport.mjs" --check $log
                if ($LASTEXITCODE) {throw 'Lost or displaced physical support in the packaged game.'}
            }
            if ($Mode -eq 'Wings' -or $StriderClimb) {
                node "$PSScriptRoot/CheckStride.mjs" --check $log
                if ($LASTEXITCODE) {throw 'Strider moved beyond its physical reach or step speed.'}
            }
        }
    }
    Select-String -Path $log -Pattern $expected | ForEach-Object Line
}
