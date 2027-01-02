param([ValidateSet("Play","Demo","Controls","Film","Breach","Cover","Collapse","Flood","Surge","SurgeProfile","Arrival","Finale","Raid","Forms","Wings","Masonry","Sidewalk","Counter","Wreck","Titan","TitanProfile","Write","Read","Profile","Stress","Trial","Menu")][string]$Mode="Play",[string]$Engine="$HOME\Epic Games\UE_5.9\Engine",[int]$Width=1440,[int]$Height=810,[ValidateRange(1,240)][int]$TrialFPS=24,[string]$Evidence="$PSScriptRoot/../Evidence",[string]$TracePath,[string]$TuningFile,[switch]$NamedEvents,[int]$Observe=-1,[switch]$Corner,[switch]$Hatch,[switch]$Snack,[switch]$Latch,[switch]$Cable,[switch]$Leap,[switch]$Hang,[switch]$Flank,[switch]$Kick,[switch]$LimbSweep,[switch]$WaterSight,[switch]$MawClimb,[switch]$StriderClimb,[switch]$Traverse,[switch]$Pendulum,[switch]$Crossing,[switch]$Circuit,[switch]$Gait,[switch]$GiantGait,[switch]$GiantStrikes,[switch]$Duel,[switch]$Defence,[switch]$Orbit)
$ErrorActionPreference='Stop'
if ($TuningFile) {$TuningFile=(Resolve-Path -LiteralPath $TuningFile).Path}
Push-Location "$PSScriptRoot\.."
try {
$flags=@("$PWD\Meatbash.uproject",'-game','-windowed',"-ResX=$Width","-ResY=$Height",'-nosplash','-nop4','-NoScreenMessages',"-abslog=$PWD\Saved\Logs\Street$Mode.log")
if ($TuningFile) {
    if ($Mode -in 'Read','Write','Menu') {throw 'Regression tests use isolated settings.'}
    $flags+='-StreetTuning="'+$TuningFile+'"'
}
$flags+=@(& "$PSScriptRoot/ControlRoute.ps1" -Mode $Mode -Corner:$Corner -Hatch:$Hatch -Snack:$Snack -Latch:$Latch -Cable:$Cable -Leap:$Leap -Hang:$Hang -Flank:$Flank -Kick:$Kick -MawClimb:$MawClimb -StriderClimb:$StriderClimb -Traverse:$Traverse -Pendulum:$Pendulum -Crossing:$Crossing -Circuit:$Circuit -Gait:$Gait -GiantGait:$GiantGait -GiantStrikes:$GiantStrikes -Duel:$Duel -Defence:$Defence -Orbit:$Orbit)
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
if ($Observe -ge 0) { $flags+="-StreetObserve=$Observe" }
if ($Mode -eq 'Play') {
    Start-Process -FilePath "$Engine\Binaries\Win64\UnrealEditor.exe" -ArgumentList $flags
    return
}
if ($Mode -eq 'TitanProfile') {$flags+=@('-StreetTitan','-StreetProfile')}
elseif ($Mode -eq 'SurgeProfile') {$flags+=@('-StreetSurge','-StreetProfile')}
else {$flags+="-Street$Mode"}
$flags+=@('-unattended','-RenderOffscreen','-stdout','-FullStdOutLogOutput','-ini:EditorPerProjectUserSettings:[/Script/ModelContextProtocol.ModelContextProtocolSettings]:bAutoStartServer=False')
if ($Mode -in 'Controls','Film','Breach','Cover','Collapse','Flood','Surge','Arrival','Finale','Forms','Raid','Wings','Masonry','Sidewalk','Counter','Wreck','Titan') {
    $flags+=@('-UseFixedTimeStep','-fps=24','-DeterministicAudio')
} else {
    $flags+='-nosound'
    if ($Mode -eq 'Trial') {$flags+=@('-benchmark',"-fps=$TrialFPS")}
    elseif ($Mode -ne 'Profile') {$flags+=@('-benchmark','-fps=24')}
}
if ($NamedEvents) {
    if (!$TracePath) {throw 'Use named events only with a trace.'}
    $flags+='-statnamedevents'
}
if ($TracePath) {
    $flags+=@('-trace=cpu,frame,region,bookmark',"-tracefile=$TracePath")
}
if ($Mode -eq 'Menu') {$flags+='-benchmarkseconds=20'}
if ($Mode -in 'Read','Write','Trial') {$flags+='-NullRHI'}
& "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe" @flags *> "Saved\$Mode.log"
& "$PSScriptRoot/CheckRuntime.ps1" -Log "Saved\$Mode.log"
if ($LASTEXITCODE) {throw "Unreal exited with $LASTEXITCODE. See Saved/$Mode.log"}
if ($Mode -in 'Read','Write') {
    if (!(Select-String -Quiet "STREET CHECK $Mode PASS" -Path "Saved\$Mode.log")) {throw "Failed $Mode. See Saved/$Mode.log"}
} elseif ($Mode -eq 'Menu') {
    if (!(Select-String -Quiet 'STREET MENU PASS' -Path "Saved/Menu.log")) {throw 'Failed the menu and save slot run'}
} elseif ($Mode -eq 'TitanProfile') {
    if (!(Select-String -Quiet 'Street titan 1152 frames' -Path "Saved/TitanProfile.log")) {throw 'Failed the Colossus profile'}
} elseif ($Mode -eq 'SurgeProfile') {
    if (!(Select-String -Quiet 'Street surge 186 frames' -Path "Saved/SurgeProfile.log")) {throw 'Failed the surge profile'}
} elseif ($Mode -eq 'Trial') {
    if (!(Select-String -Quiet 'STREET TRIAL PASS' -Path "Saved/Trial.log")) {throw 'Failed the opening run'}
    & "$PSScriptRoot/CheckTrial.ps1" -Log "Saved/Trial.log"
} elseif ($Mode -in 'Controls','Film','Breach','Cover','Collapse','Flood','Surge','Arrival','Finale','Forms','Raid','Wings','Masonry','Sidewalk','Counter','Wreck','Titan') {
    $clip=if($Mode -eq 'Titan' -and $Observe -ge 0){'Contact'}else{$Mode}
    & "$PSScriptRoot/Encode.ps1" -CheckTrace -Mode $clip -Observe $Observe -Log "Saved/$Mode.log" -Folder "Saved/$Mode" -Evidence $Evidence
    if ($Mode -eq 'Arrival' -and $Observe -eq 0 -and !$TuningFile) {
        & "$PSScriptRoot/CheckAsphalt.ps1" -Log "Saved/$Mode.log" -Video "$Evidence/Arrival.mp4"
        node "$PSScriptRoot/CheckGait.mjs" "Saved/$Mode.log"
        if ($LASTEXITCODE) {throw 'The runner failed the gait check.'}
    }
    if ($Mode -eq 'Controls' -and !$Hatch -and !$TuningFile) {
        node "$PSScriptRoot/CheckControls.mjs" "Saved/$Mode.log"
        if ($LASTEXITCODE) {throw 'Controls failed'}
    }
    if ($LimbSweep -or $Mode -in 'Controls','Surge','Wings') {
        node "$PSScriptRoot/CheckClearance.mjs" "Saved/$Mode.log"
        if ($LASTEXITCODE) {throw 'The final player mesh failed the clearance check.'}
        if ($Mode -eq 'Wings' -or $StriderClimb -or $MawClimb -or $Latch -or $Leap -or $Cable) {
            node "$PSScriptRoot/CheckSupport.mjs" --check "Saved/$Mode.log"
            if ($LASTEXITCODE) {throw 'Lost or displaced physical support during traversal.'}
        }
        if ($Mode -eq 'Wings' -or $StriderClimb) {
            node "$PSScriptRoot/CheckStride.mjs" --check "Saved/$Mode.log"
            if ($LASTEXITCODE) {throw 'Strider moved beyond its physical reach or step speed.'}
        }
    }
}
Select-String -Path "Saved\$Mode.log" -Pattern 'Street ready|Street titan|Street frame|STREET CHECK|Street profile|Street surge|Street breach|Street stress|Street failure|Collapse breakdown' | ForEach-Object Line
} finally {
    Pop-Location
}
