# Run the real corner inputs at nearby elevations and azimuths. Keep
# the nominal CheckControls run separate, since a different hold can
# legitimately end on a different floor or miss the building entirely.
[CmdletBinding(DefaultParameterSetName='Editor')]
param([Parameter(Mandatory)][string]$Evidence,
      [Parameter(ParameterSetName='Editor')][string]$Engine="$HOME\Epic Games\UE_5.9\Engine",
      [Parameter(Mandatory,ParameterSetName='Packaged')][string]$Build,
      [ValidateSet('Latch','MawClimb','StriderClimb','Leap','Hang','Pendulum','Corner','Wings')]
      [string]$Route='Latch',
      [ValidateSet(24,30,36,48,60,90,120)][int]$Rate=24,
      [switch]$RequireRoof,[switch]$LimbSweep,
      [ValidateRange(90,145)][int[]]$RollEnd=@(122,121),
      [ValidateRange(-180,180)][int[]]$Turn=@(108,165,-70,-145),
      [double[]]$Launch=@(.98,.99,1.01,1.02),
      [int[]]$Yaw=@(-4,-1,1,4), [int[]]$Pitch=@(-3,3))
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..").Path
$work=$root
$game="$Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$flags=@(('"'+$root+'\Meatbash.uproject"'),'-game','-nop4')
if ($PSCmdlet.ParameterSetName -eq 'Packaged') {
    $work=(Resolve-Path -LiteralPath $Build).Path
    $game="$work\Meatbash.exe"
    $flags=@()
}
if (!(Test-Path -LiteralPath $game)) {throw "Missing $game"}
if (Test-Path -LiteralPath $Evidence) {throw 'Use a fresh evidence directory.'}
$dest=(New-Item $Evidence -ItemType Directory).FullName
$corner=$Route -eq 'Corner'
if ($corner -and ($PSBoundParameters.ContainsKey('Yaw') -or $PSBoundParameters.ContainsKey('Pitch') -or $RequireRoof)) {
    throw 'Use -RollEnd for the Corner replay.'
}
$flight=$Route -eq 'Wings'
if ($flight) {
    if ($Rate -ne 24 -or $RequireRoof -or $PSBoundParameters.ContainsKey('Yaw') -or $PSBoundParameters.ContainsKey('Pitch')) {
        throw 'Use -Turn and -Launch with the 24 Hz Wings replay.'
    }
    $flags+='-StreetWings'
} else {
    $switch=@{Mode='Controls'}
    $switch[$Route]=$true
    $flags+=@(& "$PSScriptRoot\ControlRoute.ps1" @switch)
    $flags+='-StreetControls'
}
$flags+=@('-NullRHI','-benchmark',"-fps=$Rate",'-nosound','-unattended',
    '-windowed','-ResX=1440','-ResY=810','-nosplash','-NoScreenMessages')
if ($LimbSweep) {
    $flags+='-StreetLimbSweep'
}
$culture=[Globalization.CultureInfo]::InvariantCulture
$errorsFound=0
function Test-Approach([int]$x,[int]$y,[double]$power=1.) {
    if ($flight) {
        $jump=$power.ToString('R',$culture)
        $case=if ($power -eq 1.) {"$dest\Turn$x"} else {"$dest\Jump$jump"}
        # Change only one input. The original turn uses a slower pan.
        $options=$flags
        if ($power -eq 1.) {
            $options+=("-StreetWingTurn=$x")
        } else {
            "Jump = $jump" | Set-Content -LiteralPath "$case.txt" -Encoding ascii
            $options+=('-StreetTuning="'+$case+'.txt"')
        }
    } elseif ($corner) {
        $case="$dest\Corner_$x"
        $options=$flags+@("-StreetRollEnd=$x")
    } else {
        $case="$dest\$($Route)_$($x)_$y"
        # The first mouse sweep sends 20 samples of 43 and 21 counts.
        $horizontal=(.15+$x/860.).ToString('R',$culture)
        $vertical=(.13+$y/420.).ToString('R',$culture)
        @("MouseYaw = $horizontal","MousePitch = $vertical") | Set-Content -LiteralPath "$case.txt" -Encoding ascii
        $options=$flags+@('-StreetTuning="'+$case+'.txt"')
    }
    $log="$case.log"
    $options+=('-abslog="'+$log+'"')
    $p=Start-Process -FilePath $game -WorkingDirectory $work -ArgumentList $options -PassThru -Wait -WindowStyle Hidden
    if ($p.ExitCode -or !(Test-Path $log) -or (Select-String -Quiet -LiteralPath $log -Pattern 'Tuning rejected|Fatal error|invariant failed|Error: |Failed to compile Material')) {
        throw "Invalid replay for $case"
    }
    if ($flight) {
        $aim=Select-String -LiteralPath $log -Pattern 'Flight input yaw ([-\d.]+) jump ([\d.]+)' | Select-Object -First 1
        if (!$aim -or [math]::Abs([double]$aim.Matches[0].Groups[1].Value-$x) -gt .02 -or
            [math]::Abs([double]$aim.Matches[0].Groups[2].Value-$power) -gt .0001) {
            throw "Unexpected turn or launch for $case"
        }
    } elseif ($corner) {
        if(!(Select-String -Quiet -LiteralPath $log -SimpleMatch "Replay clock $Rate Hz")) {throw "Unexpected replay clock in $case"}
        # ReplayControls queues the key event. The controller reads the
        # new button state on the second logged tick after dispatch.
        $last=[int][math]::Ceiling($x*$Rate/24.)+1
        $next=$last+1
        foreach ($sample in @("Controls $last .* roll 1 speed","Controls $next .* roll 0 speed")) {
            if(!(Select-String -Quiet -LiteralPath $log -Pattern $sample)) {throw "Unexpected Shift release for $case"}
        }
        if($x -eq 122 -and $Rate -eq 24) {
            & node "$PSScriptRoot\CheckControls.mjs" $log
            if ($LASTEXITCODE) {$script:errorsFound++}
        }
    } else {
        if(!(Select-String -Quiet -LiteralPath $log -SimpleMatch "Replay clock $Rate Hz")) {throw "Unexpected replay clock in $case"}
        $frame=[int][math]::Ceiling(35*$Rate/24.)
        $aim=Select-String -LiteralPath $log -Pattern "Controls $frame .*?view ([-\d.]+) ([-\d.]+) facing " | Select-Object -First 1
        if (!$aim -or [math]::Abs([double]$aim.Matches[0].Groups[1].Value-129-$x) -gt .02 -or
            [math]::Abs([double]$aim.Matches[0].Groups[2].Value-38.60-$y) -gt .02) {
            throw "Missing or unexpected aim for $case"
        }
    }
    [string[]]$checks=if ($RequireRoof) {'--roof',$log} else {$log}
    & node "$PSScriptRoot\CheckClearance.mjs" @checks
    if ($LASTEXITCODE) {$script:errorsFound++}
    # Clear poses can still conceal a swept crossing or two loaded
    # legs passing through each other at a slightly different angle.
    & node "$PSScriptRoot\CheckSupport.mjs" --check $log
    if ($LASTEXITCODE) {$script:errorsFound++}
    if ($flight -or $Route -eq 'StriderClimb') {
        & node "$PSScriptRoot\CheckStride.mjs" --check $log
        if ($LASTEXITCODE) {$script:errorsFound++}
    }
}
if ($flight) {
    if (!$Turn.Count -and !$Launch.Count) {throw 'Specify a turn or launch.'}
    foreach ($x in $Turn) {Test-Approach $x 0}
    foreach ($power in $Launch) {
        if ($power -eq 1.) {throw 'Use the standard Wings run for a 1.0 launch.'}
        Test-Approach 87 0 $power
    }
} elseif ($corner) {
    if (!$RollEnd.Count) {throw 'Specify at least one Shift release.'}
    foreach ($release in $RollEnd) {Test-Approach $release 0}
} else {
    foreach ($x in $Yaw) {Test-Approach $x 0}
    foreach ($y in $Pitch) {Test-Approach 0 $y}
    if (!$Yaw.Count -and !$Pitch.Count) {throw 'Specify one or more angles.'}
}
if ($errorsFound) {throw "$errorsFound approaches failed checks."}
