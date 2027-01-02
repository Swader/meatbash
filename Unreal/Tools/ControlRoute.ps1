param([string]$Mode,[switch]$Corner,[switch]$Hatch,[switch]$Snack,[switch]$Latch,[switch]$Cable,[switch]$Leap,[switch]$Hang,[switch]$Flank,[switch]$Kick,[switch]$MawClimb,[switch]$StriderClimb,[switch]$Traverse,[switch]$Pendulum,[switch]$Crossing,[switch]$Circuit,[switch]$Gait,[switch]$GiantGait,[switch]$GiantStrikes,[switch]$Duel,[switch]$Defence,[switch]$Orbit)
if ($Hatch -or $Snack -or $Corner -or $Latch -or $Cable -or $Leap -or $Hang -or $Flank -or $Kick -or $MawClimb -or $StriderClimb -or $Traverse -or $Pendulum -or $Crossing -or $Circuit -or $Gait -or $GiantGait -or $GiantStrikes -or $Duel -or $Defence) {
    $cases=@($Hatch,$Snack,$Corner,$Latch,$Cable,$Leap,$Hang,$Flank,$Kick,$MawClimb,$StriderClimb,$Traverse,$Pendulum,$Crossing,$Circuit,$Gait,$GiantGait,$GiantStrikes,$Duel,$Defence) | Where-Object {$_}
    if ($Mode -ne 'Controls' -or @($cases).Count -ne 1) {throw 'Select one route with -Mode Controls.'}
}
if ($Orbit) {
    if ($Mode -notin 'Breach','Cover','Collapse','Counter','Masonry') {throw 'Use -Orbit with Breach, Cover, Collapse, Counter or Masonry.'}
    '-StreetOrbit'
}
if ($Snack) { '-StreetSnack' }
if ($Latch) { '-StreetLatch' }
if ($Cable) { '-StreetCable' }
if ($Leap) { '-StreetLeap' }
if ($Hang) { '-StreetHang' }
if ($Flank) { '-StreetFlank' }
if ($Kick) { '-StreetKick' }
if ($MawClimb) { '-StreetMawClimb' }
if ($StriderClimb) { '-StreetStriderClimb' }
if ($Traverse) { '-StreetTraverse' }
if ($Pendulum) { '-StreetPendulum' }
if ($Crossing) { '-StreetCrossing' }
if ($Circuit) { '-StreetCircuit' }
if ($Gait) { '-StreetGait' }
if ($GiantGait) { '-StreetGiantGait' }
if ($GiantStrikes) { '-StreetGiantStrikes' }
if ($Duel) { '-StreetDuel' }
if ($Defence) { '-StreetDefence' }
if ($Hatch -or $Snack) {
    '-StreetHatch'
}
if ($Corner) {
    '-StreetCorner'
}

