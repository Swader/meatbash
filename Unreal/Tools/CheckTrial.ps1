param([Parameter(Mandatory)][string]$Log)
$events=@('Arrival. Flock and witness present','Flock scatters after first strike','Opening hunt at',
          'Hunt lesson rat','Hunt lesson cat','Hunt lesson dog','Dog lunge deflected',
          'Core transfer 2. Consumed','STREET TRIAL PASS')
$step=0
foreach ($line in Get-Content -LiteralPath $Log) {
    if ($step -lt $events.Count -and $line.Contains($events[$step])) {$step++}
}
if ($step -ne $events.Count) {throw "Opening run did not reach '$($events[$step])' in order"}
Write-Output "Opening run passed all $step milestones."
