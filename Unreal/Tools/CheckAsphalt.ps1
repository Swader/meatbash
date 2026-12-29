# Run on Arrival with -Observe 0. Check the first road fracture while
# following the runner on the opposite side of the same block.
param([Parameter(Mandatory)][string]$Log,[Parameter(Mandatory)][string]$Video)
$ErrorActionPreference='Stop'
$break=(Select-String -LiteralPath $Log -Pattern 'Street fracture'|Select-Object -First 1).Line
if ($break -notmatch '\[\s*(\d+)\]LogTemp: Display: Street fracture .+ in [1-9]\d* pieces') {
    throw 'Missing first road fracture.'
}
$frame=[int]$Matches[1]-49
if ($frame -lt 6 -or $frame -gt 281 -or !(Select-String -LiteralPath $Log -Quiet -Pattern 'Observer .+ id 0 speed')) {
    throw 'Expected an impact in the pedestrian recording.'
}
$start=(($frame-6)/24).ToString('F6',[cultureinfo]::InvariantCulture)
$ff=uv run --with imageio-ffmpeg python -c "import imageio_ffmpeg as f; print(f.get_ffmpeg_exe())"
$values=@(& $ff -nostdin -loglevel error -threads 2 -ss $start -i $Video -frames:v 13 -vf 'scale=1440:810,crop=520:94:460:692,signalstats,metadata=print:key=lavfi.signalstats.YAVG:file=-' -f null - |
  ForEach-Object { if($_ -match 'YAVG=([0-9.]+)'){[double]::Parse($Matches[1],[cultureinfo]::InvariantCulture)} })
if($LASTEXITCODE -or $values.Count -lt 13){throw 'Missing street luminance samples.'}
# A hard shadow edge can brighten several successive frames. A flash
# produces an isolated spike above both adjacent frames.
$peak=(1..11 |ForEach-Object {$values[$_]-[math]::Max($values[$_-1],$values[$_+1])}|Measure-Object -Maximum).Maximum
"First asphalt break at frame $frame. Largest single-frame increase $([math]::Round($peak,1)) luma levels."
if($peak -gt 17.){throw 'The road flashes as the cut surface appears.'}

