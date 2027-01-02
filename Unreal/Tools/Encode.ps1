param([ValidateSet("Controls","Film","Breach","Cover","Collapse","Flood","Surge","Arrival","Finale","Raid","Forms","Wings","Glides","Masonry","Sidewalk","Counter","Wreck","Titan","Contact","Crowd","Fauna")][string]$Mode,[string]$Log,[string]$Folder,
      [string]$Evidence="$PSScriptRoot/../Evidence",[switch]$CheckTrace,[int]$Observe=-1,
      [ValidateRange(4,120)][int]$CrowdSeconds=20)
$ErrorActionPreference="Stop"
$duel=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetDuel')
$defence=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetDefence')
$gait=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetGait')
$giantGait=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetGiantGait')
$circuit=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetCircuit')
$crossing=$Mode -eq 'Controls' -and (Select-String -Path $Log -Quiet -SimpleMatch '-StreetCrossing')
# A valid video must actually reach the event the clip is named for.
$events=@{
    Controls=@('Controls 288 ','Orbit 287 ')
    Fauna=@('Fauna peck 3 at','Fauna pigeon drawn into the ball','absorbed whole, player 8\.00 kg','Opening hunt at')
    Crowd=@('Crowd seeded [1-9]','Crowd tally ','Crowd act ')
    Titan=@('District walk','City camera','Streetlight released','Sign bracket released','Shoulder contact .* structure .* work')
    Contact=@('District walk','Shoulder contact .* work',"Observer .+ id $Observe speed","(Shoulder|Hand) catch .+ pedestrian $Observe other 1","Recover .+ id $Observe centre")
    Wreck=@('Bodywork dent cab','Engine fire cab','Fuel plume cab')
    Counter=@('Wrist caught at','Wrist released at','Counter slam into architecture',
              'Local wall failure, [1-9][0-9]* kg released from [1-9][0-9]* kg','Wound .* solved 1 load')
    Sidewalk=@('Player struck standing tree','Sidewalk route 8\.')
    Masonry=@('Single sash lost','Local wall failure')
    Film=@('Separated leg','Strike seated on')
    Arrival=@('Flock scatters after first strike','Opening hunt at','Hunt lesson rat')
    Finale=@('Core transfer 1\. Consumed','Launching 2847 successor seeds','Next arrival complete')
    Raid=@('Core transfer 2\. Consumed','Witness sent','Witness stole tissue','Witness recovered')
    Glides=@(1..3 | ForEach-Object {"Roof glide $_ frame .*kg 100\.0 .*rise [2-9][0-9][0-9]\.\d vz -.*web 0*1\.000 sheet 1"})
    Wings=@('Shed 12.00 kg of living bait','Membrane [1-9]','Flight at .*height [1-9][0-9]+\.','Local deck failure')
    Forms=@('Membrane [1-9]','Vault released from [1-6] planted feet','Active mantle brute, \d+ vertices, 0 tendons, [1-4] load',
            'Active mantle maw, \d+ vertices, 6 tendons, [1-6] load',
            'Active mantle strider, \d+ vertices, 6 tendons, [1-6] load')
    Flood=@('Street before rupture has [1-9]','Water released .*89.00 cubic metres','Current lifted [1-9]')
    Surge=@('Water released .*924.00 cubic metres','Timber displacement')
    Cover=@('Local wall failure, [1-9][0-9]* kg released from [1-9][0-9]* kg','Raised [1-9][0-9]*\.\d kg of debris','Rival strike stopped by [1-9][0-9]*\.\d kg of raised cover')
    Breach=@('Ragdoll at','Fractured wall','Breach torso crossed storefront','Breach crossed shop threshold',
             'Raised .* kg of debris','Debris released as projectile','Projectile struck','Debris released as cover',
             'Display touch [0-9]+ receiver','Throw spent [0-9]+ receiver')
    Collapse=@('Gravity released','Loss of bearing','Span fractured','Traffic signal disconnected',
               'Player squeezing under debris','Player mantle recovered full radius','Free stride [0-9.]+ cm','Market escape on foot')
}
$duration=if($defence){90}elseif($circuit -or $gait -or $duel -or $Mode -eq 'Fauna'){60}elseif($giantGait){20}elseif($crossing){17}elseif($Mode -in 'Controls','Film','Arrival','Cover','Breach','Glides'){12}elseif($Mode -eq 'Forms'){17}elseif($Mode -eq 'Raid'){28}elseif($Mode -eq 'Collapse'){32}elseif($Mode -in 'Masonry','Counter'){20}elseif($Mode -eq 'Titan'){48}elseif($Mode -eq 'Crowd'){$CrowdSeconds}else{9}
if ($Mode -eq 'Cover') {
    node "$PSScriptRoot/CheckStride.mjs" --cover --check $Log
    if ($LASTEXITCODE) {throw 'Cover failed the paw volume or camera movement check. See the first reported frame above.'}
    # The shield can win the exchange through a camera cut. Require
    # every transition after the first recorded frame to stay smooth.
    $next=50
    foreach($row in Select-String -LiteralPath $Log -Pattern 'Lens motion (\d+) time |Camera transition at ') {
        $match=$row.Matches[0]
        if (!$match.Groups[1].Success) {throw "The guard camera cut during the block. $($row.Line)"}
        if ([int]$match.Groups[1].Value -ne $next) {throw "Missing guard camera frame $next"}
        $next++
    }
    $last=48+24*$duration
    if ($next -ne $last+1) {throw "Expected camera frames 50 through $last. Last frame was $($next-1)"}
}
if ($Mode -eq 'Titan') {
    node "$PSScriptRoot/StreetStride.mjs" --soles $Log
    if ($LASTEXITCODE) {throw 'Titan failed the street stride check'}
}
if ($Mode -eq 'Masonry' -and (Select-String -Quiet -Pattern 'Gravity released' -Path $Log)) {
    throw 'The masonry run must leave the supporting frame standing'
}
if ($defence) { $events.Controls=@('Controls 2160 ','Orbit 2159 ') }
if ($gait -or $duel) { $events.Controls=@('Controls 1440 ','Orbit 1439 ') }
if ($giantGait) { $events.Controls=@('Controls 480 ','Orbit 479 ') }
if ($circuit) { $events.Controls=@('Controls 1440 ','Orbit 1439 ','Landing pitch ') }
if ($crossing) { $events.Controls=@('Controls 408 ','Orbit 407 ','Wall jump ','Landing pitch ') }
foreach ($event in $events[$Mode]) {
    if (!(Select-String -Quiet -Pattern $event -Path $Log)) {
        throw "$Mode missed the expected event '$event'. Inspect $Log and the current frames."
    }
}
if ($Mode -eq 'Collapse') {
    node "$PSScriptRoot/Pressure.mjs" --check $Log | Out-Null
    if ($LASTEXITCODE) {throw "Collapse failed its contact check. Inspect $Log."}
}
if ($Mode -eq 'Counter') {
    node "$PSScriptRoot/Counter.mjs" --check $Log | Out-Null
    if ($LASTEXITCODE) {throw "Counter failed its camera or contact check. Inspect $Log."}
}
$ffmpeg = uv run --with imageio-ffmpeg python -c "import imageio_ffmpeg as f; print(f.get_ffmpeg_exe())"
New-Item -ItemType Directory -Force "$Evidence" | Out-Null
$clip = if ($Mode -eq 'Film') {'BellStreet'} else {$Mode}
# Development packages omit the editor's trace messages. Check every
# numbered frame against the launch in the matching log in both builds.
$ready=(Select-String -Path $Log -Pattern 'LogTemp: Display: Street ready' | Select-Object -First 1).Line
if ($ready -notmatch '^\[([\d.\-:]+)\]') {throw 'No timestamp for gameplay start'}
$start=[datetime]::ParseExact($Matches[1],'yyyy.MM.dd-HH.mm.ss:fff',[cultureinfo]::InvariantCulture)
$end=(Get-Item -LiteralPath $Log).LastWriteTimeUtc
if ($CheckTrace -and (Select-String -Path $Log -Pattern 'Tracing Screenshot').Count -ne $duration*24) {
    throw "Expected $($duration*24) new gameplay frames"
}
foreach ($index in 1..($duration*24)) {
    $png=Get-Item -LiteralPath (Join-Path $Folder ('{0:0000}.png' -f $index))
    if (!$png.Length -or $png.LastWriteTimeUtc -lt $start -or $png.LastWriteTimeUtc -gt $end) {
        throw "Empty or stale gameplay frame $png"
    }
}
$mix=Get-Item -LiteralPath "$Folder/Mix.wav"
if (!$mix.Length -or $mix.LastWriteTimeUtc -lt $start -or $mix.LastWriteTimeUtc -gt $end) {
    throw 'Missing or stale recording of the Unreal master mix'
}
& $ffmpeg -loglevel error -y -framerate 24 -start_number 1 -i "$Folder/%04d.png" -i $mix.FullName -t $duration -c:a aac -b:a 224k -c:v libx264 -pix_fmt yuv420p -crf 15 -movflags +faststart "$Evidence/$clip.mp4"
if ($LASTEXITCODE) {throw 'Could not encode the captured frames'}
if (Test-Path -LiteralPath "$PSScriptRoot/../Saved/Retention.json" -PathType Leaf) {
    & node "$PSScriptRoot/Retention.mjs" --automatic $Folder "$Evidence/$clip.mp4" $duration $ffmpeg
    if ($LASTEXITCODE) {throw 'Could not verify local playtest retention'}
}
