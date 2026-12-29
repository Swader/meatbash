# Public CC0 files from Poly Haven, with the original content hashes.
$ErrorActionPreference='Stop'
$root=Join-Path $PSScriptRoot '../SourceArt/Haven'
$agent='Meatbash/1.0 (https://github.com/Swader/meatbash, local UE5 game asset importer)'
$targets=@{
    coastal_cliff_02='2k'; coast_rocks_03='2k'; boulder_01='1k'; coast_sand_03='2k'
    grass_medium_01='1k'; grass_bermuda_01='1k'; crystalline_iceplant='1k'
    rubble='2k'; brick_gravel='1k'; cracked_concrete='2k'; worn_asphalt='2k'; chipped_concrete='2k'
    namaqualand_stones_01='1k'; metal_trash_can='1k'; cement_bag='1k'
}
function Get-HavenSource([string]$Path,$Item) {
    if($Item.url -notmatch '^https://dl\.polyhaven\.org/file/ph-assets/' -or $Item.size -le 0) {throw "Unknown Poly Haven asset $Path"}
    if(!(Test-Path -LiteralPath $Path)) {
        Invoke-WebRequest $Item.url -UserAgent $agent -OutFile $Path -MaximumRetryCount 3 -RetryIntervalSec 3
    }
    if((Get-Item -LiteralPath $Path).Length -ne $Item.size -or (Get-FileHash -LiteralPath $Path -Algorithm MD5).Hash -ne $Item.md5){
        throw "Asset verification failed for $Path"
    }
}
foreach($id in ($targets.Keys | Sort-Object)) {
    $out=Join-Path $root $id
    New-Item -ItemType Directory -Force "$out/textures" | Out-Null
    $resolution=$targets[$id]
    if(!(Test-Path "$out/files.json")){
        Invoke-WebRequest "https://api.polyhaven.com/files/$id" -UserAgent $agent -OutFile "$out/files.json"
        Start-Sleep -Milliseconds 250
    }
    $list=Get-Content "$out/files.json" -Raw | ConvertFrom-Json -AsHashtable
    $group=$list.gltf[$resolution].gltf
    Get-HavenSource "$out/$id.gltf" $group
    foreach($part in $group.include.Keys) {
        if($part -notmatch '^(textures/)?[a-zA-Z0-9_\-]+\.(bin|jpg|png)$'){throw "Unsupported source path $part"}
        Get-HavenSource "$out/$part" $group.include[$part]
    }
    if($list.Alpha) {
        $alpha=$list.Alpha[$resolution]
        $format=if($alpha.jpg){'jpg'}else{'png'}
        Get-HavenSource "$out/textures/opacity.$format" $alpha[$format]
    }
    Write-Output "Verified $id $resolution"
}
