param([string]$Art = "$PSScriptRoot\..\..\.git\references-mb\meatbash-bell-street\src\art", [string]$Engine = "$HOME\Epic Games\UE_5.9\Engine", [switch]$ImportOnly)
$ErrorActionPreference='Stop'
Push-Location "$PSScriptRoot\.."
try {
$env:MEATBASH_ART = (Resolve-Path $Art).Path
if (!$ImportOnly) {
    New-Item -ItemType Directory -Force Saved/Bake | Out-Null
    if (!(Test-Path Saved/Bake/mesh.tgz)) {
        Invoke-WebRequest 'https://registry.npmjs.org/meshoptimizer/-/meshoptimizer-0.25.0.tgz' -OutFile Saved/Bake/mesh.tgz
    }
    tar -xf Saved/Bake/mesh.tgz -C Saved/Bake package/meshopt_decoder.module.js package/meshopt_simplifier.module.js
    $ffmpeg = uv run --with imageio-ffmpeg python -c "import imageio_ffmpeg as f; print(f.get_ffmpeg_exe())"
    foreach ($name in 'Brute','Ochre','Maw') {
        if (!(Test-Path "SourceArt/$name.glb")) {throw "Restore the private $name.glb in SourceArt. See README.md."}
        & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/Brute.py -- $name
        if ($LASTEXITCODE) {throw "$name rigging failed"}
    }
    foreach ($name in 'FieldJacket','Commuter') {
        if (!(Test-Path "SourceArt/$name.glb")) {throw "Restore the private $name.glb in SourceArt. See README.md."}
        & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --disable-autoexec --python-exit-code 1 --python Tools/Pedestrian.py -- $name
        if ($LASTEXITCODE) {throw "$name reduction failed"}
        uv run --with numpy python Tools/BindPerson.py $name
        if ($LASTEXITCODE) {throw "$name skinning failed"}
        node Tools/Outfit.mjs $name $ffmpeg
        if ($LASTEXITCODE) {throw "$name maps failed"}
    }
    foreach ($name in 'Rat','Cat','Dog') {
        node Tools/Wildlife.mjs $name $ffmpeg
        if ($LASTEXITCODE) {throw "$name rigging failed"}
    }
    & "$PSScriptRoot/Haven.ps1"
    & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/Haven.py
    if ($LASTEXITCODE) {throw 'Poly Haven mesh processing failed'}
    node Tools/Extract.mjs $env:MEATBASH_ART $ffmpeg
    if ($LASTEXITCODE) {throw 'Scan conversion failed'}
    & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/Brute.py -- Strider
    if ($LASTEXITCODE) {throw 'Strider sculpt failed'}
    uv run --with numpy python Tools/Roots.py
    if ($LASTEXITCODE) {throw 'Limb binding failed'}
}
if (Test-Path Tools/Materials.py) {
    node Tools/Thunder.mjs
    if ($LASTEXITCODE) {throw 'Could not synthesize thunder'}
    uv run --with pillow python Tools/Grocery.py
    if ($LASTEXITCODE) {throw 'Could not print the grocery labels'}
    uv run --with numpy --with scipy --with pillow python Tools/Twill.py
    if ($LASTEXITCODE) {throw 'Could not bake seat cloth'}
    uv run --with numpy --with scipy --with pillow python Tools/Whitecaps.py
    if ($LASTEXITCODE) {throw 'Could not bake wave normals and foam'} 
    & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/Fragments.py
    if ($LASTEXITCODE) {throw 'Could not build the fracture meshes'}
    & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/Masonry.py
    if ($LASTEXITCODE) {throw 'Could not build the masonry'}
    & "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "$PWD\Meatbash.uproject" -run=pythonscript "-script=$PWD\Tools\MasonryImport.py" -AllowCommandletRendering -RenderOffscreen -unattended -nosound -nop4 -NoSplash -stdout -FullStdOutLogOutput
    if ($LASTEXITCODE) {throw 'Could not import Nanite masonry'}
    & 'C:/Program Files/Blender Foundation/Blender 5.2/blender.exe' -b --factory-startup --python-exit-code 1 --python Tools/StreetDetail.py
    if ($LASTEXITCODE) {throw 'Could not build street detail'}
    & "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "$PWD\Meatbash.uproject" -run=pythonscript "-script=$PWD\Tools\StreetImport.py" -AllowCommandletRendering -RenderOffscreen -unattended -nosound -nop4 -NoSplash -stdout -FullStdOutLogOutput
    if ($LASTEXITCODE) {throw 'Could not import Nanite street detail'}
    foreach ($material in 'Materials','StreetStains','Blood','FracturedGlass') {
        $log="$PWD\Saved\$material-import.log"
        & "$Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "$PWD\Meatbash.uproject" -run=pythonscript "-script=$PWD\Tools\$material.py" "-abslog=$log" -AllowCommandletRendering -RenderOffscreen -unattended -nosound -nop4 -NoSplash -stdout -FullStdOutLogOutput
        # The editor exits successfully when it substitutes the default
        # material for a failed shader. Reject that substitution as well.
        if ($LASTEXITCODE -or (Select-String -Quiet -LiteralPath $log -Pattern 'Failed to compile Material')) {
            throw "$material import failed. Check $log"
        }
    }
}
} finally { Pop-Location }
