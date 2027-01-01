# Installed UE links TraceLog as a prebuilt object. Game C++ defines cannot change it.
# Rebuild only that module with the same game toolchain. Leave the engine and editor alone.
param([Parameter(Mandatory)][string]$Engine, [Parameter(Mandatory)][string]$Configuration)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/..").Path
$base = "$root/Intermediate/Build/Win64/x64"
$game = "$base/UnrealGame/$Configuration/Meatbash"
$target = "$base/Meatbash/$Configuration"
$name = if ($Configuration -eq 'Development') { 'Meatbash' } else { "Meatbash-Win64-$Configuration" }
$out = (New-Item -ItemType Directory -Force "$target/LocalTrace").FullName
$link = Get-Content -LiteralPath "$target/$name.exe.rsp"
$stock = @($link -match '/TraceLog/Module\.TraceLog\.cpp\.obj"$')
$lib = @($link -match '^/LIBPATH:".*/MSVC/[^/]+/lib/x64"$')
if ($stock.Count -ne 1 -or $lib.Count -ne 1) { throw 'Expected one installed UE TraceLog object and one x64 MSVC toolchain' }
$bin = $lib[0] -replace '^/LIBPATH:"(.*)/lib/x64"$','$1/bin/Hostx64/x64'

$sdk = @($link -match '^/LIBPATH:".*/lib/[^/]+/um/x64"$')
if ($sdk.Count -ne 1) { throw 'Expected the Windows SDK used by UnrealBuildTool' }
$tools = $sdk[0] -replace '^/LIBPATH:"(.*)/lib/([^/]+)/um/x64"$','$1/bin/$2/x64'
$oldPath = $env:PATH
Push-Location "$Engine/Source"
try {
    $cpp = Get-ChildItem Runtime/TraceLog/Private -Recurse -Filter *.cpp |
        Where-Object FullName -NotMatch '\\Detail\\(Android|Apple|Unix)\\' | Sort-Object FullName
    if ('Control.cpp' -notin $cpp.Name) { throw 'Missing Unreal TraceLog sources' }
    $cpp | ForEach-Object { '#include "' + $_.FullName.Replace('\','/') + '"' } |
        Set-Content "$out/LocalTrace.cpp" -Encoding utf8
    $defines = @('/DSUPPRESS_PER_MODULE_INLINE_FILE','/DUE_TRACE_SUPPRESS_ASSERT','/D_CRT_SECURE_NO_WARNINGS',
                 '/DUE_TRACE_ALLOW_TCP_CONTROL=0','/DUE_TRACE_ALLOW_TCP_TRACING=0')
    & "$bin/cl.exe" "@$game/Meatbash.Shared.rsp" /std:c++20 /GR- /TP "/FI$game/Definitions.Meatbash.h" /IRuntime/TraceLog/Private @defines "/Fo$out/LocalTrace.obj" "$out/LocalTrace.cpp"
    if ($LASTEXITCODE) { throw 'Could not compile offline TraceLog' }

    $link.Replace($stock[0], """$out/LocalTrace.obj""") | Set-Content "$out/LocalTrace.rsp" -Encoding utf8
    $env:PATH = "$tools;$bin;$oldPath" # link needs the matching manifest tool
    & "$bin/link.exe" "@$out/LocalTrace.rsp"
    if ($LASTEXITCODE) { throw 'Could not link offline game' }
} finally {
    $env:PATH = $oldPath
    Pop-Location
}
