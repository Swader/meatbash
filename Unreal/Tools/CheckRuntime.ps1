param([Parameter(Mandatory)][string]$Log)
$ErrorActionPreference='Stop'
# An Unreal ensure can return exit code zero and leave the game check marked PASS.
$pattern='Tuning rejected|Failed to find object|Failed to load package|Fatal error|invariant failed|Error: |Failed to compile Material|Handled ensure|Ensure condition failed'
$failure=Select-String -LiteralPath $Log -Pattern $pattern | Select-Object -First 1
if ($failure) {throw "Unreal reported a failure in $Log at line $($failure.LineNumber). $($failure.Line.Trim())"}
