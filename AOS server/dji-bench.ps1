# Run the pre-flight bench test (preflight_bench.py) in this terminal: one
# command, PASS or FAIL, before anything flies. The default run needs no
# hardware and no admin, takes about a minute and a half, and flies the
# operator's flocking.config.psd1 in a simulated fleet (see preflight_bench.py).
#
# Usage:
#   .\dji-bench.ps1                   # software + simulated flights
#   .\dji-bench.ps1 -Hardware         # + READ-ONLY checks against DroneSwarmServer
#                                     #   and the RCs: run ELEVATED, server up,
#                                     #   drones on the ground, no controller running
#   .\dji-bench.ps1 -Android          # + compile both Android apps (slow)
#   .\dji-bench.ps1 -Only sitl_flight,unit   # a subset (no pass stamp written)
#   .\dji-bench.ps1 -List             # what each check covers
#
# If PowerShell blocks the script, either run once with:
#   powershell -ExecutionPolicy Bypass -File .\dji-bench.ps1
# or relax policy for the current user:
#   Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

param(
    [switch]$Hardware,
    [switch]$Android,
    [string]$Only,
    [string]$Skip,
    [int]$Drones,
    [switch]$Keep,
    [switch]$List
)

$BenchArgs = @()
if ($Hardware) { $BenchArgs += '--hardware' }
if ($Android)  { $BenchArgs += '--android' }
if ($Only)     { $BenchArgs += @('--only', $Only) }
if ($Skip)     { $BenchArgs += @('--skip', $Skip) }
if ($Drones)   { $BenchArgs += @('--drones', "$Drones") }
if ($Keep)     { $BenchArgs += '--keep' }
if ($List)     { $BenchArgs += '--list' }

Push-Location $PSScriptRoot
try {
    & python preflight_bench.py @BenchArgs
    $code = $LASTEXITCODE
}
finally {
    Pop-Location
}

if (-not $List) {
    if ($code -eq 0) {
        Write-Host "Pre-flight bench PASSED." -ForegroundColor Green
    }
    else {
        Write-Host "Pre-flight bench FAILED (exit $code) - do not fly this code." -ForegroundColor Red
    }
}
exit $code
