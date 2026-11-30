# Launch joystick_controller.py, the RC Pro joystick bridge and the browser GUI
# in Windows Terminal. Runs the single-drone direct joystick controller (vs.
# dji-flocking.ps1 which runs the multi-drone Olfati-Saber flocking controller).
# Layout: joystick (left) | controller (right top) / swarm-gui (right bottom).
#
# The GUI is not optional here: its Start/Stop buttons are the ONLY way to
# enable and disable Virtual Stick (swarm_gui.py forwards them on UDP :5098).
# The joystick's s1 switch no longer arms VS (it is a latched toggle).
#
# The "controller" pane is `python -m rcjoy bridge --profile joystick` from
# ..\rc-joystick\pc: it reads the joystick RC Pro (the LIS_CONTROLLER app) and
# sends the joystick JSON to joystick_controller.py on UDP :5055. The joystick
# profile puts the RC's left (gimbal) dial on angular.x, which
# joystick_controller.py reads as the gimbal. See rc-joystick\README.md.
#
# Usage:
#   .\dji-joystick.ps1
#   .\dji-joystick.ps1 -Slow 0.3      # slow test mode: scale all velocities to 30%
#   .\dji-joystick.ps1 -HttpPort 9000 # the GUI on another port (default 8000)
#   .\dji-joystick.ps1 -RcIP 192.168.100.50   # the joystick RC's address, needed once
#                                     # only: the bridge remembers the last RC it used
# If PowerShell blocks the script, either run once with:
#   powershell -ExecutionPolicy Bypass -File .\dji-joystick.ps1
# or relax policy for the current user:
#   Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

param(
    [double]$Slow = 1.0,
    [string]$RcIP = '',
    [int]$HttpPort = 8000,
    # Print the pane command lines as one PRINTARGS_JSON: line and open
    # nothing (the pre-flight bench checks them against the script's flags).
    [switch]$PrintArgs
)

if ($Slow -le 0) { throw "-Slow must be > 0 (e.g. -Slow 0.3 for 30% speed)" }
if ($HttpPort -lt 1 -or $HttpPort -gt 65535) { throw "-HttpPort must be 1-65535 (got $HttpPort)" }
$RcIP = "$RcIP".Trim()
$RcIPParsed = $null
if ($RcIP -and -not ($RcIP -match '^\d{1,3}(\.\d{1,3}){3}$' -and
                     [System.Net.IPAddress]::TryParse($RcIP, [ref]$RcIPParsed))) {
    throw "-RcIP must be an IPv4 address (got '$RcIP')"
}

# Forward --slow to joystick_controller.py only when slowing down. Format
# invariantly so the decimal point survives locales that use a comma separator.
$SlowArg = ""
if ($Slow -ne 1.0) {
    $SlowArg = " --slow " + $Slow.ToString([System.Globalization.CultureInfo]::InvariantCulture)
}

$AosDir  = $PSScriptRoot
$CtrlDir = (Resolve-Path (Join-Path $PSScriptRoot '..\rc-joystick\pc')).Path

$JoyCmd  = "python joystick_controller.py$SlowArg"
$GuiCmd  = "python swarm_gui.py --http-port $HttpPort --open"
$CtrlCmd = "python -m rcjoy bridge --profile joystick"
if ($RcIP) { $CtrlCmd += " --rc $RcIP" }

if ($PrintArgs) {
    $out = [ordered]@{ joystick = $JoyCmd; gui = $GuiCmd; controller = $CtrlCmd; controller_dir = $CtrlDir }
    Write-Output ("PRINTARGS_JSON:" + ($out | ConvertTo-Json -Compress))
    return
}

wt.exe --size 240,60 `
  new-tab --title "joystick" `
    -d "$AosDir" `
    PowerShell -NoExit -Command "$JoyCmd" `
  `; split-pane -V --size 0.25 --title "controller" `
    -d "$CtrlDir" `
    PowerShell -NoExit -Command "$CtrlCmd" `
  `; split-pane -H --size 0.45 --title "swarm-gui" `
    -d "$AosDir" `
    PowerShell -NoExit -Command "$GuiCmd"
