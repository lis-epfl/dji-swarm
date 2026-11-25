# Launch the LIS_Swarm browser GUI server (swarm_gui.py) and open it.
#
# The GUI only DISPLAYS telemetry pushed by a running flight controller
# (joystick_controller.py / swarm_flocking.py). Start one of those too — they
# push to the GUI by default. The GUI never touches ds_wrapper, so this can run
# in its own (non-elevated) terminal on any Python >= 3.7.
#
# It is also where the obstacle map is built: "Build obstacle map" in the
# Obstacles panel (Swiss cadastral survey + swisstopo LiDAR). Running this alone
# at the office with internet PREPARES the site (downloads are cached in
# geodata_cache/), so in the field it works with -Offline.
#
# Usage:
#   .\dji-gui.ps1                 # serve on 127.0.0.1:8000 and open a browser
#   .\dji-gui.ps1 -HttpPort 9000
#   .\dji-gui.ps1 -Lan            # bind 0.0.0.0 so a tablet on the LAN can view
#   .\dji-gui.ps1 -Offline        # no outbound geodata requests: cached data only
#   .\dji-gui.ps1 -GeodataCache 'D:\geodata'   # where the LiDAR/cadastre cache lives
#   .\dji-gui.ps1 -NoBuildingLookup   # older name for -Offline
#
# If PowerShell blocks the script, either run once with:
#   powershell -ExecutionPolicy Bypass -File .\dji-gui.ps1
# or relax policy for the current user:
#   Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

param(
    [int]$HttpPort = 8000,
    [switch]$Lan,
    # No outbound geodata requests (swisstopo LiDAR/terrain, cadastral survey,
    # OpenStreetMap): the obstacle map and Pick building use only what is
    # already cached. Map tiles are fetched by the browser and are unaffected.
    [switch]$Offline,
    # Older name for -Offline (it used to cover only Pick building's queries).
    [switch]$NoBuildingLookup,
    # Folder for the downloaded LiDAR/terrain tiles, cadastral footprints and
    # prepared sites (default: geodata_cache\ next to swarm_gui.py).
    [string]$GeodataCache,
    # Print the swarm_gui.py command line as one PRINTARGS_JSON: line and open
    # nothing (the pre-flight bench checks it against the script's flags).
    [switch]$PrintArgs
)

$HttpHost = if ($Lan) { "0.0.0.0" } else { "127.0.0.1" }
$Extra = ""
if ($Offline -or $NoBuildingLookup) { $Extra += " --offline" }
# Single-quoted so a path with spaces survives the double-quoted -Command.
if ($GeodataCache) { $Extra += " --geodata-cache '$GeodataCache'" }

$GuiCmd = "python swarm_gui.py --http-host $HttpHost --http-port $HttpPort --open$Extra"
if ($PrintArgs) {
    Write-Output ("PRINTARGS_JSON:" + (@{ gui = $GuiCmd } | ConvertTo-Json -Compress))
    return
}

wt.exe --size 240,60 `
  new-tab --title "swarm-gui" `
    -d "C:\Users\jarvis\Documents\DJI_Swarm\AOS server" `
    PowerShell -NoExit -Command "$GuiCmd"
