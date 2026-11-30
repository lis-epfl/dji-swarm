# Launch swarm_flocking.py, the RC Pro joystick bridge, and the browser GUI in
# Windows Terminal. Runs the multi-drone Olfati-Saber flocking controller (vs.
# dji-joystick.ps1 which runs the single-drone direct-stick controller).
#
# Layout: flocking (left) | controller (right top) / swarm-gui (right bottom).
# The "controller" pane is `python -m rcjoy bridge --profile flocking` from
# ..\rc-joystick\pc: it reads the joystick RC Pro (the LIS_CONTROLLER app) and
# sends the joystick JSON to swarm_flocking.py on UDP :5055. It finds the RC by
# itself (the last RC used, plus a broadcast); -RcIP / config key RcIP gives it
# the address when it cannot. See rc-joystick\README.md.
# The flocking controller pushes telemetry to the GUI by default; swarm_gui.py
# serves the map and (with --open) opens it in the browser automatically.
# Image streaming to the stitcher pipeline (BlockSharedMemory) is no longer a
# separate image_stream.py pane — it runs INSIDE swarm_flocking.py when
# ImageStream is enabled (config key / -ImageStream -> --image-stream), so it
# cannot contend with the controller for the ds_wrapper protocol.
#
# SETTINGS COME FROM flocking.config.psd1 (same folder). Edit that file to change
# the swarm's default launch settings. Any CLI flag you pass here OVERRIDES the
# config file for that one run; anything you omit falls back to the config.
# Precedence: baked-in defaults < flocking.config.psd1 < CLI flag.
#
# Usage:
#   .\dji-flocking.ps1                # use flocking.config.psd1 as-is
#   .\dji-flocking.ps1 -Drones 2      # override just the drone count for this run
#   .\dji-flocking.ps1 -HttpPort 9000
#   .\dji-flocking.ps1 -NoGui         # no map; also passes --no-gui to the controller
#   .\dji-flocking.ps1 -Slow 0.3      # slow test mode: scale all velocities to 30%
#   .\dji-flocking.ps1 -GimbalPitch -30   # start gimbal (and slider) tilted to -30deg
#   .\dji-flocking.ps1 -ConvexHull    # start in GLOBAL_CONVEXHULL heading mode (boundary
#                                     # drones face outward); -PointInwards faces the centroid.
#                                     # Both are just seeds — switchable live from the GUI.
#   .\dji-flocking.ps1 -DemoStitch -StitchOffset 20   # start in demostitch heading mode:
#                                     # the laterally-middle drone points at the stick yaw,
#                                     # neighbours fan out by StitchOffset deg per rank
#                                     # (camera overlap for stitching); both seeds, live in GUI.
#   .\dji-flocking.ps1 -ImageStream   # stream frames to the stitcher (in-process)
#   .\dji-flocking.ps1 -DroneIPs 192.168.100.173,192.168.100.176   # direct-MQTT command
#                                     # path to these RC brokers (order = drone id);
#                                     # normally set via DroneIPs in flocking.config.psd1.
#                                     # Empty DroneIPs (config @()) = AUTO-DISCOVER the RC
#                                     # IPs from the running DroneSwarmServer (id = slot);
#                                     # -DroneIPs server = force the legacy server path.
#   .\dji-flocking.ps1 -NoIdentityCheck   # skip the command<->telemetry identity probe
#   .\dji-flocking.ps1 -MinSeparation 5   # auto-STOP swarming if any pair < 5 m in 3D (0 = off)
#   .\dji-flocking.ps1 -PlaneMode -MaxAlt 40   # start with VERTICAL-PLANE ("wall") swarming:
#                                     # the swarm re-forms as a vertical wall facing the stick
#                                     # heading, on per-drone altitude setpoints. -PlaneGain
#                                     # tunes the pull onto the plane, -PlaneLeash its vertical
#                                     # extent. Toggleable live from the GUI (this is a seed).
#                                     # Launch all drones from ONE FLAT PAD — altitude is
#                                     # takeoff-relative per aircraft — and mind the downwash:
#                                     # a wall stacks drones vertically.
#   .\dji-flocking.ps1 -DObs 3 -R0Obs 4   # obstacle/geofence repulsion cutoff + detection
#                                     # radius (physical metres); -CObs sets the gain.
#                                     # The obstacles/geofence themselves are drawn on the
#                                     # GUI map and persist in shapes.json.
#   .\dji-flocking.ps1 -DShield 0 -NeighbourGap 0   # turn the stick shields off (obstacle
#                                     # range m / neighbour gap m; -NeighbourDecel m/s^2)
#   .\dji-flocking.ps1 -EllipseMaxExcess 0   # avoid every obstacle as its footprint (no
#                                     # ellipses); -EllipseCap sets their max aspect (1-2)
#   .\dji-flocking.ps1 -C2Beta 0 -CDamp 0 -CCore 0 -SlideHeadOn 0 -LookGapShift 0
#                                     # turn off the terms ported from the Unity sim:
#                                     # obstacle damping (-MaxObs = its force ceiling),
#                                     # the close-range damper (-DDamp = its range m),
#                                     # the hollow swarm core (gain, e.g. 1.5 = on),
#                                     # slide round ellipse obstacles, and the hull
#                                     # heading's look-direction gap fill (deg)
#   .\dji-flocking.ps1 -AirlinkBands 2G4,2G4,5G8   # per-drone RF band split (2G4|5G8|DUAL|-),
#                                     # one value = all drones; sent as a one-shot AIRLINK
#                                     # command to each RC at startup (results on the RC screen)
#   .\dji-flocking.ps1 -AirlinkBandwidth 10        # narrow every link to 10 MHz (40|20|10|5|-);
#                                     # the main lever when many links share the site
#   .\dji-flocking.ps1 -VideoMode 1920x1080@24     # cap the camera stream on every RC
#   .\dji-flocking.ps1 -NoLinkScan    # skip the read-only pre-flight link/interference scan
#   .\dji-flocking.ps1 -AirlinkBandwidth 10 -AirlinkMode manual   # bandwidth only STICKS in
#                                     # manual channel mode (in AUTO the aircraft accepts it
#                                     # then reverts ~3 s later), but manual FREEZES the
#                                     # channel and gives up DJI's interference adaptation.
#   .\dji-flocking.ps1 -AirlinkMode auto   # put the radios BACK on DJI's adaptive channel
#                                     # selection. Needed explicitly: blanking the config
#                                     # sends nothing and leaves a manual run in force.
#   .\dji-flocking.ps1 -RecordMaxSeconds 60 -RecordingDir 'D:\Flight clips'
#                                     # GUI "Record clip" button: per-drone 1080p MP4 + a frame
#                                     # index + the flight-data CSVs for that window only, in
#                                     # their own folder under RecordingDir (separate from
#                                     # flight_logs/). Auto-stops at RecordMaxSeconds.
#   .\dji-flocking.ps1 -Offline       # the GUI's obstacle map / Pick building use cached
#                                     # geodata only (prepare the site at the office first,
#                                     # e.g. with .\dji-gui.ps1); config key GeodataOffline.
#   .\dji-flocking.ps1 -RcIP 192.168.100.50   # the joystick RC Pro's address (the chip at
#                                     # the top of LIS_CONTROLLER's screen). Needed once
#                                     # only: the bridge remembers the last RC it used.
#   .\dji-flocking.ps1 -Config .\my-other.psd1   # use a different config file
#
# If PowerShell blocks the script, either run once with:
#   powershell -ExecutionPolicy Bypass -File .\dji-flocking.ps1
# or relax policy for the current user:
#   Set-ExecutionPolicy -Scope CurrentUser RemoteSigned

param(
    [int]$Drones,
    [int]$HttpPort,
    [double]$Slow,
    [double]$GimbalPitch,
    [double]$Cvm,
    [double]$R0,
    [double]$Scale,
    [double]$MinSeparation,
    [double]$DObs,
    [double]$R0Obs,
    [double]$CObs,
    [double]$DShield,
    [double]$NeighbourGap,
    [double]$NeighbourDecel,
    [double]$EllipseMaxExcess,
    [double]$EllipseCap,
    [double]$C2Beta,
    [double]$MaxObs,
    [double]$CDamp,
    [double]$DDamp,
    [double]$CCore,
    [double]$SlideHeadOn,
    [double]$LookGapShift,
    [switch]$ConvexHull,
    [switch]$PointInwards,
    [switch]$DemoStitch,
    [double]$StitchOffset,
    [switch]$PlaneMode,
    [double]$PlaneGain,
    [double]$PlaneLeash,
    [double]$MaxAlt,
    [switch]$NoGui,
    [switch]$ImageStream,
    [switch]$ImageStreamPose,
    [switch]$NoIdentityCheck,
    [string]$RecordingDir,
    [double]$RecordMaxSeconds,
    [string[]]$DroneIPs,
    [string[]]$AirlinkBands,
    [string[]]$AirlinkBandwidth,
    [string]$VideoMode,
    [switch]$NoLinkScan,
    [string]$AirlinkMode,
    [switch]$Offline,
    [string]$RcIP,
    # Print the exact pane command lines (after the config merge and the
    # validation below) as one PRINTARGS_JSON: line, and open nothing. Used by
    # the pre-flight bench (preflight_bench.py) to check this config against
    # the scripts and to fly its simulated flight on it.
    [switch]$PrintArgs,
    [string]$Config = "$PSScriptRoot\flocking.config.psd1"
)

# --- Resolve settings: baked-in defaults < config file < CLI flags -----------
# The baked-in defaults are the fallback for any key missing from the config
# file, so a stale/partial config can never resolve a setting to $null/0.
$settings = @{
    Drones = 3; HttpPort = 8000; Slow = 1.0; GimbalPitch = -10.0
    Heading = 'manual'; PointInwards = $false; StitchOffset = 30.0; NoGui = $false
    ImageStream = $false; ImageStreamPose = $false
    Cvm = 0.0; R0 = 150.0; Scale = 10.0
    DObs = 5.0; R0Obs = 6.0; CObs = 4.3
    DShield = 10.0; NeighbourGap = 4.0; NeighbourDecel = 1.5
    EllipseMaxExcess = 5.0; EllipseCap = 1.5
    C2Beta = 0.5; MaxObs = 0.0; CDamp = 0.4; DDamp = 8.0
    CCore = 0.0; SlideHeadOn = 0.8; LookGapShift = 15.0
    DroneIPs = @()
    IdentityCheck = $true; MinSeparation = 3.0
    PlaneMode = $false; PlaneGain = 0.25; PlaneLeash = 12.0; MaxAlt = 30.0
    AirlinkBands = @(); AirlinkBandwidth = @(); VideoMode = ''
    LinkScan = $true; AirlinkMode = ''
    RecordingDir = 'recordings'; RecordMaxSeconds = 120.0
    GeodataOffline = $false
    RcIP = ''
}

if (-not (Test-Path $Config)) {
    throw "Config file not found: $Config (expected flocking.config.psd1 next to this launcher)"
}
$cfg = Import-PowerShellDataFile -Path $Config
foreach ($k in $cfg.Keys) { $settings[$k] = $cfg[$k] }

# A CLI flag that was actually passed wins over the config. $PSBoundParameters
# only contains parameters the caller supplied, so untouched flags fall through
# to the config value above.
if ($PSBoundParameters.ContainsKey('Drones'))       { $settings.Drones = $Drones }
if ($PSBoundParameters.ContainsKey('HttpPort'))     { $settings.HttpPort = $HttpPort }
if ($PSBoundParameters.ContainsKey('Slow'))         { $settings.Slow = $Slow }
if ($PSBoundParameters.ContainsKey('GimbalPitch'))  { $settings.GimbalPitch = $GimbalPitch }
if ($PSBoundParameters.ContainsKey('Cvm'))          { $settings.Cvm = $Cvm }
if ($PSBoundParameters.ContainsKey('R0'))           { $settings.R0 = $R0 }
if ($PSBoundParameters.ContainsKey('Scale'))        { $settings.Scale = $Scale }
if ($PSBoundParameters.ContainsKey('NoGui'))        { $settings.NoGui = [bool]$NoGui }
if ($PSBoundParameters.ContainsKey('ImageStream'))  { $settings.ImageStream = [bool]$ImageStream }
if ($PSBoundParameters.ContainsKey('ImageStreamPose')) { $settings.ImageStreamPose = [bool]$ImageStreamPose }
if ($PSBoundParameters.ContainsKey('RecordingDir'))     { $settings.RecordingDir = $RecordingDir }
if ($PSBoundParameters.ContainsKey('RecordMaxSeconds')) { $settings.RecordMaxSeconds = $RecordMaxSeconds }
if ($PSBoundParameters.ContainsKey('PointInwards')) { $settings.PointInwards = [bool]$PointInwards }
if ($PSBoundParameters.ContainsKey('StitchOffset')) { $settings.StitchOffset = $StitchOffset }
if ($PSBoundParameters.ContainsKey('PlaneMode'))    { $settings.PlaneMode = [bool]$PlaneMode }
if ($PSBoundParameters.ContainsKey('PlaneGain'))    { $settings.PlaneGain = $PlaneGain }
if ($PSBoundParameters.ContainsKey('PlaneLeash'))   { $settings.PlaneLeash = $PlaneLeash }
if ($PSBoundParameters.ContainsKey('MaxAlt'))       { $settings.MaxAlt = $MaxAlt }
if ($PSBoundParameters.ContainsKey('DroneIPs'))     { $settings.DroneIPs = $DroneIPs }
if ($PSBoundParameters.ContainsKey('AirlinkBands'))     { $settings.AirlinkBands = $AirlinkBands }
if ($PSBoundParameters.ContainsKey('AirlinkBandwidth')) { $settings.AirlinkBandwidth = $AirlinkBandwidth }
if ($PSBoundParameters.ContainsKey('VideoMode'))        { $settings.VideoMode = $VideoMode }
if ($PSBoundParameters.ContainsKey('MinSeparation')){ $settings.MinSeparation = $MinSeparation }
if ($PSBoundParameters.ContainsKey('DObs'))         { $settings.DObs = $DObs }
if ($PSBoundParameters.ContainsKey('R0Obs'))        { $settings.R0Obs = $R0Obs }
if ($PSBoundParameters.ContainsKey('CObs'))         { $settings.CObs = $CObs }
if ($PSBoundParameters.ContainsKey('DShield'))      { $settings.DShield = $DShield }
if ($PSBoundParameters.ContainsKey('NeighbourGap')) { $settings.NeighbourGap = $NeighbourGap }
if ($PSBoundParameters.ContainsKey('NeighbourDecel')) { $settings.NeighbourDecel = $NeighbourDecel }
if ($PSBoundParameters.ContainsKey('EllipseMaxExcess')) { $settings.EllipseMaxExcess = $EllipseMaxExcess }
if ($PSBoundParameters.ContainsKey('EllipseCap'))   { $settings.EllipseCap = $EllipseCap }
if ($PSBoundParameters.ContainsKey('C2Beta'))       { $settings.C2Beta = $C2Beta }
if ($PSBoundParameters.ContainsKey('MaxObs'))       { $settings.MaxObs = $MaxObs }
if ($PSBoundParameters.ContainsKey('CDamp'))        { $settings.CDamp = $CDamp }
if ($PSBoundParameters.ContainsKey('DDamp'))        { $settings.DDamp = $DDamp }
if ($PSBoundParameters.ContainsKey('CCore'))        { $settings.CCore = $CCore }
if ($PSBoundParameters.ContainsKey('SlideHeadOn'))  { $settings.SlideHeadOn = $SlideHeadOn }
if ($PSBoundParameters.ContainsKey('LookGapShift')) { $settings.LookGapShift = $LookGapShift }
# -ConvexHull / -DemoStitch are convenience aliases that force a heading mode.
if ($ConvexHull -and $DemoStitch) { throw "-ConvexHull and -DemoStitch are mutually exclusive" }
if ($ConvexHull)                                    { $settings.Heading = 'convexhull' }
if ($DemoStitch)                                    { $settings.Heading = 'demostitch' }
# -NoIdentityCheck disables the command<->telemetry identity probe for one run.
if ($NoIdentityCheck)                               { $settings.IdentityCheck = $false }
# -NoLinkScan skips the read-only pre-flight link/interference scan for one run.
if ($NoLinkScan)                                    { $settings.LinkScan = $false }
if ($PSBoundParameters.ContainsKey('AirlinkMode'))  { $settings.AirlinkMode = $AirlinkMode }
if ($PSBoundParameters.ContainsKey('Offline'))      { $settings.GeodataOffline = [bool]$Offline }
if ($PSBoundParameters.ContainsKey('RcIP'))         { $settings.RcIP = $RcIP }

$Drones       = [int]$settings.Drones
$HttpPort     = [int]$settings.HttpPort
$Slow         = [double]$settings.Slow
$GimbalPitch  = [double]$settings.GimbalPitch
$Cvm          = [double]$settings.Cvm
$R0           = [double]$settings.R0
$Scale        = [double]$settings.Scale
$NoGui        = [bool]$settings.NoGui
$ImageStream  = [bool]$settings.ImageStream
$ImageStreamPose = [bool]$settings.ImageStreamPose
$PointInwards = [bool]$settings.PointInwards
$StitchOffset = [double]$settings.StitchOffset
$PlaneMode    = [bool]$settings.PlaneMode
$PlaneGain    = [double]$settings.PlaneGain
$PlaneLeash   = [double]$settings.PlaneLeash
$MaxAlt       = [double]$settings.MaxAlt
$Heading      = ("$($settings.Heading)").ToLower()
$DroneIPs     = @($settings.DroneIPs | Where-Object { "$_".Trim() -ne '' })
$IdentityCheck = [bool]$settings.IdentityCheck
$MinSeparation = [double]$settings.MinSeparation
$DObs          = [double]$settings.DObs
$R0Obs         = [double]$settings.R0Obs
$CObs          = [double]$settings.CObs
$DShield       = [double]$settings.DShield
$NeighbourGap  = [double]$settings.NeighbourGap
$NeighbourDecel = [double]$settings.NeighbourDecel
$EllipseMaxExcess = [double]$settings.EllipseMaxExcess
$EllipseCap    = [double]$settings.EllipseCap
$C2Beta        = [double]$settings.C2Beta
$MaxObs        = [double]$settings.MaxObs
$CDamp         = [double]$settings.CDamp
$DDamp         = [double]$settings.DDamp
$CCore         = [double]$settings.CCore
$SlideHeadOn   = [double]$settings.SlideHeadOn
$LookGapShift  = [double]$settings.LookGapShift
$AirlinkBands     = @($settings.AirlinkBands | Where-Object { "$_".Trim() -ne '' })
$AirlinkBandwidth = @($settings.AirlinkBandwidth | ForEach-Object { "$_".Trim() } | Where-Object { $_ -ne '' })
$VideoMode        = "$($settings.VideoMode)".Trim()
$LinkScan         = [bool]$settings.LinkScan
$AirlinkMode      = "$($settings.AirlinkMode)".Trim().ToLower()
$RecordingDir     = "$($settings.RecordingDir)".Trim()
$RecordMaxSeconds = [double]$settings.RecordMaxSeconds
$GeodataOffline   = [bool]$settings.GeodataOffline
$RcIP             = "$($settings.RcIP)".Trim()

# Command-path mode from the DroneIPs value:
#   @()                     -> 'auto'    (swarm_flocking.py discovers the RC IPs from
#                                         DroneSwarmServer's RTSP connections; id = slot)
#   @('server')             -> 'server'  (legacy path via DroneSwarmServer, ~4.5 Hz)
#   @('<ip>', '<ip>', ...)  -> 'explicit' (port-pinned drone ids, verified by the probe)
$CmdMode = 'explicit'
if ($DroneIPs.Count -eq 0) { $CmdMode = 'auto' }
elseif ($DroneIPs.Count -eq 1 -and @('server','legacy') -contains "$($DroneIPs[0])".ToLower()) { $CmdMode = 'server' }

# --- Validate resolved settings ----------------------------------------------
if ($Drones -lt 1) { throw "Drones must be >= 1 (got $Drones)" }
if ($Slow -le 0) { throw "Slow must be > 0 (e.g. 0.3 for 30% speed) (got $Slow)" }
if ($GimbalPitch -lt -90.0 -or $GimbalPitch -gt 60.0) {
    throw "GimbalPitch must be in [-90, 60] (DJI Mini 3 Pro tilt range) (got $GimbalPitch)"
}
if (@('manual', 'convexhull', 'demostitch') -notcontains $Heading) {
    throw "Heading must be 'manual', 'convexhull' or 'demostitch' (got '$Heading')"
}
if ($StitchOffset -lt 5 -or $StitchOffset -gt 90) {
    throw "StitchOffset must be in [5, 90] degrees (got $StitchOffset)"
}
if ($CmdMode -eq 'explicit' -and $DroneIPs.Count -lt $Drones) {
    throw ("DroneIPs lists only $($DroneIPs.Count) address(es) but Drones is $Drones " +
           "(order = drone id; extras beyond Drones are fine)")
}
if ($MinSeparation -lt 0) { throw "MinSeparation must be >= 0 (0 disables) (got $MinSeparation)" }
# Bounds mirror swarm_plane.py's PLANE_GAIN_MIN/MAX and swarm_flocking.py's
# validation, so a bad value fails here instead of after the panes open.
if ($PlaneGain -lt 0.02 -or $PlaneGain -gt 1.0) {
    throw "PlaneGain must be in [0.02, 1.0] m/s per m of offset (got $PlaneGain)"
}
if ($PlaneLeash -le 0) { throw "PlaneLeash must be > 0 metres (got $PlaneLeash)" }
if ($MaxAlt -le 1.0) { throw "MaxAlt must be > the 1 m altitude floor (got $MaxAlt)" }
if ($PlaneMode -and $Heading -ne 'manual') {
    # The controller would override it anyway; say so before anything flies.
    # NB: ASCII only inside PowerShell string literals here - this file has no
    # BOM, so PS 5.1 reads it as ANSI and a UTF-8 dash/quote byte can terminate
    # the string mid-expression. Non-ASCII is fine in comments.
    Write-Host ("[dji-flocking] NOTE: PlaneMode forces manual heading - " +
                "'$Heading' cannot apply on a vertical wall.") -ForegroundColor Yellow
}
if ($DObs -le 0) { throw "DObs must be > 0 (physical metres) (got $DObs)" }
if ($R0Obs -lt $DObs) { throw "R0Obs must be >= DObs (detect at least as far as the repulsion reaches) (got R0Obs=$R0Obs, DObs=$DObs)" }
if ($CObs -lt 0) { throw "CObs must be >= 0 (got $CObs)" }
if ($DShield -lt 0) { throw "DShield must be >= 0 (0 disables the obstacle shield) (got $DShield)" }
if ($NeighbourGap -lt 0) { throw "NeighbourGap must be >= 0 (0 disables the neighbour shield) (got $NeighbourGap)" }
if ($NeighbourDecel -le 0) { throw "NeighbourDecel must be > 0 (got $NeighbourDecel)" }
if ($EllipseMaxExcess -lt 0) { throw "EllipseMaxExcess must be >= 0 (0 = footprints only) (got $EllipseMaxExcess)" }
if ($EllipseCap -lt 1 -or $EllipseCap -gt 2) { throw "EllipseCap must be in [1, 2] (got $EllipseCap)" }
if ($C2Beta -lt 0 -or $C2Beta -gt 1) { throw "C2Beta must be in [0, 1] (got $C2Beta)" }
if ($MaxObs -lt 0) { throw "MaxObs must be >= 0 (0 = no ceiling) (got $MaxObs)" }
if ($CDamp -lt 0 -or $CDamp -gt 0.5) { throw "CDamp must be in [0, 0.5] (got $CDamp)" }
if ($DDamp -lt 0) { throw "DDamp must be >= 0 (0 disables the damper) (got $DDamp)" }
if ($CCore -lt 0 -or $CCore -gt 5) { throw "CCore must be in [0, 5] (got $CCore)" }
if ($SlideHeadOn -lt 0 -or $SlideHeadOn -gt 1.5) { throw "SlideHeadOn must be in [0, 1.5] (got $SlideHeadOn)" }
if ($LookGapShift -lt 0 -or $LookGapShift -gt 45) { throw "LookGapShift must be in [0, 45] (got $LookGapShift)" }
if ($NeighbourGap -gt 0 -and $NeighbourGap -le $MinSeparation) {
    Write-Host ("[dji-flocking] WARNING: NeighbourGap $NeighbourGap m is not above " +
                "MinSeparation $MinSeparation m - pairs held at the gap will trip " +
                "the min-separation failsafe.") -ForegroundColor Yellow
}
# Bounds mirror clip_recorder.py's MAX_SECONDS_MIN/MAX (and swarm_flocking.py's
# --record-max-s validation), so a bad value fails before the panes open.
if ($RecordMaxSeconds -lt 1 -or $RecordMaxSeconds -gt 900) {
    throw "RecordMaxSeconds must be in [1, 900] seconds (got $RecordMaxSeconds)"
}
if (-not $RecordingDir) { throw "RecordingDir must not be empty" }
# Fail here rather than letting swarm_flocking.py reject it after the panes open.
if ($AirlinkMode -and $AirlinkMode -notin @('auto', 'manual')) {
    throw "AirlinkMode must be 'auto', 'manual' or '' (got '$AirlinkMode')"
}
foreach ($bw in $AirlinkBandwidth) {
    if ($bw -notin @('40', '20', '10', '5', '-')) {
        throw "AirlinkBandwidth entries must be 40, 20, 10, 5 or '-' (MHz) (got '$bw')"
    }
}
# The joystick RC's address goes to `rcjoy bridge --rc`. Empty = the bridge finds it.
$RcIPParsed = $null
if ($RcIP -and -not ($RcIP -match '^\d{1,3}(\.\d{1,3}){3}$' -and
                     [System.Net.IPAddress]::TryParse($RcIP, [ref]$RcIPParsed))) {
    throw "RcIP must be an IPv4 address or '' (got '$RcIP')"
}

$CmdPathDesc = switch ($CmdMode) {
    'auto'     { "auto-discover RC IPs from DroneSwarmServer (drone id = server slot)" }
    'server'   { "via DroneSwarmServer (legacy, ~4.5 Hz, forced)" }
    'explicit' { "direct MQTT [$($DroneIPs -join ', ')]" }
}
$AirlinkDesc = if ($AirlinkBands.Count -or $AirlinkBandwidth.Count -or $VideoMode) {
    "bands=[$($AirlinkBands -join ',')] bw=[$($AirlinkBandwidth -join ',')]MHz video=$VideoMode"
} else { "unmanaged (DJI auto)" }
Write-Host ("[dji-flocking] config $Config -> drones=$Drones slow=$Slow gimbal=$GimbalPitch " +
            "heading=$Heading pointInwards=$PointInwards stitchOffset=$StitchOffset " +
            "noGui=$NoGui imageStream=$ImageStream " +
            "c_vm=$Cvm r0=$R0 scale=$Scale minSep=$MinSeparation identityCheck=$IdentityCheck " +
            "planeMode=$PlaneMode planeGain=$PlaneGain planeLeash=$PlaneLeash maxAlt=$MaxAlt " +
            "dObs=$DObs r0Obs=$R0Obs cObs=$CObs " +
            "dShield=$DShield neighbourGap=$NeighbourGap neighbourDecel=$NeighbourDecel " +
            "ellipseMaxExcess=$EllipseMaxExcess ellipseCap=$EllipseCap " +
            "c2Beta=$C2Beta maxObs=$MaxObs cDamp=$CDamp dDamp=$DDamp cCore=$CCore " +
            "slideHeadOn=$SlideHeadOn lookGapShift=$LookGapShift " +
            "httpPort=$HttpPort cmdPath=$CmdPathDesc airlink=$AirlinkDesc " +
            "linkScan=$LinkScan airlinkMode=$(if ($AirlinkMode) { $AirlinkMode } else { 'unchanged' }) recordDir=$RecordingDir recordMax=${RecordMaxSeconds}s " +
            "joystickRc=$(if ($RcIP) { $RcIP } else { 'auto' })")

# --- Build the swarm_flocking.py CLI -----------------------------------------
# Format doubles invariantly so the decimal point survives locales that use a
# comma separator, and only forward a flag when it differs from the script's own
# default so the command line stays clean.
function Inv([double]$v) { $v.ToString([System.Globalization.CultureInfo]::InvariantCulture) }

$SlowArg   = if ($Slow -ne 1.0)         { " --slow " + (Inv $Slow) }               else { "" }
$GimbalArg = if ($GimbalPitch -ne -10.0){ " --gimbal-pitch " + (Inv $GimbalPitch) } else { "" }
$CvmArg    = if ($Cvm -ne 0.0)          { " --c-vm " + (Inv $Cvm) }                else { "" }
$R0Arg     = if ($R0 -ne 150.0)         { " --r0 " + (Inv $R0) }                   else { "" }
$ScaleArg  = if ($Scale -ne 10.0)       { " --scale " + (Inv $Scale) }             else { "" }

# Heading control seed: convexhull = GLOBAL_CONVEXHULL (heading_convexhull.py;
# boundary drones face outward, -PointInwards flips to the centroid);
# demostitch = stitch fan (heading_demostitch.py; middle drone on the stick
# yaw, neighbours offset by StitchOffset deg per rank). Default is manual
# stick yaw. All settings stay switchable from the GUI; the offset is
# forwarded whenever it differs from the script default so a live GUI switch
# into demostitch starts from the configured value.
$HeadingArg = ""
if ($Heading -eq 'convexhull') { $HeadingArg += " --heading convexhull" }
if ($Heading -eq 'demostitch') { $HeadingArg += " --heading demostitch" }
if ($PointInwards)             { $HeadingArg += " --point-inwards" }
if ($StitchOffset -ne 30.0)    { $HeadingArg += " --stitch-offset " + (Inv $StitchOffset) }

# In-process image streaming to the stitcher pipeline (replaces the old
# standalone image_stream.py pane, which starved the controller's ds_wrapper
# access and collapsed the cmd/telem rates).
# --image-stream-pose implies --image-stream on the Python side, so only the
# stronger flag is forwarded when both are set.
$ImageStreamArg = if ($ImageStreamPose) { " --image-stream-pose" }
                  elseif ($ImageStream) { " --image-stream" } else { "" }

# Command path: explicit IP list or forced legacy 'server' get forwarded;
# auto mode passes nothing (it is swarm_flocking.py's default — the script
# discovers the RC IPs from DroneSwarmServer's RTSP connections itself).
$DroneIPsArg = switch ($CmdMode) {
    'auto'     { "" }
    'server'   { " --drone-ips server" }
    'explicit' { " --drone-ips " + ($DroneIPs -join ',') }
}

# Identity probe (on by default in the script; only forward the opt-out) and
# the min-separation failsafe (script default 3.0 m; forward when different).
$IdentityArg = if (-not $IdentityCheck)   { " --no-identity-check" }                     else { "" }
$MinSepArg   = if ($MinSeparation -ne 3.0){ " --min-separation " + (Inv $MinSeparation) } else { "" }

# Vertical-plane ("wall") swarming. PlaneMode only SEEDS the GUI toggle; gain
# and leash are forwarded whenever they differ from the script defaults so a
# live GUI toggle later starts from the configured values. MaxAlt raises the
# ceiling every commanded altitude is clamped to — needed for a tall wall.
$PlaneArg = ""
if ($PlaneMode)              { $PlaneArg += " --plane-mode" }
if ($PlaneGain -ne 0.25)     { $PlaneArg += " --plane-gain " + (Inv $PlaneGain) }
if ($PlaneLeash -ne 12.0)    { $PlaneArg += " --plane-leash " + (Inv $PlaneLeash) }
if ($MaxAlt -ne 30.0)        { $PlaneArg += " --max-alt " + (Inv $MaxAlt) }

# Obstacle/geofence repulsion tuning (physical metres; script defaults 5/6/4.3).
$DObsArg  = if ($DObs -ne 5.0)  { " --d-obs " + (Inv $DObs) }   else { "" }
$R0ObsArg = if ($R0Obs -ne 6.0) { " --r0-obs " + (Inv $R0Obs) } else { "" }
$CObsArg  = if ($CObs -ne 4.3)  { " --c-obs " + (Inv $CObs) }   else { "" }
# Stick shields (script defaults 10 m / 4 m / 1.5 m/s^2; 0 m turns one off).
$ShieldArg = ""
if ($DShield -ne 10.0)       { $ShieldArg += " --d-shield " + (Inv $DShield) }
if ($NeighbourGap -ne 4.0)   { $ShieldArg += " --neighbour-gap " + (Inv $NeighbourGap) }
if ($NeighbourDecel -ne 1.5) { $ShieldArg += " --neighbour-decel " + (Inv $NeighbourDecel) }
# Obstacle ellipses (script defaults 5 m / 1.5; 0 m = footprints only).
if ($EllipseMaxExcess -ne 5.0) { $ShieldArg += " --ellipse-max-excess " + (Inv $EllipseMaxExcess) }
if ($EllipseCap -ne 1.5)     { $ShieldArg += " --ellipse-cap " + (Inv $EllipseCap) }
# Terms ported from the Unity sim (script defaults below; 0 turns one off).
if ($C2Beta -ne 0.5)         { $ShieldArg += " --c2-beta " + (Inv $C2Beta) }
if ($MaxObs -ne 0.0)         { $ShieldArg += " --max-obs " + (Inv $MaxObs) }
if ($CDamp -ne 0.4)          { $ShieldArg += " --c-damp " + (Inv $CDamp) }
if ($DDamp -ne 8.0)          { $ShieldArg += " --d-damp " + (Inv $DDamp) }
if ($CCore -ne 0.0)          { $ShieldArg += " --c-core " + (Inv $CCore) }
if ($SlideHeadOn -ne 0.8)    { $ShieldArg += " --slide-head-on " + (Inv $SlideHeadOn) }
if ($LookGapShift -ne 15.0)  { $ShieldArg += " --look-gap-shift " + (Inv $LookGapShift) }

# One-shot AirLink / camera-stream setup at startup (empty = send nothing,
# leaving every link on DJI's own auto selection). NOTE: "send nothing" is not
# "restore defaults" — band/bandwidth persist in the RC/aircraft firmware, so a
# setting applied on a previous run stays until it is explicitly overwritten.
$AirlinkArg = ""
if ($AirlinkBands.Count)     { $AirlinkArg += " --airlink-bands " + ($AirlinkBands -join ',') }
if ($AirlinkBandwidth.Count) { $AirlinkArg += " --airlink-bandwidth " + ($AirlinkBandwidth -join ',') }
if ($VideoMode)              { $AirlinkArg += " --video-mode $VideoMode" }
# Read-only pre-flight link/interference scan (on by default; forward the opt-out).
$LinkScanArg = if (-not $LinkScan) { " --no-link-scan" } else { "" }
$AirlinkModeArg = if ($AirlinkMode) { " --airlink-mode $AirlinkMode" } else { "" }

# GUI clip recording. Single-quoted so an absolute path with spaces survives
# the double-quoted -Command "..." string the panes are launched with.
$RecordArg = ""
if ($RecordingDir -ne 'recordings') { $RecordArg += " --recording-dir '$RecordingDir'" }
if ($RecordMaxSeconds -ne 120.0)    { $RecordArg += " --record-max-s " + (Inv $RecordMaxSeconds) }

# The GUI pane: GeodataOffline = no outbound geodata requests (swisstopo
# LiDAR/terrain, cadastral survey, OSM) - the obstacle map and Pick building
# then use only what is cached in geodata_cache\ (prepare the site at the
# office). Map tiles are fetched by the browser either way.
$GuiArgs = if ($GeodataOffline) { " --offline" } else { "" }

$FlockArgs = "$SlowArg$GimbalArg$HeadingArg$PlaneArg$CvmArg$R0Arg$ScaleArg$ImageStreamArg$DroneIPsArg$IdentityArg$MinSepArg$DObsArg$R0ObsArg$CObsArg$ShieldArg$AirlinkArg$LinkScanArg$AirlinkModeArg$RecordArg"

# The joystick pane runs the RC Pro bridge from this repo (stdlib Python,
# no conda env). The flocking profile puts the spacing on the right dial,
# in swarm_flocking.py's 0.6-1.4 range.
$AosDir    = $PSScriptRoot
$CtrlDir   = (Resolve-Path (Join-Path $PSScriptRoot '..\rc-joystick\pc')).Path

# The pane command lines, built once so -PrintArgs prints exactly what runs.
$FlockCmd = "python swarm_flocking.py --drones $Drones$FlockArgs"
if ($NoGui) { $FlockCmd += " --no-gui" }
$GuiCmd   = "python swarm_gui.py --http-port $HttpPort --open$GuiArgs"
$CtrlCmd  = "python -m rcjoy bridge --profile flocking"
if ($RcIP) { $CtrlCmd += " --rc $RcIP" }

if ($PrintArgs) {
    $out = [ordered]@{
        flocking = $FlockCmd
        gui = $(if ($NoGui) { $null } else { $GuiCmd })
        controller = $CtrlCmd
        drones = $Drones
        aos_dir = $AosDir
        controller_dir = $CtrlDir
    }
    Write-Output ("PRINTARGS_JSON:" + ($out | ConvertTo-Json -Compress))
    return
}

# Pre-flight bench reminder. It never blocks a launch: it only says when the
# bench (preflight_bench.py) has not passed on the code being launched.
try {
    $BenchStatus = & python "$PSScriptRoot\preflight_bench.py" --stamp-status 2>$null
    if ($BenchStatus) {
        $BenchColor = if ($LASTEXITCODE -eq 0) { 'DarkGray' } else { 'Yellow' }
        Write-Host "[dji-flocking] $BenchStatus" -ForegroundColor $BenchColor
    }
} catch {}

if ($NoGui) {
    wt.exe --size 240,60 `
      new-tab --title "flocking" `
        -d "$AosDir" `
        PowerShell -NoExit -Command "$FlockCmd" `
      `; split-pane -V --size 0.25 --title "controller" `
        -d "$CtrlDir" `
        PowerShell -NoExit -Command "$CtrlCmd"
}
else {
    wt.exe --size 240,60 `
      new-tab --title "flocking" `
        -d "$AosDir" `
        PowerShell -NoExit -Command "$FlockCmd" `
      `; split-pane -V --size 0.25 --title "controller" `
        -d "$CtrlDir" `
        PowerShell -NoExit -Command "$CtrlCmd" `
      `; split-pane -H --size 0.45 --title "swarm-gui" `
        -d "$AosDir" `
        PowerShell -NoExit -Command "$GuiCmd"
}
