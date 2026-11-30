param([string]$Capture, [string]$RenderDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Check($condition,$name) { if (!$condition) { throw $name } }
function Near($actual,$expected) { Check ($null -ne $actual -and [Math]::Abs($actual-$expected) -lt .02) "Expected $expected, got $actual" }
function Packet($time=1000000,$game='0,3,0,0,0,1',$abs='0,3,0,0,0,1',$gyro='0,3,0,0,-0.05236',$ext='session:first') {
    "I2|$time|$game|$abs|0,2,13,6,-40|0,3,0,0.980665,9.80665|$gyro|0,3,0,0,0|0,3,0,0,9.81|$ext"
}
$base = [BenchFrame]::Parse((Packet))
$air = @('pa_state:ok','pa_ft:-120','pa_age_ms:745','pa_vs_fpm:-200','msl_state:ok','msl_ft:500','msl_age_ms:0') -join [char]9
foreach ($wire in @((Packet -ext $air), (@('roll_deg:0','pitch_deg:0','yaw_deg:0',$air) -join [char]9))) {
    $decoded = [BenchFrame]::Parse($wire)
    Near ([AirReading]::Fresh($decoded.PressureAltitude,4)) -120
    Near $decoded.PressureAltitude.TrendFpm -200
    Near ([AirReading]::Fresh($decoded.Msl,5)) 500
    Check ($null -eq [AirReading]::Fresh($decoded.PressureAltitude,5)) 'Pressure altitude freshness or source mixed with MSL'
}
$ref = [AttitudeReference]::new()
Check ($null -eq $ref.TurnRate($base,0)) 'Unaligned turn displayed'
$ref.SetLevel($base)
$ref.BeginFront($base)
$null = $ref.ObserveFront([BenchFrame]::Parse("roll_deg:0`tpitch_deg:20`tyaw_deg:90"))
Check ($ref.ObserveFront($base)) 'No forward axis'
Near ($ref.TurnRate($base,0)) 3
$turn = [TurnRateHistory]::new()
foreach ($i in 0..30) {
    $turn.Add($i*40000, (.1 * [Math]::Pow(-1,$i)))
    if ($i -gt 0) { Near $turn.Indication 0; Near $turn.Digits 0 }
}
# Steady standard-rate input replaces all the noise after one second.
foreach ($i in 31..60) { $turn.Add($i*40000,3) }
Near $turn.Indication 3
Near $turn.Digits 3
$turn.Add(2400000,-45)
Near $turn.Indication 3
$turn.Add(2700000,-3)
Check ($null -eq $turn.Indication -and $null -eq $turn.Digits) 'Turn retained across stale gyro gap'
$turn.Add(2740000,-3)
Near $turn.Indication -3
Near $turn.Digits -3
$turn.Add(2780000,$null)
Check ($null -eq $turn.Indication -and $null -eq $turn.Digits) 'Turn retained after missing gyro'
# Irregularly spaced reports, including a window edge between two reports.
$us = 0
foreach ($i in 0..40) {
    $us += @(17000,63000,41000)[$i%3]
    $turn.Add($us,2*$us/1000000)
}
Near $turn.Indication (2*$us/1000000-1)
$turn.Clear()
$turn.Add(0,3.01); $turn.Add(40000,3.01)
foreach ($i in 2..31) { $turn.Add($i*40000,3.06) }
Near $turn.Digits 3
$turn.Clear()
foreach ($i in 0..30) { $turn.Add($i*40000,.22) }
Near $turn.Indication 0
foreach ($i in 31..60) { $turn.Add($i*40000,.3) }
Near $turn.Indication .3
foreach ($i in 61..90) { $turn.Add($i*40000,.18) }
Near $turn.Indication .18
foreach ($i in 91..120) { $turn.Add($i*40000,.1) }
Near $turn.Digits 0
Near $turn.Indication 0
Near ($ref.SlipG($base,0)) .1
Check ($null -eq $ref.SlipG($base,200)) 'Stale ball'
Check ($null -eq $ref.TurnRate($base,200)) 'Stale gyro'
$bank = [BenchFrame]::Parse((Packet -game '0,3,0.258819,0,0,0.965926' -gyro '0,3,0,-0.02618,-0.045345'))
Near ($ref.TurnRate($bank,0)) 3
Near ($ref.Apply($bank)).Roll 30
$state=''
Near ($ref.MagneticHeading($base,0,[ref]$state)) 90
$west = [BenchFrame]::Parse((Packet -abs '0,3,0,0,1,0'))
Near ($ref.MagneticHeading($west,0,[ref]$state)) 270
Near ($ref.Apply($west)).Yaw 0
$badMag = [BenchFrame]::Parse((Packet -abs '0,0,0,0,0,1'))
Check ($null -eq $ref.MagneticHeading($badMag,0,[ref]$state)) 'Bad magnetic heading'
Near ($ref.Apply($badMag)).Yaw 0
Check ($null -eq [BenchFrame]::Parse((Packet -game '0,3,1,1,1,1'))) 'Invalid game quaternion'
$vertical = [BenchFrame]::Parse((Packet -game '0,3,0,-0.707107,0,0.707107'))
Check ($null -eq $ref.TurnRate($vertical,0)) 'Vertical turn singularity'
# Change the selected nose to the adjacent edge. Lateral force should now be
# measured along sensor X, while earth-vertical turning keeps the same sign.
$side = [AttitudeReference]::new()
$side.SetLevel($base)
$side.BeginFront($base)
$null = $side.ObserveFront([BenchFrame]::Parse("roll_deg:-20`tpitch_deg:0`tyaw_deg:90"))
Check ($side.ObserveFront($base)) 'Adjacent edge selection'
Near ($side.SlipG($base,0)) 0
Near ($side.TurnRate($base,0)) 3
$history = [PoseHistory]::new()
$history.Add($base)
$second = [BenchFrame]::Parse((Packet -time 1040000 -game '0,3,0.5,0,0,0.866025'))
$history.Add($second)
Near ([BenchFrame]::Angles($history.At(1020000))).Roll 30
Near ($history.VerticalRange(1020000,100,[Numerics.Vector3]::UnitZ)) 86.6025
Check ($null -eq $history.VerticalRange(1050000,100,[Numerics.Vector3]::UnitZ)) 'Extrapolated laser'
Check ($null -eq $history.VerticalRange(1020000,100,(-[Numerics.Vector3]::UnitZ))) 'Upward beam accepted'
$laser = [BenchFrame]::Parse((Packet -time 1041000 -game '2000,3,0.5,0,0,0.866025' -ext "session:first`tlaser_us:1040500`tlaser_ft:100`tbeam_x:0`tbeam_y:0`tbeam_z:1"))
$history.PairRange($laser)
Check ($null -eq $laser.Agl) 'Used laser without pose bracket'
$third = [BenchFrame]::Parse((Packet -time 1080000 -game '0,3,0.5,0,0,0.866025'))
$history.Add($third)
$history.PairRange($third)
Near ([AirReading]::Fresh($third.Agl,0)) 50
$reset = [BenchFrame]::Parse((Packet -ext 'session:second'))
$history.Add($reset); $history.PairRange($reset)
Check ($null -eq $history.At(1040000) -and $null -eq $reset.Agl) 'Retained pose or range across reset'
$dialogType = [BenchFrame].Assembly.GetType('CompassSetup')
$script:sentId = ''
$send = [Func[string,bool]]{ param($id) $script:sentId = $id; return $true }
$dialog = [Activator]::CreateInstance($dialogType,@($send))
try {
    $button = @($dialog.Controls | Where-Object { $_ -is [Windows.Forms.Button] })[0]
    $click = [Windows.Forms.Button].GetMethod('OnClick',[Reflection.BindingFlags]'NonPublic,Instance')
    $dialog.UpdateSample($base,0,$ref)
    $diagnostics = @($dialog.Controls | Where-Object { $_.Text -match 'Field\s+42\.5.*X\s+13\.0.*Y\s+6\.0.*Z\s+-40\.0' })
    Check ($diagnostics.Count -eq 1) 'Fresh field magnitude and axes missing from compass settings'
    $dialog.UpdateSample($base,1000,$ref)
    Check ($diagnostics[0].Text -notmatch '\d') 'Stale magnetic values remain in compass settings'
    $dialog.UpdateSample($base,0,$ref)
    $click.Invoke($button,@([EventArgs]::Empty))
    $dialog.UpdateSample($base,0,$ref)
    $click.Invoke($button,@([EventArgs]::Empty))
    $dialog.UpdateSample($badMag,0,$ref)
    Check (!$button.Enabled) 'Offered save on poor quality'
    $dialog.UpdateSample($base,0,$ref)
    Check $button.Enabled 'Save unavailable on good quality'
    $click.Invoke($button,@([EventArgs]::Empty))
    Check ($script:sentId -match '^[a-f0-9]{8}$') 'No request identifier'
    $dialog.Acknowledge('DCD bogus OK')
    $dialog.UpdateSample($base,0,$ref)
    Check (!$button.Enabled -and $button.Text -eq 'Save to sensor') 'Accepted unrelated acknowledgement'
    $dialog.Acknowledge("DCD $script:sentId WAIT")
    $dialog.UpdateSample($base,0,$ref)
    Check $button.Enabled 'Refused save could not be retried'
    $click.Invoke($button,@([EventArgs]::Empty))
    $dialog.Acknowledge("DCD $script:sentId OK")
    $dialog.UpdateSample($base,0,$ref)
    Check (!$button.Enabled -and $button.Text -eq 'Saved to sensor') 'No save confirmation'
    $dialog.UpdateSample($reset,0,$ref)
    Check (@($dialog.Controls | Where-Object { $_.Text -like '*quality recovered*' }).Count -eq 1) 'Missing recovery confirmation'
} finally { $dialog.Dispose() }
if ($Capture) {
    $frames = @(Get-Content -LiteralPath $Capture | ForEach-Object { [BenchFrame]::Parse($_) })
    Check ($frames.Count -gt 10) 'Insufficient live samples'
    $last = 0; $maxAge = 0; $ready = 0
    foreach ($f in $frames) {
        Check ($f.GamePose -and $f.MagneticPose -and $f.MagneticField -and $f.Acceleration -and $f.Gyro -and $f.Linear -and $f.Gravity) 'Missing live channel'
        Check ($f.PoseUs -gt $last) 'Non-monotonic pose'
        $last = $f.PoseUs
        $maxAge = [Math]::Max($maxAge,[Math]::Max(($f.TimeUs-$f.PoseUs)/1000,[Math]::Max($f.RotationAge,$f.MagneticAge)))
        if ($f.MagneticQuality -ge 2 -and $f.RotationQuality -ge 2) { $ready++ }
    }
    $hz=($frames.Count-1)*1e6/($frames[-1].TimeUs-$frames[0].TimeUs)
    "Live replay: $($frames.Count) seven-report frames, $hz Hz, $ready compass-ready, max attitude/field age $maxAge ms."
}
if ($RenderDirectory) {
    foreach ($size in @([Drawing.Size]::new(480,320),[Drawing.Size]::new(800,480))) {
        $bitmap=[Drawing.Bitmap]::new($size.Width,$size.Height)
        $graphics=[Drawing.Graphics]::FromImage($bitmap)
        try {
            [PanelInstrument]::Draw($graphics,$size,$ref.Apply($bank),'COM6','Live','',$ref,'',$bank,0,[FlightCues]::new(),[ReadoutMeans]::new(),[DirectTo]::new(),.1,3)
            $bitmap.Save((Join-Path $RenderDirectory "imu2-panel-$($size.Width).png"))
        } finally { $graphics.Dispose(); $bitmap.Dispose() }
    }
}
'Passed motion, source independence, calibration gates, freshness, time alignment and laser pairing.'
