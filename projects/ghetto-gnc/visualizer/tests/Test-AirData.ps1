$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Frame($extras, $roll = 0, $pitch = 0, $yaw = 0) {
    [BenchFrame]::Parse("roll_deg:$roll`tpitch_deg:$pitch`tyaw_deg:$yaw`t$extras")
}
function Check($condition, $label) { if (!$condition) { throw $label } }
function Near($value, $expected) { Check ($null -ne $value -and [Math]::Abs($value - $expected) -lt .01) "Expected $expected, got $value" }

$ref = [AttitudeReference]::new()
$rest = Frame "ax_ms2:9.80665`tay_ms2:0`taz_ms2:0`tacc_age_ms:0" 0 0 160
$ref.SetLevel($rest)
$ref.BeginFront($rest)
$null = $ref.ObserveFront((Frame '' -20 0 160))
Check ($ref.ObserveFront($rest)) 'No front mapping'
$ref.SetLevel($rest)
Near ($ref.Apply($rest)).Yaw 0
Near ($ref.LoadG($rest,0)) 1
$negative = Frame "ax_ms2:-19.6133`tay_ms2:5`taz_ms2:2`tacc_age_ms:0"
Near ($ref.LoadG($negative,0)) -2
Check ($null -eq $ref.LoadG($rest,500)) 'Stale G displayed'
Check ($null -eq $ref.LoadG((Frame 'sim_vertical_m:10'),0)) 'Legacy G invented'
$tmp = Join-Path ([IO.Path]::GetTempPath()) ("mount-" + [Guid]::NewGuid() + '.txt')
try {
    $ref.Save($tmp)
    $loaded = [AttitudeReference]::new()
    $loaded.Load($tmp)
    Check $loaded.Aligned 'Mount lost on reload'
    $loaded.OnSample($rest)
    Near ($loaded.Apply($rest)).Yaw 0
    Near ($loaded.Apply((Frame '' -15 0 160))).Pitch 15
    Near ($loaded.LoadG($negative,0)) -2
    $loaded.Clear()
    $loaded.Save($tmp)
    $ref.Load($tmp)
    Check (!$ref.Aligned -and !$ref.NormalSet) 'Clear did not replace saved mount'
    [IO.File]::WriteAllText($tmp, 'invalid')
    $rejected = $false
    try { $ref.Load($tmp) } catch { $rejected = $true }
    Check $rejected 'Malformed saved settings accepted'
} finally { if ([IO.File]::Exists($tmp)) { [IO.File]::Delete($tmp) } }

$f = Frame "msl_ft:-120`tmsl_state:ok`tmsl_age_ms:700`tmsl_sensor:BMP585`tagl_state:no_return`tagl_ft:30`tagl_age_ms:0"
Near ([AirReading]::Fresh($f.Msl,49)) -120
Check ([AirReading]::Status($f.Msl,50) -eq 'Stale') 'MSL did not expire'
Check ([AirReading]::Status($f.Agl,0) -eq 'No return' -and $null -eq [AirReading]::Fresh($f.Agl,0)) 'Invalid range accepted'
Check ([AirReading]::Status($f.Ias,0) -eq 'No feed') 'Missing source shown as connected'
$bad = Frame "ias_state:ok`tias_kt:NaN`tias_age_ms:0"
Check ([AirReading]::Status($bad.Ias,0) -eq 'Invalid') 'Nonfinite IAS accepted'
$trend = Frame "agl_ft:120`tagl_state:ok`tagl_age_ms:20`tagl_closure_fpm:240`tmsl_ft:3200`tmsl_state:ok`tmsl_age_ms:5`tmsl_vs_fpm:-190"
Near $trend.Agl.TrendFpm 240
Near $trend.Msl.TrendFpm -190
$c = [FlightCues]::new()
$c.Update((Frame '' 61 -12),$true,172)
Check ($c.Warnings -eq 'BANK LIMIT  /  VNE' -and $c.Cautions -eq 'PITCH LOW') 'Multiple excursions'
Check ($c.WingsLevelDirection -eq -1 -and $c.HorizonDirection -eq -1) 'Right bank, low nose directions'
$c.Update((Frame '' 59 -9),$true,171)
Check ($c.Warnings -eq 'BANK LIMIT  /  VNE' -and $c.Cautions -eq 'PITCH LOW') 'Hysteresis'
$c.Update((Frame '' -46 26),$true,132)
Check (!$c.Warnings -and $c.Cautions -eq 'BANK ANGLE  /  PITCH HIGH  /  CAUTION SPEED') 'Caution thresholds'
Check ($c.WingsLevelDirection -eq 1 -and $c.HorizonDirection -eq 1) 'Left bank, high nose directions'
$c.Update((Frame '' 179 20),$true,$null)
Check ($c.WingsLevelDirection -eq 0) 'Ambiguous inverted bank arrow'
$c.Update((Frame '' -50 89),$true,$null)
Check ($c.WingsLevelDirection -eq 0) 'Near-vertical bank arrow'
$c.Update((Frame '' -70 30),$false,$null)
Check (!$c.Warnings -and !$c.Cautions) 'Unaligned or stale source triggered a cue'
Check ($c.WingsLevelDirection -eq 0 -and $c.HorizonDirection -eq 0) 'Unaligned direction cue'
$history = [ReadoutHistory]::new()
$history.Add(0, (Frame '' 179 2 -179), 1, 0)
$history.Add(100, (Frame '' -179 8 179), 2, 0)
$display = $history.At(100)
Check ([Math]::Abs($display.Roll) -gt 178 -and [Math]::Abs($display.Yaw) -gt 178) 'Angle crossed zero at wrap'
Check ($display.Pitch -gt 5 -and $display.Load -gt 1.5) 'Motion response lagging'
$history.Add(550, (Frame '' 0 20 0), $null, 0)
Check ($null -eq $history.At(550).Load) 'Missing load is still visible'
$history.Add(1000, (Frame '' 0 2 0), 3, 0)
Near $history.At(1000).Load 3
Check ($null -eq $history.At(1500).Load) 'Load remained past accelerometer expiry'
Check ($null -eq $history.At(1750).Pitch) 'Stale attitude readout'
$history.Add(1750, (Frame '' 0 1 0), 1, 0)
Near $history.At(1750).Pitch 1
$history.Clear()
Check ($null -eq $history.At(1750).Roll) 'Calibration reset retained filtered data'
'Passed persistence, re-zero, G sign and expiry, sensor status, validity gates and DA40 cue tests.'

$compass = [AttitudeReference]::new()
$state = ''
$field = "imu_mode:spi`tmx_ut:-12.4`tmy_ut:21.6`tmz_ut:47.8`tmag_quality:2`tmag_age_ms:100`trv_quality:3`trv_age_ms:10"
$north = Frame $field 0 0 -1
Near $north.MagneticField.X -12.4
Check ($null -eq $compass.MagneticHeading($north,0,[ref]$state)) 'Unaligned compass'
$compass.SetLevel($north)
$compass.BeginFront($north)
$null = $compass.ObserveFront((Frame $field 0 18 -1))
$null = $compass.ObserveFront($north)
Near ($compass.MagneticHeading($north,0,[ref]$state)) 359
$east = Frame $field 0 0 90
$compass.SetLevel($east)
Near ($compass.Apply($east)).Yaw 0
Near ($compass.MagneticHeading($east,0,[ref]$state)) 90
Check ($null -eq $compass.MagneticHeading($east,400,[ref]$state)) 'Expired magnetometer'
Check ($null -eq $compass.MagneticHeading((Frame ($field.Replace('rv_quality:3','rv_quality:0'))),0,[ref]$state)) 'Uncalibrated rotation'
Check ($null -eq $compass.MagneticHeading((Frame ''),0,[ref]$state)) 'Relative yaw used as magnetic'
$compass.BeginFront($east)
$null = $compass.ObserveFront((Frame $field -20 0 90))
$null = $compass.ObserveFront($east)
Near ($compass.MagneticHeading($east,0,[ref]$state)) 180
'Passed compass axes, front remap, north wrap, level independence, quality and stale-source checks.'
