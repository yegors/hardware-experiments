$ErrorActionPreference='Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Pose($pitch,$yaw=0) { [BenchFrame]::Parse("roll_deg:0`tpitch_deg:$pitch`tyaw_deg:$yaw") }
function Near($actual,$expected,$tolerance) {
    if ($null -eq $actual -or [Math]::Abs($actual-$expected) -gt $tolerance) { throw "Expected $expected, got $actual" }
}
function Value($reading) { [AirReading]::Fresh($reading,0) }
function VerifyGrid($flight) {
    $pose=Pose 0; $img=[Drawing.Bitmap]::new(480,320); $g=[Drawing.Graphics]::FromImage($img)
    try {
        $ref=[AttitudeReference]::new(); $ref.SetLevel($pose); $ref.BeginFront($pose)
        $null=$ref.ObserveFront((Pose 20)); $null=$ref.ObserveFront($pose)
        [PanelInstrument]::Draw($g,$img.Size,$pose,'SIM','Live','',$ref,'',$pose,0,
           [FlightCues]::new(),[ReadoutMeans]::new(),$null,$null,$null,$null,$flight)
        # Project one fixed world intersection. Forward travel must move it down the screen.
        $focal=273/58*180/[Math]::PI; $baseHeight=650*.3048
        $distance=2.79*$baseHeight-$flight.North
        $x=[int](240+$focal*.28*$baseHeight/$distance)
        $y=[int](142.5+$focal*$flight.CameraHeight/$distance)
        $peak=0
        foreach ($dx in -1..1) { foreach ($dy in -1..1) {
            $peak=[Math]::Max($peak,[int]$img.GetPixel($x+$dx,$y+$dy).B)
        } }
        if ($peak -lt $img.GetPixel($x+6,$y+5).B+7) { throw "Ground not at projected position $x,$y" }
        return $y
    } finally { $g.Dispose(); $img.Dispose() }
}
$flight=[FlightPreview]::new(0); $level=Pose 0
$before=VerifyGrid $flight
foreach ($i in 1..40) { $flight.Update($i*50,$level) }
$after=VerifyGrid $flight
if ($after -le $before) { throw 'Ground intersection did not approach' }
Near $flight.North (100*1852/3600*2/[Math]::Sqrt([Math]::Pow(1-6.87535e-6*3450,4.2561))) .01
Near $flight.East 0 .01
Near (Value $flight.Air.Ias) 100 .01
Near (Value $flight.Air.Agl) 650 .01
Near $flight.Air.PressureAltitude.TrendFpm 0 .01
foreach ($pitch in @(8,-8)) {
    $flight=[FlightPreview]::new(0); $pose=Pose $pitch 90
    foreach ($i in 1..240) { $flight.Update($i*50,$pose) }
    $ias=Value $flight.Air.Ias; $agl=Value $flight.Air.Agl; $alt=Value $flight.Air.PressureAltitude
    $vs=$flight.Air.PressureAltitude.TrendFpm
    if (($ias-100)*$pitch -ge 0 -or ($agl-650)*$pitch -le 0 -or $vs*$pitch -le 0) { throw 'Pitch response reversed' }
    Near ($alt-$agl) 2800 .01
    Near $flight.Air.Agl.TrendFpm (-$vs) .01
    Near $flight.North 0 .01
    Near $flight.Air.Gps.Track 90 .01
    if ($flight.East -lt 100 -or $flight.Air.Gps.Longitude -le -79.6) { throw 'GPS failed to follow heading' }
    "After 12 s at pitch $pitch degrees: {0:F1} kt, {1:F0} ft pressure altitude, {2:F0} ft AGL." -f $ias,$alt,$agl
    foreach ($i in 241..1440) { $flight.Update($i*50,$level) }
    Near (Value $flight.Air.Ias) 100 3
    Near $flight.Air.PressureAltitude.TrendFpm 0 65
}
$flight=[FlightPreview]::new(0); $dive=Pose -30
foreach ($i in 1..400) { $flight.Update($i*50,$dive) }
Near (Value $flight.Air.Agl) 0 .01
Near $flight.Air.PressureAltitude.TrendFpm 0 .01
$north=$flight.North; $flight.Update(500000,$level); Near $flight.North $north .01
'Passed level trim, optical flow, pitch response, recovery, GPS direction, ground contact and pause.'
