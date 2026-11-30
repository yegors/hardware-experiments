$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms

function Render($fields, $area) {
    $sample = [BenchFrame]::Parse("roll_deg:0`tpitch_deg:0`tyaw_deg:0`t" + ($fields -join "`t"))
    $image = [Drawing.Bitmap]::new(480,320)
    $g = [Drawing.Graphics]::FromImage($image)
    try {
        [PanelInstrument]::Draw($g,$image.Size,$sample,'COM6','Live','',[AttitudeReference]::new(),'',$sample,0,[FlightCues]::new(),[ReadoutMeans]::new())
        $crop = $image.Clone($area,$image.PixelFormat)
        $stream = [IO.MemoryStream]::new()
        try {
            $crop.Save($stream,[Drawing.Imaging.ImageFormat]::Png)
            [Convert]::ToBase64String($stream.ToArray())
        } finally { $stream.Dispose(); $crop.Dispose() }
    } finally { $g.Dispose(); $image.Dispose() }
}
$ias = [Drawing.Rectangle]::new(0,35,78,190)
$zero = @('ias_state:ok','ias_kt:0','ias_age_ms:0')
$failed = Render @('ias_state:fault') $ias
if ($failed -ne (Render @('ias_state:ok','ias_kt:125','ias_age_ms:750') $ias)) { throw 'Expired speed still displayed' }
if ($failed -eq (Render @('ias_state:off') $ias)) { throw 'Fault visually identical to an unconfigured channel' }
if ($failed -eq (Render $zero $ias)) { throw 'Zero airspeed displayed as failed' }
if ((Render $zero $ias) -ne (Render ($zero+'ias_sensor:OTHER') $ias)) { throw 'Hardware name visible on airspeed tape' }
$agl = [Drawing.Rectangle]::new(404,227,76,45)
if ((Render @('agl_state:no_return') $agl) -eq (Render @('agl_state:fault') $agl)) { throw 'Laser return loss displayed as hardware fault' }
$gps = [Drawing.Rectangle]::new(277,274,156,46)
if ((Render @('gps_state:no_fix') $gps) -eq (Render @('gps_state:fault') $gps)) { throw 'GPS acquisition displayed as hardware fault' }
'Passed tape expiry, live zero, hidden module names, hardware fault, no-fix and no-return render checks.'
