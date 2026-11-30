param([string]$RenderDirectory)
$ErrorActionPreference='Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
$window=[AttitudeWindow]::new('PREVIEW')
$t=$window.GetType(); $flags=[Reflection.BindingFlags]'NonPublic,Instance'
function Field($name) { $t.GetField($name,$flags) }
function ReadPreview { (Field 'preview').GetValue($window) }
try {
    (Field 'timer').GetValue($window).Stop()
    $toggle=(Field 'previewMenu').GetValue($window)
    $profile=$window.ContextMenuStrip.Items | Where-Object Text -eq 'Aircraft profile'
    if ($profile.DropDownItems.Count -ne 1 -or !$profile.DropDownItems[0].Checked) {throw 'Missing selected aircraft profile'}
    $profile.DropDownItems[0].PerformClick()
    if (!$window.Text.Contains('DA40 NG')) {throw 'Profile selection did not update title'}
    if (!$window.ContextMenuStrip.Items.Contains($toggle) -or $toggle.Checked -or $null -ne (ReadPreview)) { throw 'Preview should start off' }
    $toggle.PerformClick()
    $flight=ReadPreview
    $first=$flight.Air
    if (!$toggle.Checked -or [AirReading]::Fresh($first.Ias,0) -ne 100 -or
        [AirReading]::Fresh($first.PressureAltitude,0) -ne 3450 -or [AirReading]::Fresh($first.Agl,0) -ne 650 -or
        [GpsFix]::Status($first.Gps,0) -ne 'Fix') { throw 'Incorrect startup profile' }
    $lat=$first.Gps.Latitude
    $now=([FlightPreview].GetField('previousMs',$flags)).GetValue($flight)
    $flight.Update($now+100,$null)
    if ($flight.Air.Gps.Latitude -le $lat -or [AirReading]::Fresh($flight.Air.Ias,0) -ne 100) { throw 'Offline level flight failed' }
    if ($null -ne (Field 'frame').GetValue($window)) { throw 'Mock values entered live telemetry' }
    $restart=$window.ContextMenuStrip.Items | Where-Object Text -eq 'Restart at 5,000 ft AGL'
    $restart.PerformClick(); $flight=ReadPreview
    if ([AirReading]::Fresh($flight.Air.Agl,0) -ne 5000) {throw 'High-altitude restart failed'}
    $now=([FlightPreview].GetField('previousMs',$flags)).GetValue($flight)
    if ($RenderDirectory) {
        $window.FormBorderStyle='None'; $window.MinimumSize=[Drawing.Size]::Empty
        $window.StartPosition='Manual'; $window.Location=[Drawing.Point]::new(-10000,-10000); $window.ShowInTaskbar=$false
        $window.Show()
        $ref=(Field 'reference').GetValue($window)
        $extras="imu_mode:spi`trv_quality:3`trv_age_ms:0`tmag_quality:3`tmag_age_ms:0`tmx_ut:15`tmy_ut:4`tmz_ut:-42`tax_ms2:0`tay_ms2:0`taz_ms2:9.80665`tacc_age_ms:0"
        $rest=[BenchFrame]::Parse("roll_deg:0`tpitch_deg:0`tyaw_deg:80`t$extras")
        $ref.SetLevel($rest); $ref.BeginFront($rest)
        $null=$ref.ObserveFront([BenchFrame]::Parse("roll_deg:0`tpitch_deg:20`tyaw_deg:80")); $null=$ref.ObserveFront($rest)
        $f=[BenchFrame]::Parse("roll_deg:12`tpitch_deg:3`tyaw_deg:85`t$extras")
        foreach ($i in 1..200) { $flight.Update($now+100+50*$i,$ref.Apply($f),85) }
        (Field 'frame').SetValue($window,$f); (Field 'status').SetValue($window,'Live')
        foreach ($width in @(480,800)) {
            $height=if ($width -eq 480) {320} else {480}
            $window.ClientSize=[Drawing.Size]::new($width,$height)
            (Field 'lastFrame').SetValue($window,(Field 'clock').GetValue($window).ElapsedMilliseconds)
            $bitmap=[Drawing.Bitmap]::new($width,$height)
            try {
                $window.DrawToBitmap($bitmap,$window.ClientRectangle)
                $bitmap.Save((Join-Path $RenderDirectory "air-gps-preview-$width.png"))
            } finally { $bitmap.Dispose() }
        }
    }
    $toggle.PerformClick()
    if ($toggle.Checked -or $null -ne (ReadPreview)) { throw 'Mock data retained after toggle off' }
} finally { $window.Dispose() }
'Passed menu toggle, all four mock channels, animation, offline use and isolation from live input.'
