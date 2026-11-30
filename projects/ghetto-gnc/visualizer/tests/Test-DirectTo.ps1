param([string]$PreviewDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Frame($gps) { [BenchFrame]::Parse("roll_deg:0`tpitch_deg:0`tyaw_deg:0`t$gps") }
function Assert($condition, $message) { if (!$condition) { throw $message } }
$route = [DirectTo]::new()
$raw = Frame "gps_state:ok`tgps_age_ms:120`tgps_lat:0`tgps_lon:179.95`tgps_trk_deg:95`tgps_gs_kt:90"
$route.Set(0, -179.95)
$route.Update($raw.Gps, 0, $false)
Assert ($route.Mode -eq 'DIRECT' -and [Math]::Abs($route.Distance - 6) -lt .02) 'Date line distance'
Assert ([Math]::Abs($route.Bearing - 90) -lt .001 -and [Math]::Abs($route.TrackError + 5) -lt .001) 'True track steering'
$route.Update($raw.Gps, 1880, $false)
Assert ($route.Mode -eq 'WAIT GPS' -and $null -eq $route.Distance -and $null -eq $route.TrackError) 'Stale fix retained'
$route.Update($raw.Gps, 0, $true)
Assert ($route.Mode -eq 'SUSP' -and $null -eq $route.TrackError) 'Cues failed to suspend'
$prefix = "gps_state:ok`tgps_lat:43`tgps_lon:-79`tgps_age_ms:0"
$route.Set(44,-79)
$north = Frame "$prefix`tgps_trk_deg:359`tgps_gs_kt:80"
$route.Update($north.Gps,0,$false)
Assert ($route.TrackError -eq 1) 'North wrap'
foreach ($motion in @('', "gps_trk_deg:60`tgps_gs_kt:0", 'gps_gs_kt:150', "gps_gs_kt:100`tgps_trk_deg:NaN")) {
    $route.Update((Frame "$prefix`t$motion").Gps,0,$false)
    Assert ($route.Mode -eq 'WAIT TRACK' -and $null -eq $route.TrackError) 'Missing or unusable track accepted'
}
foreach ($bad in @('', 'gps_state:no_fix', "gps_state:ok`tgps_lat:91`tgps_lon:0`tgps_age_ms:0", "$prefix`tgps_lat:43")) {
    $route.Update((Frame $bad).Gps,0,$false)
    Assert ($route.Mode -eq 'WAIT GPS' -and $null -eq $route.Distance) 'Invalid fix accepted'
}
$route.Set(43,-79)
$route.Update($north.Gps,0,$false)
$route.Update($raw.Gps,0,$false)
Assert ($route.Arrived -and $null -eq $route.TrackError) 'Arrival failed to latch'
$route.Clear()
$route.Update($north.Gps,0,$false)
Assert ($route.Mode -eq 'OFF' -and $null -eq $route.Bearing) 'End route'

if ($PreviewDirectory) {
    $dest = (Resolve-Path $PreviewDirectory).Path
    $raw = [BenchFrame]::Parse("roll_deg:0`tpitch_deg:0`tyaw_deg:56`timu_mode:spi`trv_quality:3`trv_age_ms:10`tmx_ut:11.4`tmy_ut:18.2`tmz_ut:-45.6`tmag_quality:3`tmag_age_ms:48`tgps_state:ok`tgps_lat:43.6705`tgps_lon:-79.4212`tgps_trk_deg:52`tgps_gs_kt:102`tgps_age_ms:70`tias_state:ok`tias_kt:96`tias_age_ms:10`tax_ms2:0`tay_ms2:0`taz_ms2:9.807`tacc_age_ms:0")
    $route.Set(43.75,-79.17)
    foreach ($size in @([Drawing.Size]::new(480,320), [Drawing.Size]::new(800,480))) {
        $window = [AttitudeWindow]::new('PREVIEW')
        function Member($name) { $window.GetType().GetField($name, 'Instance,NonPublic') }
        (Member 'timer').GetValue($window).Stop()
        $window.ClientSize = $size
        $window.Opacity = 0
        $window.ShowInTaskbar = $false
        $window.Show()
        $ref = (Member 'reference').GetValue($window)
        $ref.Clear()
        $ref.SetLevel($raw)
        $ref.BeginFront($raw)
        $null = $ref.ObserveFront([BenchFrame]::Parse("roll_deg:0`tpitch_deg:20`tyaw_deg:0"))
        $null = $ref.ObserveFront($raw)
        (Member 'route').GetValue($window).Set($route.Latitude,$route.Longitude)
        (Member 'frame').SetValue($window,$raw)
        (Member 'status').SetValue($window,'Live')
        $now = (Member 'clock').GetValue($window).ElapsedMilliseconds
        (Member 'lastFrame').SetValue($window,$now)
        (Member 'history').GetValue($window).Add($now,$ref.Apply($raw),1,0)
        $window.GetType().GetMethod('SyncControls',[Reflection.BindingFlags]'Instance,NonPublic').Invoke($window,@())
        $bitmap = [Drawing.Bitmap]::new($size.Width,$size.Height)
        try {
            $window.FormBorderStyle = 'None'
            $window.ClientSize = $size
            $window.DrawToBitmap($bitmap,[Drawing.Rectangle]::new([Drawing.Point]::Empty,$size))
            $bitmap.Save((Join-Path $dest "direct-to-$($size.Width).png"))
        } finally { $window.Dispose(); $bitmap.Dispose() }
        $editorType = [AttitudeWindow].Assembly.GetType('WaypointEditor')
        $editor = [Activator]::CreateInstance($editorType, @($route,$size))
        $bitmap = [Drawing.Bitmap]::new($editor.Width,$editor.Height)
        try {
            $editor.Opacity = 0
            $editor.ShowInTaskbar = $false
            $editor.Show()
            [Windows.Forms.Application]::DoEvents()
            $editor.DrawToBitmap($bitmap,[Drawing.Rectangle]::new([Drawing.Point]::Empty,$editor.Size))
            $bitmap.Save((Join-Path $dest "waypoint-editor-$($size.Width).png"))
            $layout = $editor.Controls[0]
            $inputs = $layout.GetControlFromPosition(0,1)
            $pad = $layout.GetControlFromPosition(1,1)
            function Tap($caption) {
                $key = $pad.Controls | Where-Object Text -eq $caption
                Assert ($key.Height -ge 40 -and $key.Width -ge 40) "Small touch target $caption"
                $key.PerformClick()
            }
            $lat = $inputs.GetControlFromPosition(0,1)
            $lon = $inputs.GetControlFromPosition(0,3)
            $lat.Focus() | Out-Null
            Tap 'Clear'; Tap '9'; Tap '9'
            $activate = $layout.GetControlFromPosition(1,2)
            $activate.PerformClick()
            Assert ($editor.DialogResult -ne 'OK') 'Accepted 99 degrees latitude'
            Tap 'Del'; Tap 'Next'; Tap 'Clear'; Tap '8'; Tap '1'
            ($pad.GetControlFromPosition(3,1)).PerformClick()
            Assert ($lat.Text -eq '9' -and $lon.Text -eq '-81') 'Touch edit, field selection or sign'
            $activate.PerformClick()
            Assert ($editor.DialogResult -eq 'OK' -and $editor.Longitude -eq -81) 'Touch activation'
        } finally { $bitmap.Dispose(); $editor.Dispose() }
    }
}
'Passed waypoint geometry, track wrap, fix freshness, source validity, suspension, arrival and cancellation.'
