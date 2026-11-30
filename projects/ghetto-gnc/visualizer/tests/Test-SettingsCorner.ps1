$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
$window = [AttitudeWindow]::new('PREVIEW')
$flags = [Reflection.BindingFlags]'NonPublic,Instance'
function Field($name) { $window.GetType().GetField($name,$flags) }
function Snapshot {
    (Field 'lastFrame').SetValue($window,(Field 'clock').GetValue($window).ElapsedMilliseconds)
    $bitmap = [Drawing.Bitmap]::new($window.Width,$window.Height)
    $window.DrawToBitmap($bitmap,$window.ClientRectangle)
    $bitmap
}
try {
    (Field 'timer').GetValue($window).Stop()
    $window.FormBorderStyle = 'None'
    $window.MinimumSize = [Drawing.Size]::Empty
    $window.StartPosition = 'Manual'
    $window.Location = [Drawing.Point]::new(-10000,-10000)
    $window.ShowInTaskbar = $false
    $window.Show()
    $button = (Field 'settings').GetValue($window)
    foreach ($size in @([Drawing.Size]::new(480,320),[Drawing.Size]::new(1002,602))) {
        $window.ClientSize = $size
        if ($button.Top -ne 0 -or $button.Right -ne $size.Width) { throw 'Corner tab inset from window edge' }
        if (!$button.Region.IsVisible($button.Width-1,0) -or $button.Region.IsVisible(1,$button.Height-2)) {
            throw 'Native button covers the horizon outside the curved edge'
        }
        $sky = $null
        foreach ($pitch in @(0,-80)) {
            $frame = [BenchFrame]::Parse("roll_deg:0`tpitch_deg:$pitch`tyaw_deg:0")
            (Field 'frame').SetValue($window,$frame)
            $button.Hide(); $without = Snapshot
            $button.Show(); $with = Snapshot
            try {
                $x = $button.Left+1; $y = $button.Bottom-2
                $pixel = $with.GetPixel($x,$y).ToArgb()
                if ($pixel -ne $without.GetPixel($x,$y).ToArgb()) { throw 'Rectangular artifact outside tab' }
                if ($null -ne $sky -and $sky -eq $pixel) { throw 'Horizon stopped repainting outside the curve' }
                $sky = $pixel
                if ($with.GetPixel($size.Width-1,1) -eq $without.GetPixel($size.Width-1,1)) {
                    throw 'Settings face did not reach corner'
                }
            } finally { $without.Dispose(); $with.Dispose() }
        }
    }
    $button.PerformClick()
    if (!$window.ContextMenuStrip.Visible) { throw 'Settings menu did not open' }
    $window.ContextMenuStrip.Close()
} finally { $window.Dispose() }
'Passed flush bounds, curved hit region, sky/ground pixel comparison and menu activation.'
