param([string]$Capture)
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Pose($angle) {
    $n = $angle.ToString([Globalization.CultureInfo]::InvariantCulture)
    [BenchFrame]::Parse("roll_deg:$n`tpitch_deg:$n`tyaw_deg:$n")
}
$filter = [ReadoutHistory]::new()
foreach ($i in 0..50) {
    $time = $i*40
    $noise = if ($i%2) { .14 } else { -.14 }
    $filter.Add($time,(Pose $noise),(1+$noise*.5),0)
    if ($i -gt 12) {
        $v=$filter.At($time)
        if ($v.Roll -ne 0 -or $v.Pitch -ne 0 -or $v.Yaw -ne 0 -or $v.Load -ne 1) {
            throw 'Stationary noise still changes displayed tenths'
        }
    }
}
$filter.Add(2040,(Pose 20),1.5,0)
$filter.Add(2080,(Pose 20),1.5,0)
$step=$filter.At(2080)
if ($step.Roll -lt 18 -or $step.Pitch -lt 18 -or $step.Yaw -lt 18 -or $step.Load -lt 1.45) { throw 'Step lag exceeded two samples' }
"25 Hz synthetic step after two reports: $($step.Roll) deg of 20 deg, $($step.Load) g of 1.5 g."
# A repeated source report in a later serial frame must not advance that filter.
$filter.Clear()
$filter.Add(10,(Pose 0),1,0,1000000,1004000)
$filter.Add(50,(Pose 8),1.5,0,1040000,1044000)
$before=$filter.At(50)
$filter.Add(90,(Pose 8),1.5,40,1040000,1044000)
$after=$filter.At(90)
if ($before.Roll -ne $after.Roll -or $before.Load -ne $after.Load) { throw 'Repeated sample advanced filter' }
if ($Capture) {
    $filter.Clear()
    $rawChanges=0; $filteredChanges=0; $previousRaw=$null; $previousFiltered=$null; $count=0
    foreach ($line in (Get-Content -LiteralPath $Capture)) {
        $f=[BenchFrame]::Parse($line)
        $ms=[long][Math]::Floor($f.TimeUs/1000)
        $load=$f.Acceleration.Z/9.80665
        $filter.Add($ms,$f,$load,$f.AccelerationAge,$f.PoseUs,$f.AccelUs)
        $v=$filter.At($ms)
        $raw=@($f.Roll,$f.Pitch,$f.Yaw,$load)
        $digits=@($v.Roll,$v.Pitch,$v.Yaw,$v.Load)
        for ($axis=0; $axis -lt 4; $axis++) {
            $raw[$axis]=[Math]::Round($raw[$axis],1,[MidpointRounding]::AwayFromZero)
            if ($null -eq $digits[$axis]) { throw 'Blank readout on fresh replay' }
            if ($count -gt 0) {
                if ($raw[$axis] -ne $previousRaw[$axis]) { $rawChanges++ }
                if ($digits[$axis] -ne $previousFiltered[$axis]) { $filteredChanges++ }
            }
        }
        $previousRaw=$raw; $previousFiltered=$digits; $count++
    }
    "Replay: $count frames, combined displayed-tenth changes from $rawChanges raw to $filteredChanges filtered."
}
