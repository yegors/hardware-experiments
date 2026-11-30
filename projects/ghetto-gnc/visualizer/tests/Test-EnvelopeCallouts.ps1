$ErrorActionPreference='Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
function Check($ok,$label) { if (!$ok) { throw $label } }
function Pose($pitch) { [BenchFrame]::Parse("roll_deg:0`tpitch_deg:$pitch`tyaw_deg:0") }
$shown=[Collections.Generic.List[string]]::new()
$panel=[PanelCallouts]::new()
$ground=[GroundProximity]::new()
function Observe($preview) {
    $previous=$panel.Text
    $panel.Update($ground,$preview)
    if ($panel.Text -and $panel.Text -ne $previous) { $shown.Add($panel.Text) }
}
foreach ($pitch in @(17,-22)) {
    $sim=[FlightPreview]::new(0,[AircraftProfile]::DA40NG,5000)
    $states=@{}; $sank=$false
    foreach ($i in 1..1100) {
        $now=$i*50
        $sim.Update($now,(Pose ($pitch*[Math]::Min(1.0,$i/400.0))))
        $name=$sim.Alert.ToString()
        if (!$states.ContainsKey($name)) { $states[$name]=[AirReading]::Fresh($sim.Air.Ias,0) }
        $sank=$sank -or ($name -eq 'Stall' -and $sim.Air.PressureAltitude.TrendFpm -lt -300)
        Observe $sim
    }
    if ($pitch -gt 0) {
        Check ($sank -and $states.ContainsKey('ApproachingStall')) 'Sustained nose-high did not warn, stall and sink'
        Check ($shown.Contains('STALL') -and $shown.Contains('APPROACHING STALL')) 'Missing stall banners'
    } else {
        Check ($states.CautionSpeed -gt 130 -and $states.CautionSpeed -lt 131) 'Incorrect VNO transition'
        Check ($states.Overspeed -ge 172 -and $states.Overspeed -lt 173) 'Incorrect VNE transition'
        Check ($shown.Contains('VNE') -and $shown.Contains('CAUTION SPEED')) 'Missing speed banners'
    }
    $panel.Clear()
}
$recovery=[FlightPreview]::new(0,[AircraftProfile]::DA40NG,5000)
foreach ($i in 1..510) { $recovery.Update(50*$i,(Pose (17*[Math]::Min(1.0,$i/400.0)))) }
Check ($recovery.Alert -eq 'Stall') 'Recovery fixture did not stall'
foreach ($i in 511..710) { $recovery.Update(50*$i,(Pose -8)) }
Check ($recovery.Alert -ne 'Stall' -and [AirReading]::Fresh($recovery.Air.Ias,0) -gt 72) 'Unloading did not restore airspeed'

function Reading($h,$closure,$vs=-1500) {
    $trend=if ($null -ne $closure) {"`tagl_closure_fpm:$closure"} else {''}
    [BenchFrame]::Parse("roll_deg:0`tpitch_deg:0`tyaw_deg:0`tagl_state:ok`tagl_ft:$h`tagl_age_ms:0`tpa_state:ok`tpa_ft:3450`tpa_age_ms:0`tpa_vs_fpm:$vs$trend")
}
$shown.Clear()
foreach ($i in 0..280) {
    $r=Reading (540-$i*1.8) 1080
    $ground.Update($i*100,$r.Agl,$r.PressureAltitude,0)
    Observe $null
}
foreach ($word in @('SINK RATE','TERRAIN','PULL UP')) { Check ($shown.Contains($word)) "Missing $word" }
$ground.Update(30000,$r.Agl,$r.PressureAltitude,750)
Observe $null
Check (!$panel.Text -and !$panel.Warning -and !$ground.Alert -and !$ground.HeightCall) 'Stale laser retained alert'
$shown.Clear(); $panel.Clear()
foreach ($i in 0..1065) {
    $r=Reading (540-$i*.5) $null -300
    $ground.Update($i*100,$r.Agl,$r.PressureAltitude,0)
    Observe $null
}
foreach ($h in @(500,200,100,50,40,30,20,10)) {
    Check (@($shown | Where-Object { $_ -eq "$h" }).Count -eq 1) "Missing or repeated $h ft call"
}
Check (!$shown.Contains('PULL UP')) 'Routine descent triggered pull-up'
$ground.Clear()
foreach ($i in 0..20) {
    $r=Reading (130-$i*2) $null 0
    $ground.Update(100*$i,$r.Agl,$r.PressureAltitude,0)
}
Check ($ground.Alert -eq 'PULL UP') 'Missing terrain closure derived from successive AGL samples during level barometric flight'
'Passed stall, recovery, VNO/VNE, terrain escalation, height banners, derived closure and stale laser checks.'
