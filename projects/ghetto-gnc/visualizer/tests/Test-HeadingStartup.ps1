param([string]$Capture, [string]$RenderDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms
$ref = [AttitudeReference]::new()
function Rotation($degrees, $quality) {
    $half = (90-$degrees)*[Math]::PI/360
    [string]::Format([Globalization.CultureInfo]::InvariantCulture,'0,{0},0,0,{1:F6},{2:F6}',$quality,[Math]::Sin($half),[Math]::Cos($half))
}
function Packet($us,$yaw,$mag,$quality,$session='first') {
    $game = Rotation $yaw 3
    $absolute = if ($null -ne $mag) { Rotation $mag $quality }
    [BenchFrame]::Parse("I2|$us|$game|$absolute|0,$quality,13,6,-40|||||session:$session")
}
function Expect($f,$mode,$value,$age=0) {
    $state=''; $seconds=0
    $result=$ref.RibbonHeading($f,$age,[ref]$state,[ref]$seconds)
    if ($state -ne $mode -or ($null -eq $result) -ne ($null -eq $value) -or
        ($null -ne $result -and [Math]::Abs($result-$value) -gt .03)) {
        throw "Expected $mode $value, got $state $result"
    }
    return $seconds
}
function SaveView($name,$f) {
    if (!$RenderDirectory) { return }
    $image=[Drawing.Bitmap]::new(480,320)
    $g=[Drawing.Graphics]::FromImage($image)
    try {
        [PanelInstrument]::Draw($g,$image.Size,$ref.Apply($f),'REPLAY','Live','',$ref,'',$f,0,[FlightCues]::new(),[ReadoutMeans]::new())
        $image.Save((Join-Path $RenderDirectory "heading-$name.png"))
    } finally { $g.Dispose(); $image.Dispose() }
}
$f=Packet 1000000 134 $null 0
$null=Expect $f 'Set Level and Front' $null
$ref.SetLevel($f); $ref.BeginFront($f)
$null=$ref.ObserveFront([BenchFrame]::Parse("roll_deg:0`tpitch_deg:20`tyaw_deg:0"))
$null=$ref.ObserveFront($f)
$ref.LostSignal(); $ref.OnSample($f)
$null=Expect $f REL 0
$f=Packet 1040000 149 272 0; $ref.OnSample($f)
$null=Expect $f REL 15; SaveView relative $f
$f=Packet 1080000 149 357 1; $ref.OnSample($f)
$null=Expect $f 'MAG EST' 357; SaveView estimate $f
foreach ($i in 0..20) {
    $f=Packet (1120000+$i*40000) 149 359 2
    $ref.OnSample($f)
    if ($i -lt 20) { $null=Expect $f 'MAG EST' 359 }
}
$null=Expect $f MAG 359; SaveView magnetic $f
foreach ($i in 1..32) {
    $f=Packet (1920000+$i*40000) 157 $null 0; $ref.OnSample($f)
}
if ((Expect $f GYRO 7) -ne 1) { throw 'Incorrect age of last magnetic reference' }
SaveView gyro $f
$null=Expect $f 'Waiting for sensor' $null 200
foreach ($i in 1..20) {
    $f=Packet (3200000+$i*40000) 157 8 3; $ref.OnSample($f)
    $null=Expect $f GYRO 7
}
$f=Packet 4040000 157 8 3; $ref.OnSample($f); $null=Expect $f MAG 8
foreach ($i in 1..250) {
    $f=Packet (4040000+$i*40000) 157 $null 0; $ref.OnSample($f)
}
$null=Expect $f REL 23
$ref.LostSignal()
$f=Packet 1000000 175 $null 0 'second'; $ref.OnSample($f)
$null=Expect $f REL 0
$unreliable=[BenchFrame]::Parse('I2|1040000|0,0,0,0,0,1||0,0,13,6,-40|||||session:second')
$ref.OnSample($unreliable)
$null=Expect $unreliable 'Waiting for sensor' $null
if ($Capture) {
    $ref.LostSignal(); $count=0; $locked=0
    foreach ($line in (Get-Content -LiteralPath $Capture)) {
        $f=[BenchFrame]::Parse($line); $ref.OnSample($f)
        $state=''; $seconds=0
        $h=$ref.RibbonHeading($f,0,[ref]$state,[ref]$seconds)
        if ($null -eq $h) { throw "Blank heading on replay at frame $count" }
        if ($state -eq 'MAG') { $locked++ }
        $count++
    }
    if ($locked -eq 0) { throw 'Replay never acquired magnetic heading' }
    "Replay: $count numeric headings, $locked confirmed magnetic."
}
'Passed startup, source labels, yaw following, north wrap, reacquisition, expiry and reset.'
