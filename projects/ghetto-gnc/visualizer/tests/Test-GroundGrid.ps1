param([string]$RenderDirectory)
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms

function Frame($yaw, $roll=0, $pitch=0, $extra='') {
    [BenchFrame]::Parse("roll_deg:$roll`tpitch_deg:$pitch`tyaw_deg:$yaw`t$extra")
}
$reference = [AttitudeReference]::new()
$rest = Frame 0
$reference.SetLevel($rest)
$reference.BeginFront($rest)
$null = $reference.ObserveFront((Frame 0 0 20))
$null = $reference.ObserveFront($rest)
function Render($raw) {
    if (!$raw) { throw 'Invalid render sample' }
    $bitmap = [Drawing.Bitmap]::new(480,320)
    $g = [Drawing.Graphics]::FromImage($bitmap)
    try {
        [PanelInstrument]::Draw($g,$bitmap.Size,$reference.Apply($raw),'BENCH','Live','',$reference,'',$raw,0,
            [FlightCues]::new(),[ReadoutMeans]::new())
    } finally { $g.Dispose() }
    $bitmap
}
function GroundPixels($raw) {
    $bitmap = Render $raw
    try {
        # Foreground patch between the tapes, below the pitch ladder and above the footer.
        $crop = $bitmap.Clone([Drawing.Rectangle]::new(110,211,260,55),$bitmap.PixelFormat)
        try {
            $stream = [IO.MemoryStream]::new()
            try {
                $crop.Save($stream,[Drawing.Imaging.ImageFormat]::Png)
                [Convert]::ToBase64String($stream.ToArray())
            } finally { $stream.Dispose() }
        } finally { $crop.Dispose() }
    } finally { $bitmap.Dispose() }
}

$north = GroundPixels $rest
foreach ($angle in @(16,90,180)) {
    if ($north -eq (GroundPixels (Frame $angle))) { throw "Ground did not turn at $angle degrees on bench" }
}
if ((GroundPixels (Frame -180)) -ne (GroundPixels (Frame 180))) { throw 'Grid discontinuity across signed yaw wrap' }
$fix = "gps_state:ok`tgps_lat:43`tgps_lon:-79`tgps_age_ms:0`tgps_gs_kt:105`tgps_trk_deg:93"
$bank = GroundPixels (Frame 30 22 5)
if ($bank -ne (GroundPixels (Frame 30 22 5 $fix))) { throw 'Ground yaw changed with GPS track' }
if ($bank -eq (GroundPixels (Frame 42 22 5 $fix))) { throw 'Yaw motion lost in a moving banked turn' }
# The production SPI stream has separate game and magnetic quaternions. Hold the
# magnetic solution fixed and yaw the game pose, as can happen near bench magnets.
$spi = 'I2|1000000|0,3,0,0,0,1|0,3,0,0,0,1|0,2,13,6,-40|||||session:test'
$rotated = $spi.Replace('1000000|0,3,0,0,0,1','1000000|0,3,0,0,-0.130526,0.991445')
if ((GroundPixels ([BenchFrame]::Parse($spi))) -eq (GroundPixels ([BenchFrame]::Parse($rotated)))) {
    throw 'SPI ground ignored rotation of the game pose'
}

# Follow one ground intersection through level yaw. A right turn carries it left.
foreach ($heading in @(-12,-1,0,1,12)) {
    $bitmap = Render (Frame $heading)
    try {
        $angle = $heading*[Math]::PI/180
        $focal = 273/58*180/[Math]::PI
        $depth = .28*[Math]::Sin($angle) + 2.79*[Math]::Cos($angle)
        $x = [int](240 + $focal*(.28*[Math]::Cos($angle)-2.79*[Math]::Sin($angle))/$depth)
        $y = [int](142.5 + $focal/$depth)
        $background = $bitmap.GetPixel($x+6,$y+5).B
        $peak = 0
        foreach ($dx in -1..1) { foreach ($dy in -1..1) {
            $peak = [Math]::Max($peak,[int]$bitmap.GetPixel($x+$dx,$y+$dy).B)
        } }
        if ($peak -lt $background+7) { throw "Ground intersection missing at ($x,$y) for heading $heading" }
    } finally { $bitmap.Dispose() }
}
if ($RenderDirectory) {
    $compass = "imu_mode:spi`trv_quality:3`trv_age_ms:0`tmag_quality:3`tmag_age_ms:0`tmx_ut:15`tmy_ut:4`tmz_ut:-42"
    foreach ($angle in -36..36) {
        $bitmap = Render (Frame $angle 0 0 $compass)
        try { $bitmap.Save((Join-Path $RenderDirectory ('yaw-{0:D3}.png' -f ($angle+36)))) }
        finally { $bitmap.Dispose() }
    }
}
'Passed stationary yaw, projected turn direction, north wrap and moving banked turns with independent GPS track.'
