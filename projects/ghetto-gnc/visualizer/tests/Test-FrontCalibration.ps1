# Run with Windows PowerShell, the same runtime as Attitude.cmd.
$ErrorActionPreference = 'Stop'
Add-Type -Path (Join-Path $PSScriptRoot '../Attitude.cs') -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms

function Sample([double]$roll, [double]$pitch, [double]$yaw = 0) {
    $line = [string]::Format([Globalization.CultureInfo]::InvariantCulture,
        "roll_deg:{0}`tpitch_deg:{1}`tyaw_deg:{2}", $roll, $pitch, $yaw)
    [BenchFrame]::Parse($line)
}
function Near($actual, $expected) {
    if ([Math]::Abs($actual - $expected) -gt 0.01) { throw "Expected $expected, got $actual" }
}
function StepIs($reference, $step) {
    if ($reference.Step.ToString() -ne $step) { throw "Expected $step, got $($reference.Step)" }
}

$level = Sample 0 0 179
$reference = [AttitudeReference]::new()
# Deliberately reuse a calibrated reference so each edge replaces the previous one.
foreach ($edge in @(@(0,1), @(-1,0), @(0,-1), @(1,0))) {
    $r,$p = $edge
    $reference.BeginFront($level)
    $null = $reference.ObserveFront((Sample (14.9*$r) (14.9*$p) -179))
    StepIs $reference Raise
    $null = $reference.ObserveFront((Sample (15*$r) (15*$p) -179))
    StepIs $reference Lower
    if ($reference.ObserveFront((Sample (8*$r) (8*$p)))) { throw 'Committed before lowering' }
    if (!$reference.ObserveFront($level)) { throw 'Did not commit on return' }
    $up = $reference.Apply((Sample (20*$r) (20*$p) -179))
    Near $up.Pitch 20
    Near $up.Roll 0
    # The perpendicular edge must now bank instead of pitching.
    $bank = $reference.Apply((Sample (12*$p) (-12*$r)))
    Near $bank.Roll 12
    Near $bank.Pitch 0
    Near ($reference.Apply($level)).Yaw 0
    Near ($reference.Apply((Sample 0 0 -179))).Yaw 2
}
$reference.BeginFront($level)
$null = $reference.ObserveFront((Sample 22 22))
StepIs $reference Raise
if (!$reference.Diagonal) { throw 'Missing diagonal feedback' }
$null = $reference.ObserveFront((Sample 0 19))
$reference.CancelFront()
if ($reference.ObserveFront($level)) { throw 'Committed canceled selection' }
Near ($reference.Apply((Sample 20 0))).Pitch 20
$reference.BeginFront($level)
$null = $reference.ObserveFront((Sample 0 18))
$reference.LostSignal()
StepIs $reference Idle
Near ($reference.Apply((Sample 20 0))).Pitch 20
$reference.Clear()
$trim = Sample 6 -4 53
$reference.SetLevel($trim)
$reference.BeginFront($trim)
$null = $reference.ObserveFront((Sample 6 16 53))
if (!$reference.ObserveFront($trim)) { throw 'Trimmed front calibration failed' }
$up = $reference.Apply((Sample 6 16 53))
Near $up.Pitch 20
Near $up.Roll 0
'Passed four edge mappings, bank signs, threshold, descent, diagonal, yaw wrap, cancellation, signal loss, and level trim.'
