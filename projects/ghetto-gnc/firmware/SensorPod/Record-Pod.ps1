param(
    [Parameter(Mandatory)][string]$Port,
    [string]$OutputPath = ("pod-{0:yyyyMMdd-HHmmss}.csv" -f (Get-Date)),
    [ValidateRange(1, 86400)][int]$Samples = 60
)
$ErrorActionPreference = 'Stop'
$serial = [IO.Ports.SerialPort]::new($Port, 115200)
$serial.ReadTimeout = 5000
$header = 'cycle_ms,laser_status,slant_range_m,bmp_status,pressure_hpa,temp_c'
try {
    $serial.Open()
    $path = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputPath)
    $file = [IO.File]::Open($path, [IO.FileMode]::CreateNew)
    try {
        $writer = [IO.StreamWriter]::new($file)
        $writer.AutoFlush = $true
        $writer.WriteLine($header)
        $sinceRow = [Diagnostics.Stopwatch]::StartNew()
        for ($count = 0; $count -lt $Samples;) {
            if ($sinceRow.Elapsed.TotalSeconds -gt 10) { throw "No pod CSV rows on $Port." }
            try { $line = $serial.ReadLine().Trim() }
            catch [TimeoutException] { continue }
            if ($line -notmatch '^\d+,(ok|timeout|bad_frame|no_return),[\d.]*,(ok|missing_or_invalid),[\d.]*,[-\d.]*$') { continue }
            $writer.WriteLine($line)
            $count++
            $sinceRow.Restart()
        }
        Write-Output "Saved $count samples to $path"
    } finally {
        if ($writer) { $writer.Dispose() }
        $file.Dispose()
    }
} finally { $serial.Dispose() }
