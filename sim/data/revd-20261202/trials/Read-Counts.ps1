param([string]$Port = 'COM9', [switch]$Status)
$ErrorActionPreference = 'Stop'
$p = [IO.Ports.SerialPort]::new($Port, 115200)
$p.DtrEnable = $true
$p.ReadTimeout = 2000
$p.WriteTimeout = 500
try {
    $p.Open()
    Start-Sleep -Milliseconds 250
    $p.DiscardInBuffer()
    $query = if ($Status) { 'status' } else { 'counts' }
    $p.WriteLine($query)
    $answer = $p.ReadLine().Trim()
    if ($answer -notlike "# $query *") { throw "Unexpected response: $answer" }
    $answer
} finally { $p.Dispose() }
