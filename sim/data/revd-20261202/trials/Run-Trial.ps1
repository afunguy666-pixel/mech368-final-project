param(
    [Parameter(Mandatory)] [string] $Name,
    [Parameter(Mandatory)] [string] $Command,
    [string] $Gains = '20 150 0',
    [double] $LeftCpr = (8327.0/3.0),
    [ValidateSet(-1,1)] [int] $LeftYawSign = 1,
    [string] $Port = 'COM9'
)
$ErrorActionPreference = 'Stop'
if ($Name -notmatch '^[a-zA-Z0-9_-]+$' -or ($Command -ne 'still' -and $Command -notmatch '^(run|ramp|straight|turn|pivot) [-.0-9]+ [-.0-9]+ [-.0-9]+$')) {
    throw 'Use a short file label and one supported test command.'
}
$p = [IO.Ports.SerialPort]::new($Port, 115200)
$p.DtrEnable = $true
$p.NewLine = [char]10
$p.ReadTimeout = 250
$p.WriteTimeout = 500
$p.ReadBufferSize = 65536
$rows = [Collections.Generic.List[string]]::new()
$stem = Join-Path $PSScriptRoot ($Name + '-' + (Get-Date -Format 'HHmmssfff'))
$culture = [Globalization.CultureInfo]::InvariantCulture
function Wait-Reply([string]$Pattern) {
    $timer = [Diagnostics.Stopwatch]::StartNew()
    while ($timer.ElapsedMilliseconds -lt 3500) {
        try { $line = $p.ReadLine().Trim() } catch [TimeoutException] { continue }
        if ($line -match $Pattern) { return $line }
        if ($line -like '# refused*') { throw $line }
    }
    throw "No response matching $Pattern"
}
try {
    $p.Open()
    Start-Sleep -Milliseconds 300
    $p.DiscardInBuffer()
    $p.WriteLine('h')
    $identity = Wait-Reply '^# DualWheelBench v1'
    $p.WriteLine("pid $Gains")
    $null = Wait-Reply '^# pid set'
    $p.WriteLine('cpr ' + $LeftCpr.ToString($culture))
    $null = Wait-Reply '^# cpr set'
    if ($Command -like 'turn *') {
        $p.WriteLine("axis $LeftYawSign")
        $null = Wait-Reply '^# axis set'
    }
    $p.WriteLine($Command)
    $null = Wait-Reply '^# accepted'
    $timer = [Diagnostics.Stopwatch]::StartNew()
    $status = 'timeout'
    while ($timer.ElapsedMilliseconds -lt 16000) {
        try { $line = $p.ReadLine().Trim() } catch [TimeoutException] { continue }
        if ($line -match '^ms,targetL,' -or $line -match '^\d+,') { $rows.Add($line) }
        elseif ($line -like '# end *') { $status = $line; break }
    }
    [IO.File]::WriteAllLines("$stem.csv", $rows)
    $record = [ordered]@{ name=$Name; command=$Command; leftGains=$Gains; rightGains='25 150 0'; leftCpr=$LeftCpr; leftYawSign=$LeftYawSign; identity=$identity; status=$status; csv=[IO.Path]::GetFileName("$stem.csv") }
    $record | ConvertTo-Json -Compress | Add-Content -LiteralPath (Join-Path $PSScriptRoot 'trials.jsonl') -Encoding utf8
    if ($status -notlike '# end complete*' -or $rows.Count -lt 10) { throw "$status; samples=$($rows.Count-1); $stem.csv" }
    $data = @($rows | ConvertFrom-Csv)
    if ($Command -eq 'still') { Write-Output "$status stationary yaw=$($data[-1].yaw_deg)"; return }
    $active = @($data | Where-Object { [double]$_.targetL -ne 0 -or [double]$_.targetR -ne 0 })
    if (!$active.Count) { throw 'No logged drive samples' }
    $duration = ([int]$active[-1].ms - [int]$active[0].ms)
    $metrics = [ordered]@{name=$Name; command=$Command; ms=$duration; samples=$active.Count; stop=$status; yaw=[double]$data[-1].yaw_deg}
    $lastMs = 0
    $leftRad = 0.0
    $rightRad = 0.0
    foreach ($sample in $data) {
        $dt = ([int]$sample.ms - $lastMs) / 1000.0
        $leftRad += [double]$sample.omegaL * $dt
        $rightRad += [double]$sample.omegaR * $dt
        $lastMs = [int]$sample.ms
    }
    $metrics['leftRad'] = [Math]::Round($leftRad,3)
    $metrics['rightRad'] = [Math]::Round($rightRad,3)
    $metrics['differentialRad'] = [Math]::Round(($rightRad-$leftRad)/2.0,3)
    foreach ($side in 'L','R') {
        $req = [double]$active[0].("target$side")
        if ($Command -like 'ramp *') { $req = [double]$active[-1].("target$side") }
        if ($Command -match '^(turn|pivot|straight) ') { continue }
        if ($req -eq 0) { continue }
        $signed = @($active | ForEach-Object { [double]$_.("omega$side") * [Math]::Sign($req) })
        $tail = @($active | Where-Object { [int]$_.ms -gt [int]$active[-1].ms-500 })
        $peak = ($signed | Measure-Object -Maximum).Maximum
        $metrics["peak$side"] = [Math]::Round($peak,3)
        $metrics["overshootPct$side"] = [Math]::Round([Math]::Max(0.0,([double]$peak/[Math]::Abs($req))-1.0)*100,2)
        $metrics["tail$side"] = [Math]::Round(($tail | Measure-Object -Property "omega$side" -Average).Average,3)
        $settled = $null
        for ($i=$active.Count-1; $i -ge 0; $i--) {
            if ([Math]::Abs($signed[$i]-[Math]::Abs($req)) -gt 0.05*[Math]::Abs($req)) { break }
            $settled = [int]$active[$i].ms - [int]$active[0].ms
        }
        if ($Command -like 'run *') { $metrics["settledMs$side"] = $settled }
    }
    $metrics | ConvertTo-Json -Compress | Tee-Object -FilePath (Join-Path $PSScriptRoot 'metrics.jsonl') -Append
} finally {
    if ($p.IsOpen) { try { $p.WriteLine('stop') } catch {} }
    $p.Dispose()
}
