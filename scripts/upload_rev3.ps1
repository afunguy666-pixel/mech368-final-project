[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('CarMain','Remote')][string]$Board,
    [Parameter(Mandatory)][ValidatePattern('^COM[1-9][0-9]*$')][string]$Port,
    [string]$Cli = 'arduino-cli'
)
$ErrorActionPreference = 'Stop'
if ($Cli -eq 'arduino-cli' -and !(Get-Command $Cli -ErrorAction SilentlyContinue)) {
    foreach ($base in @("$env:USERPROFILE\AppData\Local\Programs", $env:ProgramFiles)) {
        foreach ($folder in @('Arduino IDE', 'arduino-ide')) {
            $candidate = Join-Path $base "$folder\resources\app\lib\backend\resources\arduino-cli.exe"
            if (Test-Path -LiteralPath $candidate -PathType Leaf) { $Cli = $candidate; break }
        }
        if ($Cli -ne 'arduino-cli') { break }
    }
}
$name = if ($Board -eq 'CarMain') { 'CarMain.ino.bin' } else { 'Remote.ino.bin' }
$image = Join-Path $PSScriptRoot $name
$entries = @(Get-Content -LiteralPath (Join-Path $PSScriptRoot 'SHA256SUMS') |
    Where-Object { $_ -match ('^[0-9a-f]{64}  ' + [regex]::Escape($name) + '$') })
if ($entries.Count -ne 1 -or (Get-FileHash -Algorithm SHA256 -LiteralPath $image).Hash -ne $entries[0].Substring(0,64)) {
    throw "Missing or mismatched checksum for $name. Extract a fresh complete artifact."
}
Write-Host "Uploading $name to $Port"
& $Cli upload --fqbn arduino:mbed_nano:nano33ble --port $Port --input-file $image
if ($LASTEXITCODE -ne 0) { throw "Arduino upload failed on $Port (exit $LASTEXITCODE)." }
