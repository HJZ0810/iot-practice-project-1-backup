param(
    [string]$CarIp,
    [string]$Python = 'D:\Espressif\tools\python_env\idf6.1_py3.11_env\Scripts\python.exe'
)
$ErrorActionPreference = 'Stop'
if (-not $CarIp) {
    $matchesForCar = @(Get-NetNeighbor -AddressFamily IPv4 |
        Where-Object { $_.LinkLayerAddress -eq 'D4-05-92-48-2B-14' -and $_.State -notin @('Unreachable','Incomplete') } |
        Select-Object -ExpandProperty IPAddress -Unique)
    if ($matchesForCar.Count -ne 1) {
        throw 'Provide the current car IP with -CarIp. No unique cached address for this board.'
    }
    $CarIp = $matchesForCar[0]
}
& $Python (Join-Path $PSScriptRoot 'push_ota.py') $CarIp
if ($LASTEXITCODE) {throw 'OTA not confirmed. Check car IP, firmware version and power.'}
