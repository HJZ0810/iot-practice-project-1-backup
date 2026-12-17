param(
    [string]$Python='D:\Espressif\tools\python_env\idf6.1_py3.11_env\Scripts\python.exe',
    [string]$Manager='D:\PRO\claw\linshi\server-manager\server.ps1',
    [switch]$CheckOnly
)
$ErrorActionPreference='Stop'
$job=[guid]::NewGuid().ToString('N')
$beacon=Join-Path ([IO.Path]::GetTempPath()) "g2-$job.json"
$bundle=Join-Path ([IO.Path]::GetTempPath()) "g2-$job.bin"
$remoteFile="/tmp/g2-$job.bin"
function Get-G2ServerBeacon {
    $line=& $Manager exec -Server server7 -Command 'cat /var/lib/trail-car-diag/ota/beacon.json'
    if($LASTEXITCODE){throw 'Parked car has not reported yet'}
    $b=($line -join '')|ConvertFrom-Json
    if($b.board -ne 'd40592482b14'){throw 'Board mismatch'}
    return $b
}
Push-Location (Split-Path $Manager)
try {
    & $Manager list 6>$null |Out-Null
    $before=Get-G2ServerBeacon
    $age=[DateTimeOffset]::UtcNow.ToUnixTimeSeconds()-[long]$before.seen
    Write-Host "Server7 G2 $($before.version) $($before.slot) beacon age $age seconds"
    if($CheckOnly){return}
    if([Math]::Abs($age) -gt 25){throw 'No recent idle beacon. No upload attempted.'}
    [IO.File]::WriteAllText($beacon,($before|ConvertTo-Json -Compress))
    $meta=& $Python (Join-Path $PSScriptRoot 'server_packet.py') $beacon $bundle
    if($LASTEXITCODE){throw 'Cannot package image'}
    $app=$meta|ConvertFrom-Json
    if((Get-FileHash -LiteralPath $bundle).Hash -ne $app.sha){throw 'Local package hash changed'}
    & $Manager upload -Server server7 -Local $bundle -Remote $remoteFile
    if($LASTEXITCODE){throw 'Package upload failed'}
    & $Manager exec -Server server7 -Command "set -e; python3 /opt/trail-car-diag/cloud_ota.py $remoteFile $($app.sha); unlink $remoteFile"
    if($LASTEXITCODE){throw 'Server staging failed'}
    Write-Host "Encrypted image staged $($app.version) bytes $($app.bytes). Waiting for confirmed boot."
    $end=(Get-Date).AddSeconds(225)
    while((Get-Date) -lt $end){
        Start-Sleep -Seconds 4
        try {$after=Get-G2ServerBeacon} catch { continue }
        if($after.elf -eq $app.elf -and $after.version -eq $app.version -and $after.slot -ne $before.slot -and $after.nonce -ne $before.nonce){
            Write-Host "PASS server OTA $($after.version) $($after.slot) ELF $($after.elf)"
            return
        }
    }
    throw 'Server OTA not confirmed. Verify the last beacon before retrying.'
} finally {
    Pop-Location
    foreach($f in @($beacon,$bundle)){
        if(Test-Path -LiteralPath $f){Remove-Item -LiteralPath $f -Force}
    }
}
