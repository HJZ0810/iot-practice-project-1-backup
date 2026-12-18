param(
    [string]$IdfPath = $env:IDF_PATH,
    [string]$StagePath = (Join-Path $env:LOCALAPPDATA 'CodexIoT\g2-offline-s3')
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$stage = [IO.Path]::GetFullPath($StagePath)
if ($stage -match '[^\x00-\x7F]' -or $stage -eq $project) {
    throw 'Choose a separate ASCII-only folder via -StagePath.'
}

if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    if (-not $IdfPath -and (Test-Path -LiteralPath "D:\Espressif\v6.1.1\esp-idf")) {
        $IdfPath = 'D:\Espressif\v6.1.1\esp-idf'
        if (-not $env:IDF_TOOLS_PATH -and (Test-Path -LiteralPath 'D:\Espressif\tools')) {
            $env:IDF_TOOLS_PATH = 'D:\Espressif\tools'
        }
    }
    if (-not $IdfPath) { throw 'Use ESP-IDF PowerShell or supply -IdfPath.' }
    $idfExport = Join-Path $IdfPath 'export.ps1'
    if (-not (Test-Path -LiteralPath $idfExport)) {
        throw 'Open the ESP-IDF PowerShell or provide -IdfPath.'
    }
    . $idfExport
}

$mainStage = Join-Path $stage 'main'
$build = Join-Path $stage 'build'
New-Item -ItemType Directory -Force -Path $mainStage | Out-Null
New-Item -ItemType Directory -Force -Path "$stage/web","$stage/tools" | Out-Null
Copy-Item -LiteralPath "$project/web/dashboard.html" -Destination "$stage/web/dashboard.html" -Force
Copy-Item -LiteralPath "$project/tools/pack.py" -Destination "$stage/tools/pack.py" -Force
foreach ($projectFile in @('CMakeLists.txt', 'sdkconfig.defaults', 'partitions.csv')) {
    Copy-Item -LiteralPath (Join-Path $project $projectFile) -Destination (Join-Path $stage $projectFile) -Force
}
Get-ChildItem -LiteralPath (Join-Path $project 'main') -File | ForEach-Object {
    $target = Join-Path $mainStage $_.Name
    if (!(Test-Path -LiteralPath $target) -or
        (Get-FileHash -LiteralPath $target).Hash -ne (Get-FileHash -LiteralPath $_.FullName).Hash) {
        Copy-Item -LiteralPath $_.FullName -Destination $target -Force
        # Changes saved during a build may predate the stale object.
        [IO.File]::SetLastWriteTimeUtc($target, [DateTime]::UtcNow)
    }
}

$env:IDF_TARGET = 'esp32s3'
$configHash = (Get-FileHash -LiteralPath (Join-Path $stage 'sdkconfig.defaults')).Hash.Substring(0, 12)
$configPath = (Join-Path $stage "sdkconfig-$configHash").Replace('\', '/')
idf.py -C $stage -B $build "-DSDKCONFIG=$configPath" reconfigure build
if ($LASTEXITCODE -ne 0) { throw "ESP-IDF build failed ($LASTEXITCODE)." }

# Source copies preserve old mtimes when switching releases in one stage.
# Refuse a stale SDK build before publishing any flash artifacts.
$sourceVersion = [regex]::Match((Get-Content -Raw -LiteralPath (Join-Path $project 'CMakeLists.txt')), 'set\(PROJECT_VER\s+"([^"]+)"').Groups[1].Value
$appBytes = [IO.File]::ReadAllBytes((Join-Path $build 'g2_offline.bin'))
$appVersion = [Text.Encoding]::ASCII.GetString($appBytes,48,32).Split([char]0)[0]
if (!$sourceVersion -or $appVersion -cne $sourceVersion) { throw "Built $appVersion, expected $sourceVersion" }

$firmware = Join-Path $project 'firmware' 
$relativeOutputs = @('g2_offline.bin', 'ota_data_initial.bin', 'bootloader\bootloader.bin', 'partition_table\partition-table.bin', 'flash_args')
foreach ($relative in $relativeOutputs) {
    $dest = Join-Path $firmware $relative
    New-Item -ItemType Directory -Path (Split-Path $dest) -Force | Out-Null
    Copy-Item -LiteralPath (Join-Path $build $relative) -Destination $dest -Force
}
python (Join-Path $project 'tools/package.py')
if ($LASTEXITCODE -ne 0) {throw 'Cannot verify firmware'}
Write-Host "Build: $build" 
Write-Host "Flash files: $firmware"
Write-Host 'The build did not open a serial port or flash a device.'
