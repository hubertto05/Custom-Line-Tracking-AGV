param([switch]$Build)
$ErrorActionPreference = 'Stop'
$agvPio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\platformio.exe'
if (-not (Test-Path -LiteralPath $agvPio)) { throw 'PlatformIO executable not found.' }
$agvTag = Get-Date -Format 'yyyyMMdd_HHmmss_ffff'
$agvBackups = Join-Path $PSScriptRoot 'backups'
New-Item -ItemType Directory -Path $agvBackups -Force | Out-Null
Start-Transcript -LiteralPath (Join-Path $agvBackups "flash_$agvTag.log") -NoClobber | Out-Null
try {
. (Join-Path $PSScriptRoot 'tools\project_path.ps1')
$agvPioProject = Get-AgvPioProjectPath $PSScriptRoot
$agvBuildDir = Join-Path $PSScriptRoot '.pio\build\bluepill_f103c8'
if ($Build) {
    & $agvPio run --project-dir $agvPioProject -e bluepill_f103c8
    if ($LASTEXITCODE -ne 0) { throw 'Build failed; nothing was uploaded.' }
} else {
    $agvManifest = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'prebuilt\manifest.json') -Raw | ConvertFrom-Json
    $agvElf = Join-Path $PSScriptRoot 'prebuilt\firmware.elf'
    $agvHash = (Get-FileHash -LiteralPath $agvElf -Algorithm SHA256).Hash.ToLowerInvariant()
    if ($agvHash -ne $agvManifest.elf_sha256) { throw 'Prebuilt ELF hash mismatch; nothing was uploaded.' }
    New-Item -ItemType Directory -Path $agvBuildDir -Force | Out-Null
    Copy-Item -LiteralPath $agvElf -Destination (Join-Path $agvBuildDir 'firmware.elf') -Force
}
$agvBefore = Join-Path $agvBackups "params_before_$agvTag.bin"
$agvAfter = Join-Path $agvBackups "params_after_$agvTag.bin"
Write-Host 'Keep motor power off or wheels securely raised; logic and ST-Link must remain powered.'
& (Join-Path $PSScriptRoot 'tools\flash_params.ps1') -Action Backup -FilePath $agvBefore
# Standard page-based OpenOCD programming; the linker reserves the parameter page.
& $agvPio run --project-dir $agvPioProject -e bluepill_f103c8 -t nobuild -t upload
if ($LASTEXITCODE -ne 0) { throw "Upload failed. Parameter backup: $agvBefore" }
& (Join-Path $PSScriptRoot 'tools\flash_params.ps1') -Action Backup -FilePath $agvAfter
$agvBeforeHash = (Get-FileHash -LiteralPath $agvBefore -Algorithm SHA256).Hash
$agvAfterHash = (Get-FileHash -LiteralPath $agvAfter -Algorithm SHA256).Hash
if ($agvBeforeHash -ne $agvAfterHash) { throw "Parameter page changed. Keep stopped; restore backup before SAVE: $agvBefore" }
Write-Host "Parameter page unchanged: $agvBeforeHash"
Write-Host "Before: $agvBefore"
Write-Host "After: $agvAfter"
Write-Host 'Upload verified; parameter page is byte-identical. Check UART and sensors before SAVE.'
} finally { Stop-Transcript | Out-Null }
