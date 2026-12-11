param(
    [ValidateSet('Backup','Restore')][string]$Action = 'Backup',
    [Parameter(Mandatory=$true)][string]$FilePath
)
$ErrorActionPreference = 'Stop'
$agvPackages = Join-Path $env:USERPROFILE '.platformio\packages'
$agvOpenOcd = Join-Path $agvPackages 'tool-openocd\bin\openocd.exe'
$agvScripts = Join-Path $agvPackages 'tool-openocd\openocd\scripts'
$agvPython = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $agvOpenOcd)) { throw 'PlatformIO OpenOCD not found.' }
$agvFullPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($FilePath)
if ($agvFullPath -match '[{};\r\n]') { throw 'Use a path without braces, semicolons or newlines.' }
$agvStage = Join-Path ([System.IO.Path]::GetTempPath()) ('agv_params_' + [guid]::NewGuid().ToString('N') + '.bin')
if ($agvStage -match '[^\x00-\x7f]|[{};\r\n]') { throw 'Use a safe ASCII Windows TEMP path for OpenOCD.' }
$agvTclPath = $agvStage.Replace('\','/')
if ($Action -eq 'Backup') {
    if (Test-Path -LiteralPath $agvFullPath) { throw 'Backup already exists; choose a new filename.' }
    New-Item -ItemType Directory -Path ([System.IO.Path]::GetDirectoryName($agvFullPath)) -Force | Out-Null
    & $agvOpenOcd '-s' $agvScripts '-f' 'interface/stlink.cfg' '-f' 'target/stm32f1x.cfg' '-c' 'init' '-c' 'reset halt' '-c' "dump_image {$agvTclPath} 0x0800FC00 1024" '-c' 'reset run' '-c' 'shutdown'
    if ($LASTEXITCODE -ne 0) { throw 'Parameter backup failed; do not upload.' }
    Copy-Item -LiteralPath $agvStage -Destination $agvFullPath
    Remove-Item -LiteralPath $agvStage
    if ((Get-Item -LiteralPath $agvFullPath).Length -ne 1024) { throw 'Incomplete parameter backup.' }
    & $agvPython (Join-Path $PSScriptRoot 'params_page.py') $agvFullPath
    if ($LASTEXITCODE -ne 0) { throw 'Could not inspect parameter backup.' }
} else {
    & $agvPython (Join-Path $PSScriptRoot 'params_page.py') $agvFullPath '--require-valid'
    if ($LASTEXITCODE -ne 0) { throw 'Restore rejected: invalid backup.' }
    Copy-Item -LiteralPath $agvFullPath -Destination $agvStage
    & $agvOpenOcd '-s' $agvScripts '-f' 'interface/stlink.cfg' '-f' 'target/stm32f1x.cfg' '-c' 'init' '-c' 'reset halt' '-c' "flash write_image erase {$agvTclPath} 0x0800FC00 bin" '-c' "verify_image {$agvTclPath} 0x0800FC00 bin" '-c' 'reset run' '-c' 'shutdown'
    if ($LASTEXITCODE -ne 0) { throw 'Parameter restore failed; keep the vehicle stopped.' }
    Remove-Item -LiteralPath $agvStage
}
