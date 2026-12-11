param(
    [ValidateSet('Monitor','Line100','Full')][string]$Mode = 'Line100',
    [string]$Port = 'COM10',
    [string]$OutDir = ''
)
$ErrorActionPreference = 'Stop'
$agvPython = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $agvPython)) {
    throw "PlatformIO Python not found: $agvPython"
}
if (-not $OutDir) { $OutDir = Join-Path $PSScriptRoot ('logs\' + $Mode.ToLowerInvariant()) }
$agvTool = if ($Mode -eq 'Monitor') { 'agv_monitor.py' } else { 'agv_line_run.py' }
$agvArgs = @('-X','utf8',(Join-Path $PSScriptRoot ('tools\' + $agvTool)),$Port,'--out-dir',$OutDir)
if ($Mode -eq 'Line100') { $agvArgs += @('--profile','LINE','--hz','100') }
if ($Mode -eq 'Full') { $agvArgs += @('--profile','FULL','--hz','20') }
& $agvPython @agvArgs
exit $LASTEXITCODE
