param(
    [ValidateSet('Monitor','Run')][string]$Mode='Monitor',
    [string]$Port='COM7',
    [string]$OutDir=''
)
$ErrorActionPreference='Stop'
$agvPython=Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
if(-not (Test-Path -LiteralPath $agvPython)) {throw 'Install PlatformIO IDE first.'}
if(-not $OutDir) {$OutDir=Join-Path $PSScriptRoot ('logs\'+$Mode.ToLower())}
$agvTool=if($Mode -eq 'Monitor') {'tools\agv_monitor.py'} else {'tools\agv_line_run.py'}
$agvArgs=@('-X','utf8',(Join-Path $PSScriptRoot $agvTool),$Port,'--out-dir',$OutDir)
if($Mode -eq 'Run') {$agvArgs+=@('--profile','FULL')}
Push-Location -LiteralPath $PSScriptRoot
try {& $agvPython @agvArgs; exit $LASTEXITCODE} finally {Pop-Location}
