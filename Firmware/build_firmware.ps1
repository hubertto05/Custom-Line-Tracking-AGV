$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'tools\project_path.ps1')
$agvBuildProject = Get-AgvPioProjectPath $PSScriptRoot
$agvPio = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\platformio.exe'
& $agvPio run --project-dir $agvBuildProject -e bluepill_f103c8
if ($LASTEXITCODE -ne 0) { throw 'Build failed; no hardware was accessed.' }
