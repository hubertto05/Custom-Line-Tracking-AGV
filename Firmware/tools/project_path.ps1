function Get-AgvPioProjectPath([string]$ProjectPath) {
    $agvResolved = (Resolve-Path -LiteralPath $ProjectPath).Path
    if ($agvResolved -notmatch '[^\x00-\x7f]') { return $agvResolved }
    # GCC ARM 7 cannot open non-ASCII SDK/project arguments on Windows.
    $agvAlias = Join-Path ([System.IO.Path]::GetTempPath()) ('agv_vref_' + [guid]::NewGuid().ToString('N'))
    if ($agvAlias -match '[^\x00-\x7f]') { throw 'Use an ASCII TEMP or extract firmware to an ASCII path.' }
    New-Item -ItemType Junction -Path $agvAlias -Value $agvResolved | Out-Null
    return $agvAlias
}
