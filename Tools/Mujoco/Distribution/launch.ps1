param([string]$Replay, [switch]$Console)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$python = Join-Path $root 'Runtime/python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Runtime/python.exe is missing. Extract the entire ZIP first.' }
$env:PYTHONNOUSERSITE = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
$env:QT_PLUGIN_PATH = Join-Path $root 'Runtime/Lib/site-packages/PySide6/plugins'
$env:QT_QPA_PLATFORM_PLUGIN_PATH = Join-Path $env:QT_PLUGIN_PATH 'platforms'
$env:QT_QPA_PLATFORM = 'windows'
$entry = Join-Path $root 'Tools/Mujoco/app.py'
if ($Console) {
    if ($Replay) { & $python $entry --replay $Replay } else { & $python $entry }
    exit $LASTEXITCODE
}
$python = Join-Path $root 'Runtime/pythonw.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Runtime/pythonw.exe is missing. Extract the entire ZIP first.' }
$logDir = Join-Path $root 'Logs/Setup'
[void][IO.Directory]::CreateDirectory($logDir)
$stamp = [DateTime]::Now.ToString('yyyyMMdd_HHmmss_fff')
$arguments = @('"' + $entry + '"')
if ($Replay) { $arguments += @('--replay', '"' + [IO.Path]::GetFullPath($Replay) + '"') }
$stderr = Join-Path $logDir "launch_${stamp}_stderr.log"
$stdout = Join-Path $logDir "launch_${stamp}_stdout.log"
# This is the interactive application. pythonw avoids a console; SW_HIDE
# would also hide Qt's first window on machines without a parent console.
$process = Start-Process -FilePath $python -ArgumentList $arguments -WorkingDirectory $root -WindowStyle Normal -RedirectStandardError $stderr -RedirectStandardOutput $stdout -PassThru
Start-Sleep -Milliseconds 900
if ($process.HasExited) { throw "Viewer exited early. See $stderr" }
Write-Host "Viewer started (PID $($process.Id)). Logs: $logDir"
