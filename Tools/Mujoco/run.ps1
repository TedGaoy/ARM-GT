param([string]$Replay, [switch]$Console)
$ErrorActionPreference = 'Stop'
$root = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$environment = Join-Path $root 'build/_agent_host/mujoco_env'
$python = Join-Path $environment 'Scripts/python.exe'
if (-not (Test-Path -LiteralPath $python)) {
    & python -m venv $environment
    if ($LASTEXITCODE -ne 0) { throw '无法建立可视化独立环境，请检查 Python。' }
}
$installed = $true
foreach ($module in @('mujoco', 'PySide6')) {
    & $python -c 'import importlib.util,sys; sys.exit(int(importlib.util.find_spec(sys.argv[1]) is None))' $module
    if ($LASTEXITCODE -ne 0) { $installed = $false }
}
if ($installed) {
    & $python -c 'import mujoco,PySide6,sys; sys.exit(int(tuple(map(int,mujoco.__version__.split(chr(46)))) != (3,11,0) or tuple(map(int,PySide6.__version__.split(chr(46)))) != (6,10,1)))'
    if ($LASTEXITCODE -ne 0) { $installed = $false }
}
if (-not $installed) {
    & $python -m pip install --disable-pip-version-check -r (Join-Path $PSScriptRoot 'requirements.txt')
    if ($LASTEXITCODE -ne 0) { throw '界面依赖安装失败。' }
}
$entry = Join-Path $PSScriptRoot 'app.py'
if ($Console) {
    if ($Replay) { & $python $entry --replay $Replay } else { & $python $entry }
    exit $LASTEXITCODE
}
$arguments = @('"' + $entry + '"')
$python = Join-Path $environment 'Scripts/pythonw.exe'
if ($Replay) {
    $quotedReplay = '"{0}"' -f [System.IO.Path]::GetFullPath($Replay)
    $arguments += '--replay'
    $arguments += $quotedReplay
}
$diagnostics = Join-Path $root 'build/_agent_artifacts/mujoco_viewer'
[void][System.IO.Directory]::CreateDirectory($diagnostics)
$stamp = [DateTime]::Now.ToString('yyyyMMdd_HHmmss_fff')
$stderr = Join-Path $diagnostics "desktop_${stamp}_stderr.log"
$stdout = Join-Path $diagnostics "desktop_${stamp}_stdout.log"
$process = Start-Process -FilePath $python -ArgumentList $arguments -WorkingDirectory $root -WindowStyle Normal -RedirectStandardError $stderr -RedirectStandardOutput $stdout -PassThru
Start-Sleep -Milliseconds 700
if ($process.HasExited) { throw "界面未能启动，错误记录：$stderr" }
Write-Host "示教与实物跟随界面已启动，进程 $($process.Id)。连接前不打开串口；实机回放按钮会执行已录轨迹。"
