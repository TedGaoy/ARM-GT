$ErrorActionPreference = 'Stop'
$root = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$python = Join-Path $root 'build/_agent_host/mujoco_env/Scripts/python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw '请先运行 Tools/start_arm_viewer.cmd 建立运行环境。' }
$build = Join-Path $root 'build/_agent_host/mujoco_reference'
& cmake --fresh -S (Join-Path $root 'Tests/Mujoco') -B $build -G 'Visual Studio 17 2022' -A x64
if ($LASTEXITCODE -ne 0) { throw 'Host 配置失败。' }
& cmake --build $build --config Debug --clean-first
if ($LASTEXITCODE -ne 0) { throw 'Host 构建失败。' }
& $python -m unittest discover -s (Join-Path $root 'Tests/Mujoco') -v
if ($LASTEXITCODE -ne 0) { throw '可视化测试失败。' }
Write-Host 'PC 可视化测试通过；没有打开实物串口或更改固件。'
