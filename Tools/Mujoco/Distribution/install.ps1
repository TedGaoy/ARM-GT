param([switch]$NoLaunch, [switch]$NoShortcut)
$ErrorActionPreference = 'Stop'
try {
    if (-not [Environment]::Is64BitOperatingSystem) { throw 'Windows x64 is required.' }
    $root = $PSScriptRoot
    $python = Join-Path $root 'Runtime/python.exe'
    if (-not (Test-Path -LiteralPath $python)) { throw 'Extract the entire ZIP before running INSTALL.cmd.' }
    $env:PYTHONNOUSERSITE = '1'
    $env:PYTHONDONTWRITEBYTECODE = '1'
    $env:QT_PLUGIN_PATH = Join-Path $root 'Runtime/Lib/site-packages/PySide6/plugins'
    $env:QT_QPA_PLATFORM_PLUGIN_PATH = Join-Path $env:QT_PLUGIN_PATH 'platforms'
    $env:QT_QPA_PLATFORM = 'windows'
    Write-Host '[1/3] Checking files, runtime, model, decoder and graphics. No COM port will be opened.'
    & $python (Join-Path $root 'doctor.py') --verify --render
    if ($LASTEXITCODE -ne 0) { throw 'Self-check failed. Read Logs/Setup/self_check.json and the render logs.' }
    Write-Host '[2/3] Configuring the current-user shortcut.'
    if (-not $NoShortcut) {
        $desktop = [Environment]::GetFolderPath('Desktop')
        $shell = New-Object -ComObject WScript.Shell
        $shortcut = $shell.CreateShortcut((Join-Path $desktop 'Arm Viewer.lnk'))
        $shortcut.TargetPath = Join-Path $root 'START.cmd'
        $shortcut.WorkingDirectory = $root
        $shortcut.Description = 'Read-only six-axis robot arm viewer'
        $shortcut.Save()
    }
    Write-Host '[3/3] Ready. Start again with START.cmd. No system Python or MuJoCo installation is needed.'
    if (-not $NoLaunch) { & (Join-Path $root 'launch.ps1') }
} catch {
    Write-Host $_ -ForegroundColor Red
    exit 1
}
