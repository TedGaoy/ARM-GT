@echo off
setlocal
set "PYTHON=%~dp0..\build\_agent_host\mujoco_env\Scripts\python.exe"
if not exist "%PYTHON%" (
    echo MuJoCo environment is missing. Run Tools\start_arm_viewer.cmd to set it up.
    pause
    exit /b 1
)
if "%~1"=="" (
    "%PYTHON%" -B "%~dp0Mujoco\rm_assembly.py" --preview --gap-mm 0
) else (
    "%PYTHON%" -B "%~dp0Mujoco\rm_assembly.py" --preview %*
)
if errorlevel 1 pause
