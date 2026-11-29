@echo off
setlocal
set "PYTHON=%~dp0..\build\_agent_host\mujoco_env\Scripts\python.exe"
if not exist "%PYTHON%" (
    echo MuJoCo environment is missing. Run Tools\start_arm_viewer.cmd once to set it up.
    pause
    exit /b 1
)
"%PYTHON%" -B "%~dp0Mujoco\inert_carry.py" --preview %*
if errorlevel 1 pause
