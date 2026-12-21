@echo off
cd /d "%~dp0"
set "PY=D:\billy\project\Mech-Center_python\pythonw.exe"
if not exist "%PY%" (
  echo Missing %PY%
  pause
  exit /b 1
)
"%PY%" "%~dp0tool\gen_machine_urdf.py" --pick-folder
