@echo off
setlocal EnableDelayedExpansion
set "ROOT=%~dp0"
set "ROOT=%ROOT:~0,-1%"
set "PY=D:\billy\project\Mech-Center_python\python.exe"
cd /d "%ROOT%"

if not exist "%PY%" (
    echo Python not found: %PY%
    pause
    exit /b 1
)
if not exist "%ROOT%\page_server.py" (
    echo page_server.py not found
    pause
    exit /b 1
)

call :http_up
if !errorlevel! equ 0 goto open_browser

echo Starting server...
start "MotionCompare" /D "%ROOT%" cmd /k ""%PY%" page_server.py"

set /a n=0
:wait_loop
ping 127.0.0.1 -n 2 >nul
call :http_up
if !errorlevel! equ 0 goto open_browser
set /a n+=1
if !n! GEQ 25 goto fail
goto wait_loop

:open_browser
start "" "http://127.0.0.1:8765/"
echo URL: http://127.0.0.1:8765/
echo Keep the MotionCompare window open.
pause
exit /b 0

:fail
echo Server failed. Check MotionCompare window. Port 8765 busy?
pause
exit /b 1

:http_up
powershell -NoProfile -Command "try { (Invoke-WebRequest -UseBasicParsing -Uri 'http://127.0.0.1:8765/' -TimeoutSec 3).StatusCode | Out-Null; exit 0 } catch { exit 1 }"
exit /b !errorlevel!