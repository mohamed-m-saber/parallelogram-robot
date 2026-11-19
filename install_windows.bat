@echo off
rem ArmX (robot arm) installer for Windows. Double-click it.
chcp 65001 >nul
cd /d "%~dp0"
set "PY="
for %%V in (3.13 3.12 3.11) do (
    if not defined PY (
        py -%%V -c "pass" >nul 2>&1 && set "PY=py -%%V"
    )
)
if not defined PY if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PY=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
if not defined PY (
    echo Downloading Python 3.12 from python.org...
    curl -fL -o "%TEMP%\python-robot-arm.exe" https://www.python.org/ftp/python/3.12.7/python-3.12.7-amd64.exe
    if errorlevel 1 ( echo Download failed - check the internet & pause & exit /b 1 )
    echo Installing Python...
    "%TEMP%\python-robot-arm.exe" /quiet InstallAllUsers=0 PrependPath=1 Include_launcher=1 Include_tcltk=1
    if errorlevel 1 ( echo Python install failed & pause & exit /b 1 )
    del "%TEMP%\python-robot-arm.exe"
    set "PY=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
)
if "%PY:~0,3%"=="py " goto launcher
"%PY%" install.py
goto end
:launcher
%PY% install.py
:end
pause
