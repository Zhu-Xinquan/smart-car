@echo off
setlocal
cd /d "%~dp0"
set "VIEWER_PY="
set "VIEWER_PY_ARGS="

where py >nul 2>nul
if not errorlevel 1 (
    py -3 -c "import tkinter" >nul 2>nul
    if not errorlevel 1 (
        set "VIEWER_PY=py"
        set "VIEWER_PY_ARGS=-3"
        goto run
    )
)

where python >nul 2>nul
if not errorlevel 1 (
    python -c "import tkinter" >nul 2>nul
    if not errorlevel 1 (
        set "VIEWER_PY=python"
        goto run
    )
)

set "VIEWER_PY=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if exist "%VIEWER_PY%" goto run

echo No Python 3 installation with Tkinter was found.
echo Install Python 3 with Tcl/Tk, then run this file again.
pause
exit /b 1

:run
if "%~1"=="--install" (
    "%VIEWER_PY%" %VIEWER_PY_ARGS% -m pip install -r "%~dp0requirements.txt"
    if errorlevel 1 (
        echo Dependency installation failed. Check the error above.
        pause
        exit /b 1
    )
    echo Serial dependency installed. Run start_viewer.bat to open the viewer.
    exit /b 0
)
"%VIEWER_PY%" %VIEWER_PY_ARGS% -B "%~dp0viewer.py" %*
set "VIEWER_RESULT=%errorlevel%"
if not "%VIEWER_RESULT%"=="0" pause
exit /b %VIEWER_RESULT%
