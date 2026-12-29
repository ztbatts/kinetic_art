@echo off
rem Double-click to start the tilting sliding-mass simulator. Installs what it needs the first time.
cd /d "%~dp0"
python -c "import numpy, pygame" >nul 2>&1
if errorlevel 1 (
    echo First run: installing numpy and pygame...
    python -m pip install -r requirements.txt
    if errorlevel 1 goto failed
)
python tilt_app.py %*
if errorlevel 1 goto failed
exit /b 0

:failed
echo.
echo The simulator could not start. See the message above.
pause
exit /b 1
