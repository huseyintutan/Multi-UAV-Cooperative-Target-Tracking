cd /d "%~dp0"
python tools\windows_setup.py
if errorlevel 1 exit /b 1
pause
