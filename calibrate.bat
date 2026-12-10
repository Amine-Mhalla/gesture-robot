@echo off
cd /d "%~dp0pc"
call .venv\Scripts\activate.bat
python calibrate.py %*
pause
