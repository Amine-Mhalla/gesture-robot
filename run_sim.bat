@echo off
cd /d "%~dp0pc"
call .venv\Scripts\activate.bat
python main.py --sim %*
pause
