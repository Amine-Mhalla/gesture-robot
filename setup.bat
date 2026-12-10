@echo off
REM One-time install. Needs Python 3.12 (MediaPipe does not support 3.13/3.14 with the hands solution).
cd /d "%~dp0pc"
py -3.12 -m venv .venv || (echo Python 3.12 not found - install it from python.org & pause & exit /b 1)
call .venv\Scripts\activate.bat
python -m pip install --upgrade pip
pip install -r requirements.txt
echo.
echo Setup finished. Now run  run_sim.bat  (no robot)  or  run_robot.bat  (real robot).
pause
