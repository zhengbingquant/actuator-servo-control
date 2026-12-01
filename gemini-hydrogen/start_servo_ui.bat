@echo off
cd /d "%~dp0"
python app.py --host 127.0.0.1 --port 5050 --open
pause
