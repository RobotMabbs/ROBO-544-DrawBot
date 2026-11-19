@echo off
cd /d "%~dp0"
py -3.12 -m venv .venv
if errorlevel 1 (echo Python 3.12 not available, install Python 3.12 first. & pause & exit /b 1)
.venv\Scripts\python.exe -m pip install -r requirements-windows.txt
if errorlevel 1 (echo Package installation failed. & pause & exit /b 1)
.venv\Scripts\python.exe app.py
if errorlevel 1 pause
