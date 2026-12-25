@echo off
REM ============================================
REM  SmartCarcode serial log monitor (double-click)
REM  Shows ESP32 log output. Ctrl+C to stop.
REM  Change COM12 if port differs.
REM ============================================
"C:\Espressif\python_env\idf5.3_py3.12_env\Scripts\python.exe" D:\SmartCarcode\listen.py COM12
pause
