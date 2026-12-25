@echo off
REM ============================================
REM  SmartCarcode one-click build (double-click)
REM  First build takes 5-10 min, then incremental is fast
REM ============================================
cd /d D:\SmartCarcode
"C:\Espressif\python_env\idf5.3_py3.12_env\Scripts\python.exe" D:\SmartCarcode\build_all.py
echo.
echo Build done. Check output above: "ninja: no work to do" or exit code 0 = OK.
pause
