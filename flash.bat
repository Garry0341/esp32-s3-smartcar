@echo off
REM ============================================
REM  SmartCarcode one-click flash (double-click)
REM  If port error: Device Manager > Ports (COM&LPT)
REM  then change PORT below.
REM ============================================
set PORT=COM12

cd /d D:\SmartCarcode
"C:\Espressif\python_env\idf5.3_py3.12_env\Scripts\python.exe" -m esptool --chip esp32s3 -p %PORT% -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 build\bootloader\bootloader.bin 0x8000 build\partition_table\partition-table.bin 0x10000 build\smartcar.bin

echo.
if %errorlevel%==0 (
  echo FLASH OK. Board restarted.
) else (
  echo FLASH FAILED. Common causes:
  echo   1. Board not connected / USB cable loose
  echo   2. Port busy (close serial monitor etc.)
  echo   3. Wrong port (change PORT=COMxx above)
)
pause
