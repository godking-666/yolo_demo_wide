@echo off
setlocal
rem Fallback if the GUI flow does not start from Compile. Close the PDS GUI first.
rem Runs compile -> synthesize -> map -> place/route -> timing (no bitstream). Log: wide_build_console.log
set "PDS_SHELL=E:\pds\pango\PDS_2025.2-ads\bin\pds_shell.exe"
set "PANGO_LICENSE_FILE=C:\pango\PDS_2022.2-SP6.4\license\new_pds_00e04cf107df.lic"
if not exist "%PDS_SHELL%" ( echo pds_shell.exe not found & pause & exit /b 1 )
if exist "%~dp0yolo_demo_wide.pds.lock" ( echo Close PDS first. & pause & exit /b 1 )
cd /d "%~dp0"
echo Started %date% %time%. Do not close this window.
"%PDS_SHELL%" -project "%~dp0yolo_demo_wide.pds" -run report_timing > "%~dp0wide_build_console.log" 2>&1
echo Finished %date% %time%, exit code %errorlevel%.
pause
endlocal
