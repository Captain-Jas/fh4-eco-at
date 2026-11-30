@echo off
chcp 65001 >nul
cd /d "%~dp0"
title FH4 ECO AT - telemetry recorder (gearbox ACTIVE)

echo.
echo ==========================================================
echo   FH4 ECO AT  -  telemetry recorder
echo ==========================================================
echo.
echo   This records 60 seconds of raw telemetry WHILE the
echo   gearbox is active, so a maintainer can replay your
echo   drive offline and see exactly which rule fired.
echo.
echo   1. In game: Transmission = MANUAL
echo      Data Out = ON / 127.0.0.1:5300 / Dash
echo      Keep the FH4 window focused.
echo.
echo   2. Get in the car and drive. Recording starts on the
echo      first telemetry packet and runs for 60 seconds.
echo.
echo   3. Please include these situations:
echo        - gentle acceleration (light throttle)
echo        - full throttle pull through several gears
echo        - a long lift-off / coasting stretch
echo        - a hard brake to a stop
echo        - a sudden kickdown while cruising
echo.
echo   4. It stops by itself after 60 s.
echo.
echo   The gearbox IS active during recording - drive normally.
echo ==========================================================
echo.

if not exist fh4-autobox.exe (
    echo   [!] fh4-autobox.exe not found in this folder.
    pause
    exit /b 1
)

if exist drive_active.bin del /q drive_active.bin

fh4-autobox.exe autobox.ini --record drive_active.bin --record-secs 60

echo.
echo ==========================================================
echo   Done.
echo ==========================================================
echo.
if exist drive_active.bin (
    for %%A in (drive_active.bin) do echo   file : %%~fA
    for %%A in (drive_active.bin) do echo   size : %%~zA bytes
    echo.
    echo   Send this file together with a short description of
    echo   the car and what felt wrong.
) else (
    echo   [!] drive_active.bin was not created.
    echo       Did the game actually send telemetry? Check Data Out.
)
echo.
pause
