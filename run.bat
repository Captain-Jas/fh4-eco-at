@echo off
chcp 65001 >nul
cd /d "%~dp0"
title FH4 ECO AT 1.0.0

if not exist fh4-autobox.exe (
    echo.
    echo   [!] fh4-autobox.exe not found in this folder.
    echo       Make sure you extracted the whole archive, not just the .bat files.
    echo.
    pause
    exit /b 1
)

echo.
echo ==========================================================
echo   FH4 ECO AT 1.0.0   -   auto gearbox co-pilot
echo ==========================================================
echo.
echo   Before you start, in game:
echo.
echo     1^)  Settings - Controls - Transmission  =  MANUAL
echo         ^(NOT "Manual with clutch"^)
echo.
echo     2^)  Settings - HUD and Gameplay - Data Out  =  ON
echo         IP 127.0.0.1    Port 5300    Format  Dash
echo.
echo     3^)  Keep the FH4 window focused. Keys are only sent
echo         while FH4 is the foreground window.
echo.
echo   First drive of a brand new car behaves differently!
echo   Read section 1 of README.md before you judge it.
echo.
echo   Close this window or press Ctrl+C to stop.
echo ==========================================================
echo.

fh4-autobox.exe autobox.ini

echo.
echo [program exited]
pause
