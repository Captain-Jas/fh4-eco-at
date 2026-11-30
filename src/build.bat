@echo off
setlocal
cd /d "%~dp0"

set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
    echo [x] vswhere.exe not found. Is Visual Studio / Build Tools installed?
    exit /b 1
)

set "VSPATH="
for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -property installationPath`) do set "VSPATH=%%i"
if not defined VSPATH (
    echo [x] No Visual Studio installation found.
    exit /b 1
)

call "%VSPATH%\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
if errorlevel 1 (
    echo [x] vcvars64.bat failed. Install "Desktop development with C++".
    exit /b 1
)

echo [i] compiler: & where cl
cl /nologo /std:c++17 /O2 /MT /EHsc /W3 /utf-8 autobox.cpp /Fe:fh4-autobox.exe /link ws2_32.lib
if errorlevel 1 (
    echo [x] build failed
    exit /b 1
)

echo.
echo [ok] fh4-autobox.exe built.
