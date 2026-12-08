@echo off
setlocal
set "FLIGHTSIM_BASH=C:\msys64\usr\bin\bash.exe"
if not exist "%FLIGHTSIM_BASH%" (
    echo This workspace build requires MSYS2 at C:\msys64.
    exit /b 1
)
"%FLIGHTSIM_BASH%" --noprofile --norc "%~dp0..\..\work\ndless-win\build-flight.sh" "%~dp0."
exit /b %ERRORLEVEL%
