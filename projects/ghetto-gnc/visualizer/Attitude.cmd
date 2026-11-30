@echo off
setlocal
pushd "%~dp0"
set "ATTITUDE_PORT=%~1"
powershell.exe -NoProfile -STA -Command "$ErrorActionPreference='Stop'; Add-Type -Path './Attitude.cs' -ReferencedAssemblies System,System.Drawing,System.Numerics,System.Windows.Forms; [AttitudeWindow]::Run($env:ATTITUDE_PORT)"
if errorlevel 1 pause
popd
