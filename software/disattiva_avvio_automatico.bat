@echo off
setlocal
rem Toglie solo il collegamento creato da attiva_avvio_automatico.bat.
set "PS=powershell"
where pwsh >nul 2>nul && set "PS=pwsh"
%PS% -NoProfile -Command "$ErrorActionPreference='Stop'; $f=Join-Path ([Environment]::GetFolderPath('Startup')) 'Scanner 3D.lnk'; if (Test-Path -LiteralPath $f) { Remove-Item -LiteralPath $f }"
if errorlevel 1 (echo Collegamento non tolto.) else (echo Fatto: il programma dello scanner non parte piu' da solo.)
pause
