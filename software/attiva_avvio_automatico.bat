@echo off
setlocal
rem Mette un collegamento ad avvia_scanner.bat nella cartella Esecuzione automatica dell'utente.
set "SCANNER_BAT=%~dp0avvia_scanner.bat"
set "SCANNER_DIR=%~dp0."
set "PS=powershell"
where pwsh >nul 2>nul && set "PS=pwsh"
%PS% -NoProfile -Command "$ErrorActionPreference='Stop'; $f=Join-Path ([Environment]::GetFolderPath('Startup')) 'Scanner 3D.lnk'; $c=(New-Object -ComObject WScript.Shell).CreateShortcut($f); $c.TargetPath=$env:SCANNER_BAT; $c.WorkingDirectory=$env:SCANNER_DIR; $c.WindowStyle=7; $c.Save()"
if errorlevel 1 (echo Collegamento non creato.) else (echo Fatto: il programma dello scanner parte da solo, ridotto a icona, quando accedi a Windows.)
pause
