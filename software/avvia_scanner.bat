@echo off
setlocal
title Scanner 3D
cd /d "%~dp0"
set "PY="
py -3 -c "import sys; sys.exit(sys.version_info < (3, 9))" >nul 2>nul && set "PY=py -3"
if not defined PY python -c "import sys; sys.exit(sys.version_info < (3, 9))" >nul 2>nul && set "PY=python"
if not defined PY (
  echo Python 3.9 o successivo non trovato.
  echo Scaricalo da https://www.python.org/downloads/
  echo e durante l'installazione spunta "Add python.exe to PATH".
  echo Poi riapri questo file.
  pause
  exit /b 2
)
%PY% scanner_pc.py %*
if errorlevel 1 pause
