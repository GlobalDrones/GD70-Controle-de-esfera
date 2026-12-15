@echo off
title Bancada Virtual — Esfera GD70
cd /d "%~dp0.."

if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" simulador_bancada\server.py %*
) else (
    python simulador_bancada\server.py %*
)
pause
