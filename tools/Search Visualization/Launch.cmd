@echo off
setlocal
cd /d "%~dp0"
if not exist build\runner.exe (
  call build.cmd
  if errorlevel 1 goto failed
)
node server.cjs --open
if not errorlevel 1 exit /b
:failed
pause

