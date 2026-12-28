@echo off
rem Opens the test screen full screen (F11 leaves it). It shows the walking tests four at a time, and NUMA on the stairs in between.
cd /d "%~dp0"
set URL=http://localhost:8137/watch.html
.toolchain\Scripts\python.exe -c "import socket; socket.create_connection(('127.0.0.1', 8137), 1)" 2>nul && goto :open
echo Starting the simulator in its own window. Close that window to stop it.
start "NUMA simulator" /min cmd /c start-simulator.bat --no-browser
:wait
timeout /t 1 /nobreak >nul
.toolchain\Scripts\python.exe -c "import socket; socket.create_connection(('127.0.0.1', 8137), 1)" 2>nul || goto :wait
:open
set EDGE=%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe
if exist "%EDGE%" (
  start "" "%EDGE%" --app=%URL% --start-fullscreen --no-first-run --user-data-dir="%~dp0build\watch-window"
) else (
  start "" %URL%
)
