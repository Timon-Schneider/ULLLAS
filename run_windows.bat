@echo off
set BIN=%~dp0build\ulllas.exe
set DEVICE=Voicemeeter Virtual ASIO

::echo Starting ULLLAS receiver (port 9001)...
::start "ULLLAS Receiver" cmd /c ""%BIN%" recv --device "%DEVICE%" --port 9001 --jitter 2 --buffer 256 --drift-comp && pause"

echo Starting ULLLAS receiver (port 9001)...
start "ULLLAS Receiver" cmd /c ""%BIN%" recv --device "%DEVICE%" --port 9001 --jitter 2 --buffer 256 --drift-comp && pause"

timeout /t 2 /nobreak > nul

echo Starting ULLLAS sender (port 9000)...
start "ULLLAS Sender"   cmd /c ""%BIN%" send --device "%DEVICE%" --buffer 256 && pause"

echo Both windows launched.
