@echo off
rem Starts the board tester web page (tools\web.py). Double-click, then open the address it prints from a browser
rem on another computer of the local network. Close this window (or Ctrl+C) to stop it.
rem
rem Settings below can be overridden in start-web.local.bat (same folder, not in git), e.g.:
rem   set HOST=192.168.1.20
rem   set ELF=C:\path\to\firmware.elf

set PYTHON=%~dp0.venv\Scripts\python.exe
set ELF=%~dp0.pio\build\boardtest_f103\firmware.elf
rem CSV: results file; empty = default of tools\board_test.py (C:/Dev/notes/board-tests.csv)
set CSV=
rem HOST: this PC's address on the local network (ipconfig). 127.0.0.1 = this PC only.
set HOST=127.0.0.1
set PORT=8080

if exist "%~dp0start-web.local.bat" call "%~dp0start-web.local.bat"
set CSV_ARG=
if defined CSV set CSV_ARG=--csv "%CSV%"

"%PYTHON%" "%~dp0tools\web.py" --elf "%ELF%" %CSV_ARG% --host %HOST% --port %PORT% %*
pause
