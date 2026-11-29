@echo off
setlocal
if "%~2"=="" (
  echo Usage: build-qnx.cmd FETCHED_INPUT_DIRECTORY NEW_BUILD_DIRECTORY
  exit /b 2
)
set "TRAVEL_INPUT=%~f1"
set "TRAVEL_BUILD=%~f2"
set "TRAVEL_ROOT=%~dp0"
if not exist "%TRAVEL_INPUT%\quadprog\solve.QP.c" exit /b 2
if exist "%TRAVEL_BUILD%" exit /b 2
if not defined SDP_ROOT set "SDP_ROOT=%USERPROFILE%\qnx800"
call "%SDP_ROOT%\qnxsdp-env.bat" >nul
if errorlevel 1 exit /b 1
mkdir "%TRAVEL_BUILD%" || exit /b 1
for %%F in (linear-algebra solve.QP) do (
  qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%TRAVEL_INPUT%\quadprog\%%F.c" -o "%TRAVEL_BUILD%\%%F.o"
  if errorlevel 1 exit /b 1
)
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -Dhypot=qnx_rotation_norm -c "%TRAVEL_INPUT%\quadprog\qr-update.c" -o "%TRAVEL_BUILD%\qr.o"
if errorlevel 1 exit /b 1
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%TRAVEL_INPUT%\portable-norm.c" -o "%TRAVEL_BUILD%\norm.o"
if errorlevel 1 exit /b 1
q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -DROUTE_SOCKET -DORBIT_PARAMETRIC -std=gnu++17 -O2 -ffp-contract=off -I"%TRAVEL_ROOT%." -I"%TRAVEL_ROOT%.." "%TRAVEL_ROOT%..\orbit_control.cpp" "%TRAVEL_BUILD%\linear-algebra.o" "%TRAVEL_BUILD%\qr.o" "%TRAVEL_BUILD%\solve.QP.o" "%TRAVEL_BUILD%\norm.o" -lsocket -o "%TRAVEL_BUILD%\travel_control"
exit /b %errorlevel%
