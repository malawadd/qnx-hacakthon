@echo off
setlocal
if "%~2"=="" (
  echo Usage: build-qnx.cmd FETCHED_INPUT_DIRECTORY NEW_BUILD_DIRECTORY
  exit /b 2
)
set "RESEARCH_INPUT=%~f1"
set "RESEARCH_BUILD=%~f2"
set "RESEARCH_ROOT=%~dp0"
if not exist "%RESEARCH_INPUT%\quadprog\solve.QP.c" exit /b 2
if exist "%RESEARCH_BUILD%" exit /b 2
if not defined SDP_ROOT set "SDP_ROOT=%USERPROFILE%\qnx800"
call "%SDP_ROOT%\qnxsdp-env.bat" >nul
if errorlevel 1 exit /b 1
mkdir "%RESEARCH_BUILD%" || exit /b 1
for %%F in (linear-algebra solve.QP) do (
  qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%RESEARCH_INPUT%\quadprog\%%F.c" -o "%RESEARCH_BUILD%\%%F.o"
  if errorlevel 1 exit /b 1
)
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -Dhypot=qnx_rotation_norm -c "%RESEARCH_INPUT%\quadprog\qr-update.c" -o "%RESEARCH_BUILD%\qr.o"
if errorlevel 1 exit /b 1
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%RESEARCH_INPUT%\portable-norm.c" -o "%RESEARCH_BUILD%\norm.o"
if errorlevel 1 exit /b 1
for %%F in (orbit_control adaptive_control) do (
  copy /y "%RESEARCH_ROOT%native\%%F.cpp" "%RESEARCH_BUILD%\orbit_control.cpp" >nul
  if errorlevel 1 exit /b 1
  q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -DROUTE_SOCKET -DORBIT_PARAMETRIC -std=gnu++17 -O2 -ffp-contract=off -I"%RESEARCH_ROOT%model" -I"%RESEARCH_ROOT%native" "%RESEARCH_BUILD%\orbit_control.cpp" "%RESEARCH_BUILD%\linear-algebra.o" "%RESEARCH_BUILD%\qr.o" "%RESEARCH_BUILD%\solve.QP.o" "%RESEARCH_BUILD%\norm.o" -lsocket -o "%RESEARCH_BUILD%\%%F"
  if errorlevel 1 exit /b 1
)
q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -DROUTE_SOCKET -DORBIT_PARAMETRIC -std=gnu++17 -O2 -ffp-contract=off -I"%RESEARCH_ROOT%model" -I"%RESEARCH_ROOT%native\reserve" -I"%RESEARCH_ROOT%native" "%RESEARCH_ROOT%native\reserve\orbit_control.cpp" "%RESEARCH_BUILD%\linear-algebra.o" "%RESEARCH_BUILD%\qr.o" "%RESEARCH_BUILD%\solve.QP.o" "%RESEARCH_BUILD%\norm.o" -lsocket -o "%RESEARCH_BUILD%\reserve_control"
if errorlevel 1 exit /b 1
for %%F in (guard handoff) do (
  q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -DROUTE_SOCKET -DORBIT_PARAMETRIC -std=gnu++17 -O2 -ffp-contract=off -I"%RESEARCH_ROOT%model" -I"%RESEARCH_ROOT%native\%%F" -I"%RESEARCH_ROOT%native" "%RESEARCH_ROOT%native\%%F\orbit_control.cpp" "%RESEARCH_BUILD%\linear-algebra.o" "%RESEARCH_BUILD%\qr.o" "%RESEARCH_BUILD%\solve.QP.o" "%RESEARCH_BUILD%\norm.o" -lsocket -o "%RESEARCH_BUILD%\%%F_control"
  if errorlevel 1 exit /b 1
)
