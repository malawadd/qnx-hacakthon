@echo off
setlocal
set "SQUARE_INPUT=%~f1"
set "SQUARE_OUT=%~f2"
set "SQUARE_ROOT=%~dp0"
if not exist "%SQUARE_INPUT%\quadprog\solve.QP.c" exit /b 2
if exist "%SQUARE_OUT%" exit /b 2
if not defined SDP_ROOT set "SDP_ROOT=%USERPROFILE%\qnx800"
call "%SDP_ROOT%\qnxsdp-env.bat" >nul
if errorlevel 1 exit /b 1
mkdir "%SQUARE_OUT%" || exit /b 1
for %%F in (linear-algebra solve.QP) do (
  qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%SQUARE_INPUT%\quadprog\%%F.c" -o "%SQUARE_OUT%\%%F.o"
  if errorlevel 1 exit /b 1
)
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -Dhypot=qnx_rotation_norm -c "%SQUARE_INPUT%\quadprog\qr-update.c" -o "%SQUARE_OUT%\qr.o"
if errorlevel 1 exit /b 1
qcc -Vgcc_ntox86_64 -std=c99 -O2 -ffp-contract=off -c "%SQUARE_INPUT%\portable-norm.c" -o "%SQUARE_OUT%\norm.o"
if errorlevel 1 exit /b 1
for %%P in (adaptive-static matched-reserve) do (
  mkdir "%SQUARE_OUT%\%%P" || exit /b 1
  q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -DROUTE_SOCKET -DORBIT_PARAMETRIC -std=gnu++17 -O2 -ffp-contract=off -I"%SQUARE_ROOT%native\%%P" "%SQUARE_ROOT%native\%%P\orbit_control.cpp" "%SQUARE_OUT%\linear-algebra.o" "%SQUARE_OUT%\qr.o" "%SQUARE_OUT%\solve.QP.o" "%SQUARE_OUT%\norm.o" -lsocket -o "%SQUARE_OUT%\%%P\orbit-control-tcp"
  if errorlevel 1 exit /b 1
)
