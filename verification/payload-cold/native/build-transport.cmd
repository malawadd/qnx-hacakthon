@echo off
setlocal
if "%~1"=="" exit /b 2
if exist "%~f1" exit /b 2
if not defined SDP_ROOT set "SDP_ROOT=%USERPROFILE%\qnx800"
call "%SDP_ROOT%\qnxsdp-env.bat" >nul
if errorlevel 1 exit /b 1
@echo off
qcc -Vgcc_ntox86_64 -D_QNX_SOURCE -std=c11 -O2 "%~dp0tcp_stdio_bridge.c" -lsocket -o "%~f1"
exit /b %errorlevel%
