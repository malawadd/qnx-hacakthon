@echo off
setlocal
if "%~1"=="" exit /b 2
set "PARK_OUT=%~f1"
if exist "%PARK_OUT%" exit /b 2
if not defined SDP_ROOT set "SDP_ROOT=%USERPROFILE%\qnx800"
call "%SDP_ROOT%\qnxsdp-env.bat" >nul
if errorlevel 1 exit /b 1
@echo off
mkdir "%PARK_OUT%" || exit /b 1
q++ -Vgcc_ntox86_64 -D_QNX_SOURCE -std=gnu++17 -O2 -ffp-contract=off "%~dp0native_park.cpp" -o "%PARK_OUT%\payload-stationary"
if errorlevel 1 exit /b 1
if not defined VCToolsInstallDir call "C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
@echo off
clang-cl /nologo /std:c++17 /O2 /EHsc /fp:strict /c "%~dp0native_park.cpp" /Fo"%PARK_OUT%\payload-stationary.obj"
if errorlevel 1 exit /b 1
link /nologo "%PARK_OUT%\payload-stationary.obj" /OUT:"%PARK_OUT%\payload-stationary.exe"
exit /b %errorlevel%
