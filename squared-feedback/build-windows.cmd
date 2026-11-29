@echo off
setlocal
set "SQUARE_INPUT=%~f1"
set "SQUARE_OUT=%~f2"
set "SQUARE_ROOT=%~dp0"
if not exist "%SQUARE_INPUT%\quadprog\solve.QP.c" exit /b 2
if exist "%SQUARE_OUT%" exit /b 2
if not defined SQUARE_VCVARS64 set "SQUARE_VCVARS64=C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
call "%SQUARE_VCVARS64%" >nul
if errorlevel 1 exit /b 1
mkdir "%SQUARE_OUT%" || exit /b 1
for %%F in (linear-algebra solve.QP) do (
  clang-cl /nologo /TC /O2 /fp:strict /c "%SQUARE_INPUT%\quadprog\%%F.c" /Fo"%SQUARE_OUT%\%%F.obj"
  if errorlevel 1 exit /b 1
)
clang-cl /nologo /TC /O2 /fp:strict /Dhypot=qnx_rotation_norm /c "%SQUARE_INPUT%\quadprog\qr-update.c" /Fo"%SQUARE_OUT%\qr.obj"
if errorlevel 1 exit /b 1
clang-cl /nologo /TC /O2 /fp:strict /c "%SQUARE_INPUT%\portable-norm.c" /Fo"%SQUARE_OUT%\norm.obj"
if errorlevel 1 exit /b 1
for %%P in (direct-offset adaptive-static matched-reserve) do (
  mkdir "%SQUARE_OUT%\%%P" || exit /b 1
  clang-cl /nologo /std:c++17 /O2 /EHsc /fp:strict -DORBIT_PARAMETRIC /I"%SQUARE_ROOT%native\%%P" /c "%SQUARE_ROOT%native\%%P\orbit_control.cpp" /Fo"%SQUARE_OUT%\%%P\orbit-control.obj"
  if errorlevel 1 exit /b 1
  link /nologo "%SQUARE_OUT%\%%P\orbit-control.obj" "%SQUARE_OUT%\linear-algebra.obj" "%SQUARE_OUT%\qr.obj" "%SQUARE_OUT%\solve.QP.obj" "%SQUARE_OUT%\norm.obj" /OUT:"%SQUARE_OUT%\%%P\orbit-control.exe"
  if errorlevel 1 exit /b 1
)
