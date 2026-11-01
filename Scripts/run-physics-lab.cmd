@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Build and run the physics-only lab. Visual mode is the default; --headless runs the CLI.
setlocal
set "SCRIPT_DIR=%~dp0"
for %%I in ("%SCRIPT_DIR%..") do set "REPO_ROOT=%%~fI"
set "PRESET=dev"
set "BUILD_DIR=%REPO_ROOT%\Build\out\%PRESET%"
set "VISUAL=%BUILD_DIR%\Demo\CBLPhysicsLabVisual.exe"
set "HEADLESS=%BUILD_DIR%\Demo\PhysicsLab\CBLPhysicsLab.exe"
set "MODE=visual"
set "LAB_ARGS="

rem Accept --headless anywhere; everything else is forwarded to the selected app.
:parse
if "%~1"=="" goto :parsed
if /I "%~1"=="--headless" (
  set "MODE=headless"
) else (
  set "LAB_ARGS=%LAB_ARGS% %1"
)
shift
goto :parse
:parsed

if not exist "%BUILD_DIR%\CMakeCache.txt" (
  echo.
  echo The %PRESET% preset build directory is not configured yet:
  echo   %BUILD_DIR%
  echo Configure it once first:
  echo   scripts\build.cmd -Action All
  goto :fail
)

set CBL_NO_PAUSE=1
rem build.cmd imports the Visual Studio environment, which also supplies CMake for this shell.
call "%SCRIPT_DIR%build.cmd" -Action Build -Preset %PRESET%
if errorlevel 1 goto :fail

if /I "%MODE%"=="headless" (
  set "LAB=%HEADLESS%"
) else (
  set "LAB=%VISUAL%"
)

if not exist "%LAB%" (
  echo.
  echo The selected physics lab executable is missing:
  echo   %LAB%
  echo Visual mode needs CBL_BUILD_DEMO=ON; headless mode needs CBL_BUILD_PHYSICS_LAB=ON.
  echo If the visual executable is missing, run the headless one with:
  echo   %~nx0 --headless
  goto :fail
)

"%LAB%" --scenario walk %LAB_ARGS%
set "LAB_EXIT=%ERRORLEVEL%"
exit /b %LAB_EXIT%

:fail
echo.
echo ---
echo Failed. This window stays open so you can read the message above.
pause
exit /b 1
