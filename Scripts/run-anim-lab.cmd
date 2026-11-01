@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Build and run the motion matching animation lab. Visual is the default; --headless is forwarded.
setlocal
set "SCRIPT_DIR=%~dp0"
for %%I in ("%SCRIPT_DIR%..") do set "REPO_ROOT=%%~fI"
set "PRESET=dev"
set "BUILD_DIR=%REPO_ROOT%\Build\out\%PRESET%"
set "LAB=%BUILD_DIR%\Demo\CBLAnimationLab.exe"

if not exist "%BUILD_DIR%\CMakeCache.txt" (
  echo.
  echo The %PRESET% preset build directory is not configured yet:
  echo   %BUILD_DIR%
  echo Configure it once first:
  echo   scripts\build.cmd -Action All
  goto :fail
)

set CBL_NO_PAUSE=1
call "%SCRIPT_DIR%build.cmd" -Action Build -Preset %PRESET%
if errorlevel 1 goto :fail

if not exist "%LAB%" (
  echo.
  echo The animation lab executable is missing:
  echo   %LAB%
  echo Check that CBL_BUILD_ANIMATION_LAB_VISUAL=ON and CBL_BUILD_DEMO=ON.
  goto :fail
)

"%LAB%" %*
set "LAB_EXIT=%ERRORLEVEL%"
exit /b %LAB_EXIT%

:fail
echo.
echo ---
echo Failed. This window stays open so you can read the message above.
pause
exit /b 1
