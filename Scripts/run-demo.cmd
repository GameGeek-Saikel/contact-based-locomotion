@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Build and then launch the CBL 3D test scene.
rem Any extra arguments are forwarded to CBLDemo.exe.
setlocal
rem Canonicalize: the messages and the launch working directory must show real paths,
rem not "scripts\..\Build\out\dev".
for %%I in ("%~dp0..") do set "REPO_ROOT=%%~fI"
rem This script drives the dev preset only. Its build directory and executable path come
rem from CMakePresets.json ("dev" -> Build/out/dev); debug and release live elsewhere.
set "PRESET=dev"
set "BUILD_DIR=%REPO_ROOT%\Build\out\%PRESET%"

rem Configure is deliberately NOT done here. It needs the network to fetch the
rem third party dependencies, and hiding a multi minute download behind a
rem double click makes the window look frozen. Configure once, then this script
rem only has to build.
if not exist "%BUILD_DIR%\CMakeCache.txt" (
  echo.
  echo The %PRESET% preset build directory is not configured yet:
  echo   %BUILD_DIR%
  echo.
  echo Configure the %PRESET% preset once first:
  echo   scripts\build.cmd -Action All
  echo.
  echo Add -SshGit if this machine cannot reach GitHub over HTTPS.
  echo This script only drives the dev preset; debug and release build into
  echo Build\out\debug and Build\out\release.
  goto :fail
)

rem Forward the network scheme used at configure time is unnecessary: the chosen
rem repository URLs are stored in CMakeCache.txt.
set CBL_NO_PAUSE=1
call "%~dp0build.cmd" -Action Build -Preset %PRESET%
if errorlevel 1 goto :fail

set "DEMO=%BUILD_DIR%\Demo\CBLDemo.exe"
if not exist "%DEMO%" (
  echo.
  echo The %PRESET% preset built, but the demo executable is missing:
  echo   %DEMO%
  echo.
  echo The usual cause is that %PRESET% was configured with CBL_BUILD_DEMO=OFF.
  echo Check the cache entry:
  echo   findstr /B /C:"CBL_BUILD_DEMO:BOOL=ON" "%BUILD_DIR%\CMakeCache.txt"
  echo If it prints nothing, reconfigure the %PRESET% preset with -DCBL_BUILD_DEMO=ON.
  goto :fail
)

rem Pin the working directory so runtime files never land in the caller's folder.
rem CBL_RUN_DEMO_WAIT=1 runs synchronously, forwards the demo exit code and keeps the
rem console attached; this is what CI / local verification uses. Default behavior is
rem still "start detached" for double-click use. --mm is prepended so the demo shows
rem the motion-matching path by default; pass --no-mm to exercise legacy, in which
rem case camera-relative movement is also suppressed.
set "CAMERA_ARGS=--camera-relative"
for %%A in (%*) do if /I "%%~A"=="--no-mm" set "CAMERA_ARGS="
if defined CBL_RUN_DEMO_WAIT (
  pushd "%REPO_ROOT%"
  "%DEMO%" --mm %CAMERA_ARGS% %*
  set "DEMO_EXIT=%ERRORLEVEL%"
  popd
  exit /b %DEMO_EXIT%
)
start "" /D "%REPO_ROOT%" "%DEMO%" --mm %CAMERA_ARGS% %*
exit /b 0

:fail
echo.
echo ---
echo Failed. This window stays open so you can read and copy the message above.
pause
exit /b 1
