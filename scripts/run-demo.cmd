@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Build and then launch the CBL 3D test scene.
rem Any extra arguments are forwarded to CBLDemo.exe.
setlocal
set "REPO_ROOT=%~dp0.."
set "BUILD_DIR=%REPO_ROOT%\build\out\dev"

rem Configure is deliberately NOT done here. It needs the network to fetch the
rem third party dependencies, and hiding a multi minute download behind a
rem double click makes the window look frozen. Configure once, then this script
rem only has to build.
if not exist "%BUILD_DIR%\CMakeCache.txt" (
  echo.
  echo This build directory is not configured yet:
  echo   %BUILD_DIR%
  echo.
  echo Configure it once first:
  echo   scripts\build.cmd -Action All -SshGit
  echo.
  echo Drop -SshGit if this machine can reach GitHub over HTTPS.
  goto :fail
)

rem Forward the network scheme used at configure time is unnecessary: the chosen
rem repository URLs are stored in CMakeCache.txt.
set CBL_NO_PAUSE=1
call "%~dp0build.cmd" -Action Build
if errorlevel 1 goto :fail

set "DEMO=%BUILD_DIR%\demo\CBLDemo.exe"
if not exist "%DEMO%" (
  echo.
  echo Demo executable not found:
  echo   %DEMO%
  goto :fail
)

rem Pin the working directory so runtime files never land in the caller's folder.
start "" /D "%REPO_ROOT%" "%DEMO%" %*
exit /b 0

:fail
echo.
echo ---
echo Failed. This window stays open so you can read and copy the message above.
pause
exit /b 1
