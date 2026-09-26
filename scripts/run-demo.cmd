@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Build and then launch the CBL 3D test scene.
rem Any extra arguments are forwarded to CBLDemo.exe.
setlocal
set "REPO_ROOT=%~dp0.."

rem Always build first. An incremental build is quick, and it removes the trap of
rem silently launching a stale executable after a source change.
call "%~dp0build.cmd" -Action All
if errorlevel 1 (
  echo.
  echo Build or test failed, not launching.
  echo If dependencies are not fetched yet on a restricted network, run:
  echo   scripts\build.cmd -Action All -SshGit
  exit /b 1
)

set "DEMO=%REPO_ROOT%\build\out\relwithdebinfo\demo\CBLDemo.exe"
if not exist "%DEMO%" (
  echo.
  echo Demo executable not found:
  echo   %DEMO%
  exit /b 1
)

rem Pin the working directory so runtime files never land in the caller's folder.
start "" /D "%REPO_ROOT%" "%DEMO%" %*
