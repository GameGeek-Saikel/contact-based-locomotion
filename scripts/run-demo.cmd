@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Launch the CBL 3D test scene.
rem Any extra arguments are forwarded to CBLDemo.exe.
setlocal
set "REPO_ROOT=%~dp0.."
set "DEMO=%REPO_ROOT%\build\out\dev\demo\CBLDemo.exe"
if not exist "%DEMO%" (
  echo.
  echo Demo executable not found:
  echo   %DEMO%
  echo.
  echo Build it first, for example:
  echo   pwsh -File scripts/build.ps1 -Action All -SshGit
  exit /b 1
)
rem Pin the working directory so runtime files never land in the caller's folder.
start "" /D "%REPO_ROOT%" "%DEMO%" %*
