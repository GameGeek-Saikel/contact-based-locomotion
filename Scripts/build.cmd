@echo off
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem Wrapper around build.ps1.
rem
rem Some machines set the PowerShell execution policy to AllSigned, which refuses
rem to load an unsigned script. -ExecutionPolicy Bypass applies to this process
rem only, so no machine-wide policy is changed.
rem
rem All arguments are forwarded to build.ps1, for example:
rem   scripts\build.cmd -Action All -SshGit
setlocal
rem Prefer PowerShell 7 (pwsh); Windows PowerShell is the fallback so run-demo.cmd
rem still works on a machine that only has the built-in Windows PowerShell.
set "PS_EXE=pwsh"
where pwsh >nul 2>&1
if errorlevel 1 set "PS_EXE=powershell"
"%PS_EXE%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1" %*
if errorlevel 1 (
  rem Keep the console open so the error can be read when launched by double click.
  rem Callers that show their own message set CBL_NO_PAUSE first.
  if not defined CBL_NO_PAUSE (
    echo.
    echo Build failed. Press any key to close this window...
    pause >nul
  )
  exit /b 1
)
exit /b 0
