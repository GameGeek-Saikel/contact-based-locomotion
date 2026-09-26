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
pwsh -NoProfile -ExecutionPolicy Bypass -File "%~dp0build.ps1" %*
exit /b %errorlevel%
