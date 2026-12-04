@echo off
chcp 65001 >nul
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem Serve this folder on loopback and open the Studio, so the bundled CC0 assets load by default.
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0Serve-Studio.ps1"
if errorlevel 1 pause
