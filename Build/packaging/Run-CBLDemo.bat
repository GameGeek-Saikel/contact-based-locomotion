@echo off
chcp 65001 >nul
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem Start the demo from its own folder so Demo/Assets and logs/ resolve next to it.
cd /d "%~dp0"
start "" "%~dp0CBLDemo.exe" --mode physics --log-dir "%~dp0logs" %*
