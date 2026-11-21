@echo off
chcp 65001 >nul
rem Capture the script directory first: shift also consumes %0, so reading %~dp0 later returns an argument path.
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/GameGeek-Saikel/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file run-demo.bat
rem @brief Demo launcher; shows a menu when run without arguments.
rem
rem One binary. The default is the fused demo (animation Lab + CBL kernel); the animation and physics Labs are subsets:
rem   Build\run-demo.bat                    menu (fused by default)
rem   Build\run-demo.bat -Mode fused        Demo body: kernel + PCMF + course terrain
rem   Build\run-demo.bat -Mode physics      per-primitive physics showcase
rem   Build\run-demo.bat -Mode animation    PCMF-only animation showcase
rem   Build\run-demo.bat -Mode reference    borrowed Motion Matching reference
rem   Build\run-demo.bat -Check             probe self-check: animation subset + fused motion gate + screenshot
rem An incremental build runs before launch.

setlocal EnableExtensions EnableDelayedExpansion

set "MODE=menu"
set "HEADLESS=0"
set "CHECK=0"
set "QUICK=0"
set "NOSHOT=0"
set "DETACHED=0"
set "FRAMES=600"
set "NOPAUSE=0"
set APPARGS=

:parse
if "%~1"=="" goto :parsed
if /i "%~1"=="-Mode" (
    set "MODE=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Headless" (
    set "HEADLESS=1"
    shift
    goto :parse
)
if /i "%~1"=="-Check" (
    set "CHECK=1"
    shift
    goto :parse
)
if /i "%~1"=="-Quick" (
    set "QUICK=1"
    shift
    goto :parse
)
if /i "%~1"=="-NoScreenshot" (
    set "NOSHOT=1"
    shift
    goto :parse
)
if /i "%~1"=="-Detached" (
    set "DETACHED=1"
    shift
    goto :parse
)
if /i "%~1"=="-NoPause" (
    set "NOPAUSE=1"
    shift
    goto :parse
)
rem cmd treats commas as argument separators, so `--spawn 6.4,4.5` arrives as two arguments; join them again here.
if /i "%~1"=="--spawn" (
    set APPARGS=!APPARGS! --spawn "%~2,%~3"
    shift
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Frames" (
    set "FRAMES=%~2"
    shift
    shift
    goto :parse
)
set APPARGS=!APPARGS! "%~1"
shift
goto :parse
:parsed

if /i not "!MODE!"=="menu" if /i not "!MODE!"=="fused" if /i not "!MODE!"=="animation" if /i not "!MODE!"=="pcmf" if /i not "!MODE!"=="physics" (
    echo Unknown Mode: !MODE!
    echo Valid modes: fused, physics, animation, reference, reference-animation, capsule.
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo Cannot enter the repository root.
    exit /b 1
)
set "REPO=%CD%"
set "BUILDDIR=%REPO%\Build\out\dev"
set "EXE=%BUILDDIR%\Demo\CBLDemo.exe"

rem ---- Menu ----------------------------------------------------------------
if /i "!MODE!"=="menu" if "!CHECK!"=="0" (
    echo.
    echo   CBL Demo launcher
    echo   ------------------
    echo    [1] Fused demo       Animation Lab + CBL kernel: grounding gate / material friction / slip gate; default
    echo    [2] Animation Lab    Motion Matching / test terrain; input-integrated motion
    echo    [3] PCMF preview     Pure-animation PCMF: phase / pattern / plan / force HUD
    echo    [4] Physics Lab      Visualization: capsule proxy + contact solve
    echo    [5] Physics CLI      Headless: scripted scenario + StateHash
    echo    [6] Probe self-check Animation subset + fused motion gate + screenshot; no window
    echo    [q] Quit
    echo.
    set "CHOICE="
    set /p "CHOICE=  Select 1-6 or q (Enter = 1): "
    if not defined CHOICE set "CHOICE=1"
    if defined CHOICE set "CHOICE=!CHOICE: =!"
    if /i "!CHOICE!"=="1" set "MODE=fused"
    if /i "!CHOICE!"=="2" set "MODE=animation"
    if /i "!CHOICE!"=="3" set "MODE=pcmf"
    if /i "!CHOICE!"=="4" set "MODE=physics"
    if /i "!CHOICE!"=="5" (
        set "MODE=physics"
        set "HEADLESS=1"
    )
    if /i "!CHOICE!"=="6" set "CHECK=1"
    if /i "!CHOICE!"=="q" goto :done
    if /i not "!CHOICE!"=="1" if /i not "!CHOICE!"=="2" if /i not "!CHOICE!"=="3" if /i not "!CHOICE!"=="4" if /i not "!CHOICE!"=="5" if /i not "!CHOICE!"=="6" (
        if /i not "!CHOICE!"=="q" (
            echo   Invalid choice: !CHOICE!
            echo   Valid choices: 1-6 or q.
            goto :fail
        )
    )
)

rem ---- Build (incremental) ----------------------------------------------------
echo [ Build ] Incremental build
call "%SCRIPT_DIR%build.bat" -Action Build -Preset dev -NoPause
if errorlevel 1 (
    echo Build failed; cannot launch the demo.
    goto :fail
)
if not exist "%EXE%" (
    echo %EXE% not found. Make sure the preset enables CBL_BUILD_DEMO.
    goto :fail
)

if "!CHECK!"=="1" (
    call :RunAnimationCheck
    if errorlevel 1 goto :fail
    goto :done
)

rem ---- Launch ----------------------------------------------------------------
echo [ Launch ] %EXE% --mode !MODE! ... !APPARGS!
set "ARGS=--mode !MODE!"
if "!HEADLESS!"=="1" set "ARGS=!ARGS! --headless"
set "ARGS=!ARGS! !APPARGS!"

if "!DETACHED!"=="1" (
    start "" "%EXE%" !ARGS!
    set "LAUNCH_EXIT=0"
) else (
    "%EXE%" !ARGS!
    set "LAUNCH_EXIT=!ERRORLEVEL!"
)
if not "!LAUNCH_EXIT!"=="0" goto :fail
goto :done

rem ===== Animation self-check ================================================
:RunAnimationCheck
set "RESULT_INDEX=0"
set "CHECK_OUT=%TEMP%\cbl-anim-check-%RANDOM%-%RANDOM%.txt"

call :CheckCase "Motion Matching smoke" "--mode reference-animation --headless --frames !FRAMES!" "HEADLESS_OK" "mmReady=1"
call :CheckCase "8-way blend" "--mode reference-animation --headless --native-8-probe --frames !FRAMES!" "NATIVE8_OK" ""
call :CheckCase "Turn probe" "--mode reference-animation --headless --turn-probe --frames !FRAMES!" "TURN_PROBE_OK" ""
if "!QUICK!"=="0" (
    call :CheckCase "Transition quality" "--mode reference-animation --headless --transition-probe --frames !FRAMES!" "TRANSITION_OK" ""
    call :CheckCase "Monkey stress test" "--mode reference-animation --headless --monkey --seed 1 --no-diagonal" "MONKEY_OK" ""
    call :CheckCase "Terrain probe" "--mode reference-animation --headless --terrain-probe --scene course" "TERRAIN_PROBE OK" ""
)
rem The fused gate is cheap (about 1 s per run), so -Quick does not skip it.
call :CheckCase "Fused motion gate" "--contact-probe --scene full" "CONTACT_OK" ""
call :CheckCase "Fused motion (course terrain)" "--contact-probe --scene course" "CONTACT_OK" ""
call :CheckCase "Fused terrain (slopes/steps)" "--fused-terrain-probe --scene course" "FUSED_TERRAIN_PROBE OK" ""

if "!NOSHOT!"=="0" call :CheckScreenshot

del "!CHECK_OUT!" >nul 2>&1

echo.
echo ===== Probe self-check results =====
set "FAILED=0"
set /a LAST=RESULT_INDEX-1
for /l %%I in (0,1,!LAST!) do (
    set "R_NAME=!RESULT_NAME_%%I!"
    set "R_OK=!RESULT_OK_%%I!"
    set "R_DETAIL=!RESULT_DETAIL_%%I!"
    if "!R_OK!"=="1" (
        echo   PASS  !R_NAME! !R_DETAIL!
    ) else (
        echo   FAIL  !R_NAME! !R_DETAIL!
        set /a FAILED+=1
    )
)
echo.
if !FAILED! GTR 0 (
    echo Probe self-check failed: !FAILED! checks did not pass.
    exit /b 1
)
echo Probe self-check passed: all !RESULT_INDEX! checks are normal.
exit /b 0

rem ---- Subroutine: run one probe and record the result -------------------------
:CheckCase
set "CASE_NAME=%~1"
set "CASE_ARGS=%~2"
set "CASE_MARKER=%~3"
set "CASE_REQ=%~4"
echo [ Run ] %CASE_NAME%
"%EXE%" %CASE_ARGS% > "!CHECK_OUT!" 2>&1
set "CASE_CODE=%ERRORLEVEL%"
set "CASE_OK=1"
if not "%CASE_CODE%"=="0" set "CASE_OK=0"
findstr /C:"%CASE_MARKER%" "!CHECK_OUT!" >nul
if errorlevel 1 set "CASE_OK=0"
if not "%CASE_REQ%"=="" (
    findstr /C:"%CASE_REQ%" "!CHECK_OUT!" >nul
    if errorlevel 1 set "CASE_OK=0"
)
rem Detail is the last diagnostic line, falling back to the last non-empty output line.
set "CASE_DETAIL="
for /f "usebackq delims=" %%L in (`findstr /R /C:"^ANIM_HEADLESS" /C:"^MONKEY_" /C:"^NATIVE8" /C:"^TURN_" /C:"^TRANSITION_" /C:"^TERRAIN_" /C:"^CONTACT_" "!CHECK_OUT!"`) do set "CASE_DETAIL=%%L"
if not defined CASE_DETAIL (
    for /f "usebackq delims=" %%L in ("!CHECK_OUT!") do if not "%%L"=="" set "CASE_DETAIL=%%L"
)
call :RecordResult "%CASE_NAME%" "%CASE_OK%" "%CASE_DETAIL%"
exit /b 0

rem ---- Subroutine: take an offscreen screenshot and check the artifact ---------
:CheckScreenshot
set "SHOT=%BUILDDIR%\anim-check.png"
if exist "%SHOT%" del "%SHOT%" >nul 2>&1
echo [ Run ] Render screenshot
"%EXE%" --mode reference-animation --hidden --frames 90 --screenshot "%SHOT%" > "!CHECK_OUT!" 2>&1
set "SHOT_OK=0"
if exist "%SHOT%" (
    set "SHOT_SIZE=0"
    for %%A in ("%SHOT%") do set "SHOT_SIZE=%%~zA"
    if !SHOT_SIZE! GTR 1024 set "SHOT_OK=1"
)
call :RecordResult "Render screenshot" "%SHOT_OK%" "%SHOT%"
exit /b 0

rem ---- Subroutine: store one result -------------------------------------------
:RecordResult
set "RESULT_NAME_%RESULT_INDEX%=%~1"
set "RESULT_OK_%RESULT_INDEX%=%~2"
set "RESULT_DETAIL_%RESULT_INDEX%=%~3"
set /a RESULT_INDEX+=1
exit /b 0

:fail
popd
if "%NOPAUSE%"=="0" (
    echo Press any key to close this window...
    pause >nul
)
exit /b 1

:done
popd
if "%NOPAUSE%"=="0" (
    echo Press any key to close this window...
    pause >nul
)
exit /b 0
