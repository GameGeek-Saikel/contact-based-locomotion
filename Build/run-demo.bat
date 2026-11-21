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
rem One binary. Three showcase layers share the PCML tick and the retargeted UAL
rem character; the borrowed Motion Matching stack and the capsule lab remain as
rem reference modes:
rem   Build\run-demo.bat                          menu (Demo body by default)
rem   Build\run-demo.bat -Mode fused              Demo body: kernel + PCMF + UAL
rem   Build\run-demo.bat -Mode physics            pure physics: kernel + one animation
rem   Build\run-demo.bat -Mode animation          pure animation: PCMF blending presets
rem   Build\run-demo.bat -Mode reference          borrowed Motion Matching, fused
rem   Build\run-demo.bat -Mode reference-animation borrowed Motion Matching, pure animation
rem   Build\run-demo.bat -Mode capsule            capsule-only kernel reference
rem   Build\run-demo.bat -Check                   smoke + retarget + log self-test + screenshot
rem
rem Layer options: -Terrain flat|course|endless-slope|stairs, -Primitive N.
rem Any other argument passes through to the demo, for example --preset 1 or
rem --frames 120. An incremental build runs before launch.

setlocal EnableExtensions EnableDelayedExpansion

set "MODE=menu"
set "HEADLESS=0"
set "CHECK=0"
set "QUICK=0"
set "NOSHOT=0"
set "DETACHED=0"
set "FRAMES=180"
set "NOPAUSE=0"
set "TERRAIN="
set "PRIMITIVE="
set "PARAMCOUNT=0"
set APPARGS=

:parse
if "%~1"=="" goto :parsed
set "PARAMCOUNT=1"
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
if /i "%~1"=="-Terrain" (
    set "TERRAIN=%~2"
    shift
    shift
    goto :parse
)
if /i "%~1"=="-Primitive" (
    set "PRIMITIVE=%~2"
    shift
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

if /i not "!MODE!"=="menu" if /i not "!MODE!"=="fused" if /i not "!MODE!"=="animation" if /i not "!MODE!"=="pcmf" if /i not "!MODE!"=="physics" if /i not "!MODE!"=="reference" if /i not "!MODE!"=="reference-animation" if /i not "!MODE!"=="capsule" (
    echo Unknown Mode: !MODE!
    echo Valid modes: fused, physics, animation, pcmf, reference, reference-animation, capsule.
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
    echo    [1] Demo body            Kernel + PCMF + retargeted UAL; full HUD and four terrains
    echo    [2] Pure physics         Kernel + one selected animation; live force/load/slip
    echo    [3] Pure animation       PCMF blend presets; reference body, no kernel
    echo    [4] Reference: MM        Borrowed Motion Matching, fused with the kernel
    echo    [5] Reference: MM anim   Borrowed Motion Matching, animation only
    echo    [6] Capsule physics      Capsule-only kernel reference and probes
    echo    [7] Headless self-check  Layer smoke + retarget gate + screenshot
    echo    [q] Quit
    echo.
    set "CHOICE="
    set /p "CHOICE=  Select 1-7 or q (Enter = 1): "
    if not defined CHOICE set "CHOICE=1"
    if defined CHOICE set "CHOICE=!CHOICE: =!"
    if /i "!CHOICE!"=="1" set "MODE=fused"
    if /i "!CHOICE!"=="2" set "MODE=physics"
    if /i "!CHOICE!"=="3" set "MODE=animation"
    if /i "!CHOICE!"=="4" set "MODE=reference"
    if /i "!CHOICE!"=="5" set "MODE=reference-animation"
    if /i "!CHOICE!"=="6" set "MODE=capsule"
    if /i "!CHOICE!"=="7" set "CHECK=1"
    if /i "!CHOICE!"=="q" goto :done
    if /i not "!CHOICE!"=="1" if /i not "!CHOICE!"=="2" if /i not "!CHOICE!"=="3" if /i not "!CHOICE!"=="4" if /i not "!CHOICE!"=="5" if /i not "!CHOICE!"=="6" if /i not "!CHOICE!"=="7" (
        if /i not "!CHOICE!"=="q" (
            echo   Invalid choice: !CHOICE!
            echo   Valid choices: 1-7 or q.
            goto :fail
        )
    )
)

rem ---- Build (incremental) --------------------------------------------------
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
    call :RunDemoCheck
    if errorlevel 1 goto :fail
    goto :done
)

rem ---- Launch ----------------------------------------------------------------
set "LAYER_ARGS="
set "IS_LAYER=0"
if /i "!MODE!"=="fused" set "IS_LAYER=1"
if /i "!MODE!"=="physics" set "IS_LAYER=1"
if /i "!MODE!"=="animation" set "IS_LAYER=1"
if /i "!MODE!"=="pcmf" set "IS_LAYER=1"
if "!IS_LAYER!"=="1" (
    if defined TERRAIN set "LAYER_ARGS=!LAYER_ARGS! --terrain !TERRAIN!"
    if defined PRIMITIVE set "LAYER_ARGS=!LAYER_ARGS! --primitive !PRIMITIVE!"
) else (
    if defined TERRAIN echo Note: -Terrain is only used by the three showcase layers.
    if defined PRIMITIVE echo Note: -Primitive is only used by the three showcase layers.
)

set "ARGS=--mode !MODE!"
if "!HEADLESS!"=="1" set "ARGS=!ARGS! --headless"
set "ARGS=!ARGS! !LAYER_ARGS! !APPARGS!"
echo [ Launch ] %EXE% !ARGS!

if "!DETACHED!"=="1" (
    start "" "%EXE%" !ARGS!
    set "LAUNCH_EXIT=0"
) else (
    "%EXE%" !ARGS!
    set "LAUNCH_EXIT=!ERRORLEVEL!"
)
if not "!LAUNCH_EXIT!"=="0" (
    echo Demo exited with code !LAUNCH_EXIT!.
    rem Process exit codes arrive as signed 32-bit values in cmd; accept both spellings.
    if "!LAUNCH_EXIT!"=="-1073741571" echo The demo crashed with a stack overflow ^(0xC00000FD^).
    if "!LAUNCH_EXIT!"=="3221225725" echo The demo crashed with a stack overflow ^(0xC00000FD^).
    goto :fail
)
goto :done

rem ===== Headless self-check =================================================
:RunDemoCheck
set "RESULT_INDEX=0"
set "CHECK_OUT=%TEMP%\cbl-demo-check-%RANDOM%-%RANDOM%.txt"

call :CheckCase "Demo body (course)" "--mode fused --headless --frames !FRAMES! --terrain course" "pcml-headless" ""
call :CheckCase "Pure physics (stairs)" "--mode physics --headless --frames !FRAMES! --terrain stairs" "pcml-headless" ""
call :CheckCase "Pure physics backward" "--mode physics --headless --frames !FRAMES! --terrain flat --primitive 2" "pcml-headless" ""
call :CheckCase "Pure animation blend" "--mode animation --headless --frames !FRAMES! --terrain flat --preset 1" "pcml-headless" ""
call :CheckCase "UAL retarget gate" "--mode animation --headless --frames !FRAMES! --align-limit 0.05" "ual-align-final" ""
call :CheckCase "Run log self-test" "--mode physics --headless --frames 60 --terrain flat --log-dir Build\out\logs-check --log-selftest" "DEMO_LOG_SELFTEST PASS" ""
call :CheckCase "Force tuning" "--mode physics --headless --frames 30 --terrain flat --force-config Demo\Assets\Config\MotionForceConfig.toml" "force-config: " ""
if "!QUICK!"=="0" (
    call :CheckCase "Reference MM smoke" "--mode reference-animation --headless --frames !FRAMES!" "HEADLESS_OK" ""
    call :CheckCase "Reference contact probe" "--mode reference --contact-probe --scene full" "CONTACT_OK" ""
)

if "!NOSHOT!"=="0" call :CheckScreenshot

del "!CHECK_OUT!" >nul 2>&1

echo.
echo ===== Demo self-check results =====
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
    echo Demo self-check failed: !FAILED! checks did not pass.
    exit /b 1
)
echo Demo self-check passed: all !RESULT_INDEX! checks are normal.
exit /b 0

rem ---- Subroutine: run one probe and record the result -----------------------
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
rem Detail is the last layer/probe diagnostic, falling back to the last non-empty line.
set "CASE_DETAIL="
for /f "usebackq delims=" %%L in (`findstr /R /C:"^pcml-headless" /C:"^ual-align-final" /C:"^DEMO_LOG" /C:"^ANIM_HEADLESS" /C:"^CONTACT_" "!CHECK_OUT!"`) do set "CASE_DETAIL=%%L"
if not defined CASE_DETAIL (
    for /f "usebackq delims=" %%L in ("!CHECK_OUT!") do if not "%%L"=="" set "CASE_DETAIL=%%L"
)
call :RecordResult "%CASE_NAME%" "%CASE_OK%" "%CASE_DETAIL%"
exit /b 0

rem ---- Subroutine: take an offscreen screenshot and check the artifact --------
:CheckScreenshot
set "SHOT=%BUILDDIR%\demo-check.png"
if exist "%SHOT%" del "%SHOT%" >nul 2>&1
echo [ Run ] Render screenshot
"%EXE%" --mode fused --hidden --frames 90 --terrain course --screenshot "%SHOT%" > "!CHECK_OUT!" 2>&1
set "SHOT_OK=0"
if exist "%SHOT%" (
    set "SHOT_SIZE=0"
    for %%A in ("%SHOT%") do set "SHOT_SIZE=%%~zA"
    if !SHOT_SIZE! GTR 1024 set "SHOT_OK=1"
)
call :RecordResult "Render screenshot" "%SHOT_OK%" "%SHOT%"
exit /b 0

rem ---- Subroutine: record one result ------------------------------------------
:RecordResult
set "RESULT_NAME_!RESULT_INDEX!=%~1"
set "RESULT_OK_!RESULT_INDEX!=%~2"
set "RESULT_DETAIL_!RESULT_INDEX!=%~3"
set /a RESULT_INDEX+=1
exit /b 0

:fail
set "EXITCODE=1"
goto :finish

:done
set "EXITCODE=0"

:finish
popd
rem On double-click with no arguments, pause at the end so error messages do not vanish with the window.
if "%NOPAUSE%"=="0" if "%PARAMCOUNT%"=="0" (
    echo Press any key to close this window...
    pause >nul
)
exit /b %EXITCODE%
