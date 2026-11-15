@echo off
chcp 65001 >nul
rem 先记下脚本目录：shift 会把 %0 也移走，之后再读 %~dp0 会变成参数路径。
set "SCRIPT_DIR=%~dp0"
rem CBL - Contact-Based Locomotion (https://github.com/Saikel-Orado-Liu/contact-based-locomotion)
rem SPDX-FileCopyrightText: 2026 Saikel-Orado-Liu aka GameGeek-Saikel
rem SPDX-License-Identifier: MIT
rem
rem @file run-demo.bat
rem @brief Demo 启动器；不带参数时显示菜单。
rem
rem 一个二进制；默认是融合 Demo（动画 Lab + CBL 内核），动画/物理 Lab 是子集：
rem   Build\run-demo.bat                    菜单（默认融合档）
rem   Build\run-demo.bat -Mode fused        融合 Demo：动画 Lab + 内核位移
rem   Build\run-demo.bat -Mode animation    纯动画子集（输入积分位移）
rem   Build\run-demo.bat -Mode physics -Headless --frames 600
rem   Build\run-demo.bat -Check             探针自检：动画子集 + 融合位移门禁 + 截图
rem 启动前会跑一次增量构建。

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
rem cmd 把逗号当参数分隔符：`--spawn 6.4,4.5` 会变成两个参数，这里重新拼回去。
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

if /i not "!MODE!"=="menu" if /i not "!MODE!"=="fused" if /i not "!MODE!"=="animation" if /i not "!MODE!"=="physics" (
    echo 未知的 Mode：!MODE!
    exit /b 2
)

pushd "%SCRIPT_DIR%.." >nul
if errorlevel 1 (
    echo 无法进入仓库根目录。
    exit /b 1
)
set "REPO=%CD%"
set "BUILDDIR=%REPO%\Build\out\dev"
set "EXE=%BUILDDIR%\Demo\CBLDemo.exe"

rem ---- 菜单 ------------------------------------------------------------
if /i "!MODE!"=="menu" if "!CHECK!"=="0" (
    echo.
    echo   CBL Demo 启动器
    echo   ----------------
    echo    [1] 融合 Demo       动画 Lab + CBL 内核：接地门控 / 材质摩擦 / 滑移门禁（默认）
    echo    [2] 纯动画 Lab      Motion Matching / 测试地形（输入积分位移）
    echo    [3] 纯物理 Lab      可视化：胶囊代理 + 接触求解
    echo    [4] 纯物理 CLI      headless：固定脚本 + StateHash
    echo    [5] 探针自检        动画子集 + 融合位移门禁 + 截图（不建窗口）
    echo    [q] 退出
    echo.
    set "CHOICE="
    set /p "CHOICE=  请选择 [1]"
    if not defined CHOICE set "CHOICE=1"
    if /i "!CHOICE!"=="1" set "MODE=fused"
    if /i "!CHOICE!"=="2" set "MODE=animation"
    if /i "!CHOICE!"=="3" set "MODE=physics"
    if /i "!CHOICE!"=="4" (
        set "MODE=physics"
        set "HEADLESS=1"
    )
    if /i "!CHOICE!"=="5" set "CHECK=1"
    if /i "!CHOICE!"=="q" goto :done
    if /i not "!CHOICE!"=="1" if /i not "!CHOICE!"=="2" if /i not "!CHOICE!"=="3" if /i not "!CHOICE!"=="4" if /i not "!CHOICE!"=="5" (
        if /i not "!CHOICE!"=="q" (
            echo   无效选择：!CHOICE!
            goto :fail
        )
    )
)

rem ---- 构建（增量）-----------------------------------------------------
echo [ 构建 ] 增量构建
call "%SCRIPT_DIR%build.bat" -Action Build -Preset dev -NoPause
if errorlevel 1 (
    echo 构建失败，无法启动 Demo。
    goto :fail
)
if not exist "%EXE%" (
    echo 找不到 %EXE%：确认预设启用了 CBL_BUILD_DEMO。
    goto :fail
)

if "!CHECK!"=="1" (
    call :RunAnimationCheck
    if errorlevel 1 goto :fail
    goto :done
)

rem ---- 启动 ------------------------------------------------------------
echo [ 启动 ] %EXE% --mode !MODE! ... !APPARGS!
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

rem ===== 动画自检 ========================================================
:RunAnimationCheck
set "RESULT_INDEX=0"
set "CHECK_OUT=%TEMP%\cbl-anim-check-%RANDOM%-%RANDOM%.txt"

call :CheckCase "Motion Matching 冒烟" "--mode animation --headless --frames !FRAMES!" "HEADLESS_OK" "mmReady=1"
call :CheckCase "8 向连续混合" "--mode animation --headless --native-8-probe --frames !FRAMES!" "NATIVE8_OK" ""
call :CheckCase "转身探针" "--mode animation --headless --turn-probe --frames !FRAMES!" "TURN_PROBE_OK" ""
if "!QUICK!"=="0" (
    call :CheckCase "过渡质量" "--mode animation --headless --transition-probe --frames !FRAMES!" "TRANSITION_OK" ""
    call :CheckCase "猴子压力测试" "--mode animation --headless --monkey --seed 1 --no-diagonal" "MONKEY_OK" ""
    call :CheckCase "地形探针" "--mode animation --headless --terrain-probe --scene course" "TERRAIN_PROBE OK" ""
)
rem 融合档门禁很便宜（每次约 1 s），不受 -Quick 影响。
call :CheckCase "融合位移门禁" "--contact-probe --scene full" "CONTACT_OK" ""
call :CheckCase "融合位移（课程地形）" "--contact-probe --scene course" "CONTACT_OK" ""
call :CheckCase "融合地形（坡面/台阶）" "--fused-terrain-probe --scene course" "FUSED_TERRAIN_PROBE OK" ""

if "!NOSHOT!"=="0" call :CheckScreenshot

del "!CHECK_OUT!" >nul 2>&1

echo.
echo ===== 探针自检结果 =====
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
    echo 探针自检失败：!FAILED! 项未通过。
    exit /b 1
)
echo 探针自检通过：!RESULT_INDEX! 项全部正常。
exit /b 0

rem ---- 子过程：跑一项探针并记录结果 ------------------------------------
:CheckCase
set "CASE_NAME=%~1"
set "CASE_ARGS=%~2"
set "CASE_MARKER=%~3"
set "CASE_REQ=%~4"
echo [ 运行 ] %CASE_NAME%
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
rem 明细取最后一条诊断行；没有则退回最后一条非空输出。
set "CASE_DETAIL="
for /f "usebackq delims=" %%L in (`findstr /R /C:"^ANIM_HEADLESS" /C:"^MONKEY_" /C:"^NATIVE8" /C:"^TURN_" /C:"^TRANSITION_" /C:"^TERRAIN_" /C:"^CONTACT_" "!CHECK_OUT!"`) do set "CASE_DETAIL=%%L"
if not defined CASE_DETAIL (
    for /f "usebackq delims=" %%L in ("!CHECK_OUT!") do if not "%%L"=="" set "CASE_DETAIL=%%L"
)
call :RecordResult "%CASE_NAME%" "%CASE_OK%" "%CASE_DETAIL%"
exit /b 0

rem ---- 子过程：离屏截图并检查产物 --------------------------------------
:CheckScreenshot
set "SHOT=%BUILDDIR%\anim-check.png"
if exist "%SHOT%" del "%SHOT%" >nul 2>&1
echo [ 运行 ] 渲染截图
"%EXE%" --mode animation --hidden --frames 90 --screenshot "%SHOT%" > "!CHECK_OUT!" 2>&1
set "SHOT_OK=0"
if exist "%SHOT%" (
    set "SHOT_SIZE=0"
    for %%A in ("%SHOT%") do set "SHOT_SIZE=%%~zA"
    if !SHOT_SIZE! GTR 1024 set "SHOT_OK=1"
)
call :RecordResult "渲染截图" "%SHOT_OK%" "%SHOT%"
exit /b 0

rem ---- 子过程：保存一项结果 --------------------------------------------
:RecordResult
set "RESULT_NAME_%RESULT_INDEX%=%~1"
set "RESULT_OK_%RESULT_INDEX%=%~2"
set "RESULT_DETAIL_%RESULT_INDEX%=%~3"
set /a RESULT_INDEX+=1
exit /b 0

:fail
popd
if "%NOPAUSE%"=="0" (
    echo 按任意键关闭窗口...
    pause >nul
)
exit /b 1

:done
popd
if "%NOPAUSE%"=="0" (
    echo 按任意键关闭窗口...
    pause >nul
)
exit /b 0
