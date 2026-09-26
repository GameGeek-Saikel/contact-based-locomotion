@echo off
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
  echo   pwsh -File tools/build.ps1 -Action All -SshGit
  exit /b 1
)
start "" "%DEMO%" %*
