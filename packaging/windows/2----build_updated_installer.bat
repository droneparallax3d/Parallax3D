@echo off
rem Parallax3D - FULL installer EXE (click 2): the whole software, runs on any PC.
rem Output: <repo>\dist\Parallax3D_v<version>.exe  (for example Parallax3D_v1.0.0.exe)
rem Steps: check files, build frontend, compile installer. The backend ships as source (AGPL-3.0).
setlocal
set "HERE=%~dp0"
set "ROOT=%HERE%..\.."
pushd "%ROOT%"
set "ROOT=%CD%"
popd

echo [1/3] Checking required files in %ROOT%
set MISSING=0
for %%F in ("VERSION" "frontend\public\logo.ico" "frontend\public\logo.png" "Parallax3D.bat" "Open Parallax3D.vbs" "run.bat" "run.py" "backend\run.py" "backend\p3d_entry.py" "backend\settings.yaml" "backend\venv\Scripts" "backend\python312" "backend\SuperBuild\install\bin" "backend\SuperBuild\download\VC_redist.x64.exe" "backend\innosetup\ISCC.exe" "LICENSE" "licenses\THIRD_PARTY_NOTICES.txt" "packaging\windows\_internal\innosetup_updated.iss") do (
  if not exist "%ROOT%\%%~F" (echo   MISSING: %%~F & set MISSING=1)
)
if "%MISSING%"=="1" (
  echo.
  echo Some files are missing. Fix the list above and run again.
  pause
  exit /b 1
)

echo Checking the Python packages users need ^(GPU matching: numba, numba-cuda, pyopencl^)
"%ROOT%\backend\venv\Scripts\python.exe" "%HERE%_internal\ensure_packages.py" "%ROOT%"
if errorlevel 1 (
  echo Python package check FAILED. Connect to the internet once and run again.
  pause
  exit /b 1
)

echo [2/3] Building the frontend ^(npm run build^)
pushd "%ROOT%\frontend"
call npm run build
if errorlevel 1 (
  echo Frontend build FAILED.
  popd
  pause
  exit /b 1
)
popd

echo [3/3] Compiling the installer ^(takes several minutes, the package is large^)
pushd "%ROOT%\backend"
innosetup\ISCC.exe /Qp /DSKIP_SIGN=1 "..\packaging\windows\_internal\innosetup_updated.iss"
if errorlevel 1 (
  echo Installer build FAILED.
  popd
  pause
  exit /b 1
)
popd

echo.
echo Done. Installer is in %ROOT%\dist
dir /b "%ROOT%\dist\Parallax3D_v*.exe"
if not defined P3D_NOPAUSE pause
endlocal
