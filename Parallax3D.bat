@echo off
title Parallax3D
setlocal EnableExtensions
cd /d "%~dp0"

echo.
echo  ========================================
echo   Parallax3D
echo   Building / starting desktop app...
echo  ========================================
echo.

rem Prefer project venv Python — do NOT call win32env.bat here.
rem win32env prepends SuperBuild DLLs to PATH and can freeze WebView2 / pythonnet.
if exist "%~dp0backend\venv\Scripts\python.exe" (
    set "PATH=%~dp0backend\venv\Scripts;%PATH%"
)

call :find_python
if not defined P3D_PYTHON (
    echo.
    echo Could not find Python on this PC.
    echo Install Python 3.11+ from https://www.python.org/downloads/
    echo and enable "Add python.exe to PATH" during setup.
    echo.
    echo Or create the engine venv first:
    echo   cd backend
    echo   python -m venv venv
    echo.
    pause
    exit /b 1
)

echo Using Python: %P3D_PYTHON% %P3D_PY_PREFIX%
echo.

set PYTHONPATH=%~dp0backend;%PYTHONPATH%
set PARALLAX3D_PORT=8787

if defined P3D_PY_PREFIX (
    "%P3D_PYTHON%" %P3D_PY_PREFIX% "%~dp0backend\p3d_entry.py" desktop %*
) else (
    "%P3D_PYTHON%" "%~dp0backend\p3d_entry.py" desktop %*
)
set EXITCODE=%ERRORLEVEL%

if not "%EXITCODE%"=="0" (
    echo.
    echo Parallax3D exited with an error.
    pause
)

endlocal & exit /b %EXITCODE%

:find_python
set "P3D_PYTHON="

if exist "%~dp0backend\venv\Scripts\python.exe" (
    set "P3D_PYTHON=%~dp0backend\venv\Scripts\python.exe"
    goto :eof
)

where python >nul 2>nul
if %ERRORLEVEL%==0 (
    for /f "delims=" %%i in ('where python') do (
        set "P3D_PYTHON=%%i"
        goto :eof
    )
)

where py >nul 2>nul
if %ERRORLEVEL%==0 (
    rem Use "py -3" via a wrapper command stored as full invocation
    set "P3D_PYTHON=py"
    set "P3D_PY_PREFIX=-3"
    goto :eof
)

where python3 >nul 2>nul
if %ERRORLEVEL%==0 (
    for /f "delims=" %%i in ('where python3') do (
        set "P3D_PYTHON=%%i"
        goto :eof
    )
)

if exist "%LocalAppData%\Programs\Python\Python313\python.exe" (
    set "P3D_PYTHON=%LocalAppData%\Programs\Python\Python313\python.exe"
    goto :eof
)
if exist "%LocalAppData%\Programs\Python\Python312\python.exe" (
    set "P3D_PYTHON=%LocalAppData%\Programs\Python\Python312\python.exe"
    goto :eof
)
if exist "%LocalAppData%\Programs\Python\Python311\python.exe" (
    set "P3D_PYTHON=%LocalAppData%\Programs\Python\Python311\python.exe"
    goto :eof
)
if exist "%ProgramFiles%\Python313\python.exe" (
    set "P3D_PYTHON=%ProgramFiles%\Python313\python.exe"
    goto :eof
)
if exist "%ProgramFiles%\Python312\python.exe" (
    set "P3D_PYTHON=%ProgramFiles%\Python312\python.exe"
    goto :eof
)

rem Scan LocalAppData\Programs\Python\Python*\python.exe
for /d %%D in ("%LocalAppData%\Programs\Python\Python*") do (
    if exist "%%~D\python.exe" (
        set "P3D_PYTHON=%%~D\python.exe"
        goto :eof
    )
)

goto :eof
