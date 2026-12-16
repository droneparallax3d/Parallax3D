@echo off
title Parallax3D Dev
setlocal EnableExtensions
cd /d "%~dp0"

echo.
echo  ========================================
echo   Parallax3D Dev
echo   Starting backend + frontend together
echo  ========================================
echo.

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"

set "P3D_PYTHON="
set "P3D_ARGS="
if exist "%ROOT%\backend\venv\Scripts\python.exe" (
    set "PATH=%ROOT%\backend\venv\Scripts;%PATH%"
    set "P3D_PYTHON=%ROOT%\backend\venv\Scripts\python.exe"
) else (
    where python >nul 2>nul
    if %ERRORLEVEL%==0 (
        for /f "delims=" %%i in ('where python') do (
            set "P3D_PYTHON=%%i"
            goto :have_python
        )
    )
    where py >nul 2>nul
    if %ERRORLEVEL%==0 (
        set "P3D_PYTHON=py"
        set "P3D_ARGS=-3"
    )
)

:have_python
if not defined P3D_PYTHON (
    echo Could not find Python. Install Python 3.11+ or create backend\venv.
    pause
    exit /b 1
)

where npm >nul 2>nul
if errorlevel 1 (
    echo npm was not found. Install Node.js from https://nodejs.org
    pause
    exit /b 1
)

if not exist "%ROOT%\frontend\node_modules\" (
    echo Installing frontend packages ^(npm install^)...
    pushd "%ROOT%\frontend"
    call npm install
    if errorlevel 1 (
        popd
        echo npm install failed.
        pause
        exit /b 1
    )
    popd
)

echo Backend API  -^>  http://127.0.0.1:8787
echo Frontend UI  -^>  http://127.0.0.1:5173
echo.
echo Keep both console windows open while you work.
echo.

start "Parallax3D Backend" /D "%ROOT%\backend" cmd /k set "PYTHONPATH=%ROOT%\backend" ^& set "PARALLAX3D_PORT=8787" ^& "%P3D_PYTHON%" %P3D_ARGS% -m uvicorn api.server:app --host 127.0.0.1 --port 8787 --app-dir "%ROOT%\backend"

timeout /t 2 /nobreak >nul

start "Parallax3D Frontend" /D "%ROOT%\frontend" cmd /k npm run dev

timeout /t 3 /nobreak >nul
start "" "http://127.0.0.1:5173"

echo Both started. You can close this launcher window.
echo Desktop app ^(built UI + native window^): Parallax3D.bat
echo.
endlocal
exit /b 0
