set ODMBASE=%~dp0
set VIRTUAL_ENV=%ODMBASE%venv
IF "%~1"=="" (set WRITABLE_VIRTUAL_ENV=%VIRTUAL_ENV%) ELSE (set WRITABLE_VIRTUAL_ENV=%~1)
mkdir "%WRITABLE_VIRTUAL_ENV%"

rem Hot-patching pyvenv.cfg for portable embeddable Python under venv\Scripts
set PYENVCFG=%WRITABLE_VIRTUAL_ENV%\pyvenv.cfg
echo home = %VIRTUAL_ENV%\Scripts> "%PYENVCFG%"
echo include-system-site-packages = false>> "%PYENVCFG%"

rem Only hot-patch OpenCV config when SuperBuild shipped the classic
rem cv2\python-3.12 extension layout. Pip opencv-python(-headless) must not
rem get a recursive PYTHON_EXTENSIONS_PATHS entry.
set SBBIN=%ODMBASE%SuperBuild\install\bin
set CV2=%WRITABLE_VIRTUAL_ENV%\Lib\site-packages\cv2
set CV2EXT=%CV2%\python-3.12
if exist "%CV2EXT%" (
  echo BINARIES_PATHS = [r"%SBBIN%"] + BINARIES_PATHS> "%CV2%\config.py"
  echo PYTHON_EXTENSIONS_PATHS = [r'''%CV2EXT%'''] + PYTHON_EXTENSIONS_PATHS> "%CV2%\config-3.12.py"
) else (
  rem Pip OpenCV: point binary search at SuperBuild DLLs if config.py is writable.
  if exist "%CV2%\config.py" (
    echo BINARIES_PATHS = [r"%SBBIN%"] + BINARIES_PATHS> "%CV2%\config.py"
  )
  if exist "%CV2%\config-3.12.py" del /f /q "%CV2%\config-3.12.py"
)

cls
