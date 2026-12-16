@echo off
rem Bypass "Terminate Batch Job" prompt.

setlocal

cd /d "%~dp0"
call "%~dp0backend\winrun.bat" %* <NUL

endlocal
