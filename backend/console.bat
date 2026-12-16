@echo off

setlocal
call win32env.bat

start "Parallax3D Console" cmd /k "echo  ____________________________ && echo /                            \ && echo ^|       Parallax3D            ^| && echo \____________________________/ && @echo off && FOR /F %%i in (..\VERSION) do echo        version: %%i && @echo on && echo. && call ..\run.bat --help

endlocal
