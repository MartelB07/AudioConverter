@echo off
rem AudioConverter launcher for Windows (Command Prompt or PowerShell).
rem Usage:  audioconv movie.mov          (PowerShell: .\audioconv movie.mov)
setlocal
set "EXE=%~dp0bin\windows-x64\audioconv.exe"
if not exist "%EXE%" (
    echo audioconv: the program was not found at "%EXE%".
    echo Make sure the whole AudioConverter folder was copied, including the bin folder.
    exit /b 1
)
"%EXE%" %*
exit /b %ERRORLEVEL%
