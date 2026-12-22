@echo off
python "%~dp0flash.py"
set "result=%errorlevel%"
pause
exit /b %result%
