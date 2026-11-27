@echo off
cd /d "%~dp0"
docker build -t quanta-sim:local .
if errorlevel 1 exit /b %errorlevel%
echo Built quanta-sim:local
