@echo off
rem Mo Universal Monitor (Web Bluetooth / Web Serial) bang Chrome tren Windows. Trang Lai tay nam trong
rem panel rieng khi xe chay dieu_khien_web; trang cu van o tools\web\dieu_khien.html.
cd /d "%~dp0"
set PAGE=%~dp0tools\web\universal_monitor.html
if exist "%ProgramFiles%\Google\Chrome\Application\chrome.exe" (start "" "%ProgramFiles%\Google\Chrome\Application\chrome.exe" "%PAGE%" & exit /b)
if exist "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" (start "" "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" "%PAGE%" & exit /b)
if exist "%LocalAppData%\Google\Chrome\Application\chrome.exe" (start "" "%LocalAppData%\Google\Chrome\Application\chrome.exe" "%PAGE%" & exit /b)
start "" msedge "%PAGE%"
