@echo off
setlocal EnableDelayedExpansion
set EMPTY=0
cd /d "%~dp0"
rem ============================================================================
rem  MENU NAP FIRMWARE STM32 (ST-Link). Moi muc goi DUNG 1 PlatformIO env.
rem  Moi firmware deu co Universal Telemetry: Web Monitor tren Mac tu nhan dien.
rem ============================================================================
set PIO=pio
where pio >nul 2>nul || set PIO="%USERPROFILE%\.platformio\penv\Scripts\platformio.exe"
if not exist "%USERPROFILE%\.platformio\penv\Scripts\platformio.exe" (
  where pio >nul 2>nul || (
    echo [LOI] Chua cai PlatformIO. Cai extension PlatformIO IDE trong VS Code roi chay lai.
    pause & exit /b 1
  )
)

:menu
cls
echo ==============================================================
echo   NAP FIRMWARE XE STM32  ^(cam ST-Link vao xe truoc^)
echo ==============================================================
echo    1. Lo trinh tu dong             ^(test_static_route^)
echo    2. Dieu khien thu cong qua Web  ^(dieu_khien_web^)
echo    3. Kiem tra toan bo linh kien   ^(test_all^)
echo    4. Kiem tra encoder             ^(test_encoder^)
echo    5. Kiem tra dong co PI          ^(test_motor_pi^)
echo    6. Kiem tra MPU6050             ^(test_mpu^)
echo    7. Kiem tra 4 VL53L0X           ^(test_vl53^)
echo    8. Kiem tra encoder + VL53      ^(test_vl53_encoder^)
echo    9. Kiem tra khoang cach         ^(test_distance^)
echo   10. Firmware thi dau cu: hybrid  ^(hybrid_2laps^)
echo   11. Firmware thi dau cu: xe_full ^(xe_full^)
echo   12. Kiem tra LED                 ^(test_led^)
echo   13. Firmware mau cho code moi    ^(auto - src/firmware_mau.cpp^)
echo    0. Thoat
echo --------------------------------------------------------------
set "CHON="
set /p CHON=Chon so roi Enter:
set "ENV="
if not defined CHON (
  set /a EMPTY+=1
  if !EMPTY! GEQ 3 exit /b 1
  goto menu
)
set EMPTY=0
if "%CHON%"=="1"  set ENV=test_static_route
if "%CHON%"=="2"  set ENV=dieu_khien_web
if "%CHON%"=="3"  set ENV=test_all
if "%CHON%"=="4"  set ENV=test_encoder
if "%CHON%"=="5"  set ENV=test_motor_pi
if "%CHON%"=="6"  set ENV=test_mpu
if "%CHON%"=="7"  set ENV=test_vl53
if "%CHON%"=="8"  set ENV=test_vl53_encoder
if "%CHON%"=="9"  set ENV=test_distance
if "%CHON%"=="10" set ENV=hybrid_2laps
if "%CHON%"=="11" set ENV=xe_full
if "%CHON%"=="12" set ENV=test_led
if "%CHON%"=="13" set ENV=auto
if "%CHON%"=="0" exit /b 0
if not defined ENV (
  echo Lua chon "%CHON%" khong hop le.
  pause & goto menu
)

echo.
echo Ban chon: %CHON%  -^>  env %ENV%
if "%ENV%"=="xe_full" echo [CHU Y] xe_full dung trang flash 63 lam EEPROM: ban do da luu cua test_static_route se bi mat ^(va nguoc lai^).
if "%ENV%"=="test_static_route" echo [CHU Y] Ban do luot cuoi nam o trang flash 62-63, nap lai test_static_route KHONG xoa no. Nap firmware khac co the ghi de.
set "OK="
set /p OK=Nap env %ENV% xuong xe? (Y/N):
if /i not "%OK%"=="Y" goto menu

echo.
echo ===== [1/2] DANG BIEN DICH %ENV% ... =====
%PIO% run -e %ENV%
if errorlevel 1 (
  echo.
  echo [THAT BAI] Bien dich loi: xem dong "error:" phia tren ^(loi code, thieu thu vien, vuot flash^).
  echo Chua nap gi xuong xe.
  pause & goto menu
)
echo.
echo ===== [2/2] DANG NAP %ENV% QUA ST-LINK ... =====
%PIO% run -e %ENV% -t upload
if errorlevel 1 (
  echo.
  echo [THAT BAI] Nap loi. Kiem tra: ST-Link da cam va nhan driver chua, day SWDIO/SWCLK/GND/3V3,
  echo            xe da bat nguon chua, co chuong trinh khac ^(STM32CubeProgrammer^) dang giu ST-Link khong.
  pause & goto menu
)
echo.
echo [THANH CONG] Da nap %ENV%. De xe dung yen ~2 s ^(hieu chuan gyro^).
echo Tren MacBook: mo MO_WEB_MAC.command, bam Ket noi BLE. Web tu hien ten firmware dang chay.
pause
goto menu
