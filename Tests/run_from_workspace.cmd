@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2017\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
cl /nologo /W4 /I PMC_Real_CAN1\Core\Inc PMC_Real_CAN1\Tests\green_power_can1_test.c PMC_Real_CAN1\Core\Src\green_power_can1.c /FoPMC_Real_CAN1\Tests\build\ /FePMC_Real_CAN1\Tests\build\green_power_can1_test.exe
if not "%errorlevel%"=="0" exit /b 1
PMC_Real_CAN1\Tests\build\green_power_can1_test.exe
exit /b %errorlevel%
