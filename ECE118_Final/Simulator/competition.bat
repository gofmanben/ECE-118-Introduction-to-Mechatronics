@echo off
setlocal
cd /d "%~dp0"
where gcc >nul 2>nul
if errorlevel 1 (
    echo ERROR: MinGW-w64 GCC not found in PATH.
    pause
    exit /b 1
)
echo Building independent competition controller DLLs...
gcc -std=c11 -Wall -Wextra -Werror -O2 -DSIM_HOST -DENABLE_COMPETITION_MODE=1 -shared ^
    -ISimulatorSupport -I"..\ECE118_Final.X" -I"..\ECE118_Final.X\Logger" ^
    -o sim_robot1.dll ^
    SimHost.c ^
    "..\ECE118_Final.X\Navigation.c" ^
    "..\ECE118_Final.X\TapeSensor.c" ^
    "..\ECE118_Final.X\Opponent.c" ^
    "..\ECE118_Final.X\BeaconDetector.c" ^
    "..\ECE118_Final.X\Tower.c"
if errorlevel 1 (
    echo ERROR: Competition DLL build failed.
    pause
    exit /b 1
)
copy /y sim_robot1.dll sim_robot2.dll >nul
if errorlevel 1 (
    echo ERROR: Could not create independent second DLL.
    pause
    exit /b 1
)
echo Competition DLLs built. Starting two-robot competition...
python competition.py
if errorlevel 1 echo ERROR: competition.py failed.
pause
endlocal
