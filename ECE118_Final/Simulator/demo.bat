@echo off
setlocal
cd /d "%~dp0"
where gcc >nul 2>nul
if errorlevel 1 (
    echo ERROR: MinGW-w64 GCC not found in PATH.
    pause
    exit /b 1
)
echo Building simple line simulator DLL...
gcc -std=c11 -Wall -Wextra -Werror -O2 -DSIM_HOST -shared ^
    -ISimulatorSupport -I"..\ECE118_Final.X" -I"..\ECE118_Final.X\Logger" ^
    -o sim_robot.dll ^
    SimHost.c ^
    "..\ECE118_Final.X\Navigation.c" ^
    "..\ECE118_Final.X\TapeSensor.c" ^
    "..\ECE118_Final.X\Opponent.c" ^
    "..\ECE118_Final.X\BeaconDetector.c" ^
    "..\ECE118_Final.X\Tower.c"
if errorlevel 1 (
    echo ERROR: DLL build failed.
    pause
    exit /b 1
)
echo Windows DLL build successful.
python demo.py
if errorlevel 1 echo ERROR: demo.py exited with an error.
pause
endlocal
