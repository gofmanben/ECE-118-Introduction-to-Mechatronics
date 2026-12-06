@echo off
rem Clean generated simulator and MPLAB X build files; preserve sources and scenes.
rem Continue if a generated file or folder is locked.

setlocal
pushd "%~dp0" || exit /b 1

rem Remove Python bytecode cache.
if exist "__pycache__\" (
    rmdir /s /q "__pycache__" >nul 2>nul
    if exist "__pycache__\" echo [CLEAN] Could not remove: __pycache__
)

rem Remove generated simulator controller DLLs.
for %%F in (sim_robot.dll sim_robot1.dll sim_robot2.dll) do (
    if exist "%%F" (
        del /f /q "%%F" >nul 2>nul
        if exist "%%F" echo [CLEAN] Could not remove: %%F
    )
)

rem Remove MPLAB X build artifacts; do not delete project sources.
for %%D in (build dist .generated_files) do (
    if exist "..\ECE118_Final.X\%%D\" (
        rmdir /s /q "..\ECE118_Final.X\%%D" >nul 2>nul
        if exist "..\ECE118_Final.X\%%D\" (
            echo [CLEAN] Could not remove: ..\ECE118_Final.X\%%D
        ) else (
            echo [CLEAN] Removed: ..\ECE118_Final.X\%%D
        )
    )
)

popd
endlocal
exit /b 0
