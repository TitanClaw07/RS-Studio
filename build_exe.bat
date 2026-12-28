@echo off
setlocal
cd /d "%~dp0"
set "TEMP=%~dp0_build_tmp"
set "TMP=%~dp0_build_tmp"
set "PYINSTALLER_CONFIG_DIR=%~dp0_build_tmp\cfg"
if not exist "%TEMP%" mkdir "%TEMP%"

"..\.venv\Scripts\python.exe" -m PyInstaller --noconfirm --clean --onedir --windowed ^
    --name RSStudio ^
    --distpath "..\RS_Studio_Dist" ^
    --workpath "%TEMP%\work" ^
    --specpath "%TEMP%" ^
    --add-data "%~dp0lib;lib" ^
    --hidden-import can.interfaces.pcan ^
    --hidden-import can.interfaces.gs_usb ^
    --collect-submodules can.interfaces ^
    --exclude-module matplotlib --exclude-module numpy --exclude-module pandas ^
    --exclude-module PyQt5 --exclude-module PySide2 ^
    rs_studio.py

if errorlevel 1 (
    echo [FAIL] PyInstaller build failed!
    exit /b 1
)

echo [OK] Build finished: ..\RS_Studio_Dist\RSStudio\RSStudio.exe
endlocal
