@echo off
rem Upload Puuvilla hand firmware (bin folder) to the board. Option: 보드에_올리기.bat COM25
chcp 65001 >nul
cd /d "%~dp0"

where python >nul 2>nul || (
  echo [ERROR] python not found. Install Python 3.10+ ^(check "Add python.exe to PATH"^) and run again.
  pause
  exit /b 1
)

python -c "import esptool, serial" >nul 2>nul || (
  echo Installing esptool, pyserial...
  python -m pip install esptool pyserial || (
    echo [ERROR] pip install failed
    pause
    exit /b 1
  )
)

python -X utf8 upload_board.py %*
pause
