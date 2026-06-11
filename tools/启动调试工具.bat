@echo off
chcp 65001 >nul
echo ========================================
echo   ESP32 FOC 电机调试工具 启动脚本
echo ========================================
echo.

cd /d "%~dp0"

REM 检查Python
python --version >nul 2>&1
if errorlevel 1 (
    echo [错误] 未找到Python，请先安装Python 3.7+
    echo 下载地址: https://www.python.org/downloads/
    pause
    exit /b 1
)

echo [1/3] 检查依赖包...
pip show pyserial >nul 2>&1
if errorlevel 1 (
    echo [提示] 正在安装 pyserial...
    pip install pyserial
)

pip show matplotlib >nul 2>&1
if errorlevel 1 (
    echo [提示] 正在安装 matplotlib...
    pip install matplotlib
)

pip show numpy >nul 2>&1
if errorlevel 1 (
    echo [提示] 正在安装 numpy...
    pip install numpy
)

echo [2/3] 依赖检查完成
echo.
echo [3/3] 启动调试工具...
echo.
python motor_debugger.py

if errorlevel 1 (
    echo.
    echo [错误] 程序启动失败
    pause
)
