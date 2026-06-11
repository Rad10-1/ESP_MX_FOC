@echo off
chcp 65001 >nul
echo ============================================================
echo   ESP32 MX FOC - GitHub 代码上传工具
echo ============================================================
echo.
cd /d "%~dp0"
python upload_to_github.py
echo.
echo.
if errorlevel 1 (
    echo 上传失败，请查看上方错误信息
) else (
    echo 上传完成！
)
pause
