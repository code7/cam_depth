@echo off
rem 双击启动授权签发工具（优先无控制台窗口的 pythonw）
cd /d "%~dp0.."
where pythonw >nul 2>nul
if %errorlevel%==0 (
    start "" pythonw tools\license_gui.py
) else (
    python tools\license_gui.py
)
