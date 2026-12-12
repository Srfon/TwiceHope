@echo off
if "%~1"=="" (
    echo Usage: %~nx0 --pi PI_IPV4_ADDRESS [--pi-port PORT]
    exit /b 2
)
start "" pyw.exe -3 "%~dp0save_lidar_log_pc.py" %*
