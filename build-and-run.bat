@echo off
chcp 65001 >nul
cd /d "%~dp0"

echo Перевірка Docker...
docker version >nul 2>&1
if errorlevel 1 (
    echo Docker не запущений. Запустіть Docker Desktop і спробуйте знову.
    pause
    exit /b 1
)

docker image inspect quadcopter >nul 2>&1
if errorlevel 1 (
    echo Образ quadcopter не знайдено. Збірка, перший раз 3-5 хвилин...
    docker build -t quadcopter .
    if errorlevel 1 (
        echo Помилка збірки образу.
        pause
        exit /b 1
    )
)

if exist "%~dp0config.xlaunch" (
    tasklist /FI "IMAGENAME eq vcxsrv.exe" | find /I "vcxsrv.exe" >nul || start "" "%~dp0config.xlaunch"
    timeout /t 3 >nul
)

echo Запуск симулятора...
docker run --rm -e DISPLAY=host.docker.internal:0.0 quadcopter
pause
