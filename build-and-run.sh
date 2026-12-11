#!/usr/bin/env bash
# Збирає (якщо треба) і запускає симулятор у Docker на Linux.
# Використання:  bash build-and-run.sh         — програмний рендер OpenGL
#                bash build-and-run.sh --gpu   — через відеокарту (Intel/AMD)
set -e
cd "$(dirname "$0")"

if ! command -v docker >/dev/null 2>&1; then
    echo "Docker не встановлено. Встановіть: sudo apt install docker.io"
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    echo "Docker не запущений або немає прав."
    echo "Виконайте: sudo systemctl start docker && sudo usermod -aG docker \$USER (потім перелогіньтесь)"
    exit 1
fi

if ! docker image inspect quadcopter >/dev/null 2>&1; then
    echo "Образ quadcopter не знайдено. Збірка, перший раз 3-5 хвилин..."
    docker build -t quadcopter .
fi

# Дозволяємо контейнеру показувати вікна на екрані
if command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null
    trap 'xhost -local:docker >/dev/null' EXIT
else
    echo "Попередження: xhost не знайдено (sudo apt install x11-xserver-utils)"
fi

EXTRA=()
if [ "$1" = "--gpu" ] && [ -e /dev/dri ]; then
    EXTRA+=(--device /dev/dri -e LIBGL_ALWAYS_SOFTWARE=0)
fi
# Arduino: передаємо в контейнер усі підключені послідовні порти
for p in /dev/ttyUSB* /dev/ttyACM*; do
    [ -e "$p" ] && EXTRA+=(--device "$p")
done

echo "Запуск симулятора..."
docker run --rm \
    -e DISPLAY="${DISPLAY:-:0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    "${EXTRA[@]}" \
    quadcopter
