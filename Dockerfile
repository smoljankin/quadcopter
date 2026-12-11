FROM eclipse-temurin:17-jre

# Віртуальний екран Xvfb, бібліотеки X11 і програмний OpenGL (Mesa) для P3D
RUN apt-get update && apt-get install -y --no-install-recommends \
        xvfb xauth \
        libx11-6 libxext6 libxrender1 libxtst6 libxi6 libxrandr2 \
        libxcursor1 libxinerama1 libxxf86vm1 libxfixes3 \
        libgl1 libglx-mesa0 libgl1-mesa-dri libglu1-mesa \
        fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY app/ /app/

# Прибираємо Windows-переноси рядків і робимо скрипт виконуваним
RUN sed -i 's/\r$//' /app/quadcopter_sim && chmod +x /app/quadcopter_sim

# Програмний рендер OpenGL
ENV LIBGL_ALWAYS_SOFTWARE=1

# Є DISPLAY — показуємо вікно, немає — працюємо на віртуальному екрані
CMD ["sh", "-c", "if [ -n \"$DISPLAY\" ]; then ./quadcopter_sim; else xvfb-run -a -s '-screen 0 1280x720x24' ./quadcopter_sim; fi"]
