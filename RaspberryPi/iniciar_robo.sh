#!/usr/bin/env bash

# Inicializa o MediaMTX, a transmissão de vídeo e o servidor Flask.

PASTA_ROBO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PASTA_MEDIAMTX="${PASTA_MEDIAMTX:-$HOME/webrtc-server}"

CAMERA="${CAMERA:-/dev/video0}"
ARDUINO="${ARDUINO_PORTA:-/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0}"

FPS=15
LOGS="$PASTA_ROBO/logs"

mkdir -p "$LOGS"

# Encerra os processos iniciados pelo script.
encerrar() {
    trap "" INT TERM
    echo "[ROVER] Encerrando serviços..."

    kill -TERM 0 2>/dev/null
    wait 2>/dev/null

    exit 0
}

trap encerrar INT TERM

# Reinicia o processo após uma falha e aguarda dispositivos desconectados.
manter_rodando() {
    local nome="$1"
    local precisa="$2"
    shift 2

    while true; do
        if [ -n "$precisa" ] && [ ! -e "$precisa" ]; then
            echo "[$nome] Aguardando $precisa" | tee -a "$LOGS/$nome.log"
            sleep 3
            continue
        fi

        echo "[$nome] Iniciando ($(date +%H:%M:%S))" | tee -a "$LOGS/$nome.log"

        "$@" >>"$LOGS/$nome.log" 2>&1

        echo "[$nome] Encerrado (código $?); reiniciando em 3 s" \
            | tee -a "$LOGS/$nome.log"

        sleep 3
    done
}

# Evita conflitos entre instâncias dos serviços.
for prog in mediamtx "ffmpeg -f v4l2" "flask --app servidor_rasp"; do
    if pgrep -f "$prog" >/dev/null; then
        echo "[ROVER] '$prog' já está rodando."
        exit 1
    fi
done

echo "[ROVER] IP: $(hostname -I | awk '{print $1}')"

# Servidor de vídeo RTSP/WebRTC.
(
    cd "$PASTA_MEDIAMTX" &&
    manter_rodando mediamtx "" ./mediamtx
) &

sleep 2

# Captura e codificação H.264 com baixa latência.
manter_rodando camera "$CAMERA" \
    ffmpeg -hide_banner -loglevel warning \
    -f v4l2 \
    -input_format yuyv422 \
    -video_size 640x480 \
    -framerate "$FPS" \
    -i "$CAMERA" \
    -c:v libx264 \
    -preset ultrafast \
    -tune zerolatency \
    -profile:v baseline \
    -pix_fmt yuv420p \
    -g "$FPS" \
    -keyint_min "$FPS" \
    -sc_threshold 0 \
    -bf 0 \
    -x264-params slices=1:sliced-threads=0:repeat-headers=1 \
    -b:v 1000k \
    -maxrate 1000k \
    -bufsize 500k \
    -f rtsp rtsp://localhost:8554/cam &

# Servidor de comandos e telemetria.
(
    cd "$PASTA_ROBO" &&
    ARDUINO_PORTA="$ARDUINO" manter_rodando flask "$ARDUINO" \
        flask --app servidor_rasp run --host 0.0.0.0 --port 5000
) &

echo "[ROVER] Serviços iniciados."
echo "[ROVER] Logs disponíveis em $LOGS"

wait