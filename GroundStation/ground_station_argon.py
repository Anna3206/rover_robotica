import os
import asyncio
import cv2
import aiohttp
from aiohttp import web
import numpy as np
from aiortc import RTCPeerConnection, RTCSessionDescription
from ultralytics import YOLO
from whip_relay import WhipRelay
import config_gs
import mqtt_gs
import fluxo_gs
import telemetria_rasp
import time

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
HTML_PATH = os.path.join(BASE_DIR, 'index.html')
MODEL_PATH = os.path.join(BASE_DIR, 'weights.pt')
CONFIG_PATH = os.path.join(BASE_DIR, 'config.json')

# Configuração e endereços de comunicação

# Sem servidor configurado, MQTT e relay ficam desativados.
CONFIG, PROBLEMA_RELAY = config_gs.carregar(CONFIG_PATH)

RASP_IP = CONFIG["rasp_ip"]
WHEP_URL = f"http://{RASP_IP}:8889/cam/whep"
FLASK_RASP_URL = f"http://{RASP_IP}:5000/comando"
TELEMETRIA_RASP_URL = f"http://{RASP_IP}:5000/telemetria"

camera_matrix = np.array([
    [1000.21288, 0., 630.212283],
    [0., 1003.48995, 354.655293],
    [0., 0., 1.]
], dtype=np.float32)

dist_coeffs = np.array([
    0.03185527, -0.02429026, -0.00249957, -0.00346821, 0.00906393
], dtype=np.float32)

model = YOLO(MODEL_PATH)

# Estado da interface e parâmetros do YOLO
latest_jpeg = None
ultima_peca_detectada = "Nenhuma"

YOLO_INTERVALO = 0.2
YOLO_TIMEOUT_TELEMETRIA = 0.5

situacao_yolo = None
ultima_telemetria_yolo = 0.0

telemetry_data = {
    "modo": "Manual",
    "comunicacao": "Offline",
    "tag_alvo": "Aguardando...",
    "amostra_detectada": "Nenhuma",
    "imu": "—",
    "relay": PROBLEMA_RELAY or "Iniciando",
    "mqtt": PROBLEMA_RELAY or "Iniciando",
    "estado": "IDLE",
    "deteccao_publicada": "—",
    "com_artefato": False,  # Indica que o rover está transportando uma amostra.
    **telemetria_rasp.painel(None),
}


telemetria_mqtt = None


MAPA_COMANDOS_MANUAIS = {
    "W": "LOCOMOCAO_FRENTE",
    "S": "LOCOMOCAO_RE",
    "A": "LOCOMOCAO_ESQUERDA",
    "D": "LOCOMOCAO_DIREITA",
    "1": "GARRA_SERVO_1_ANTI_HORARIO",
    "2": "GARRA_SERVO_1_HORARIO",
    "4": "GARRA_SERVO_2_ANTI_HORARIO",
    "3": "GARRA_SERVO_2_HORARIO",
    "5": "GARRA_SERVO_3_ANTI_HORARIO",
    "6": "GARRA_SERVO_3_HORARIO",
    "7": "GARRA_SERVO_4_ANTI_HORARIO",
    "8": "GARRA_SERVO_4_HORARIO",
}

# Comunicação HTTP com o Raspberry Pi
_sessao_rasp = None

def sessao_rasp():
    """Reutiliza a sessão HTTP para reduzir a latência dos comandos."""
    global _sessao_rasp
    if _sessao_rasp is None or _sessao_rasp.closed:
        _sessao_rasp = aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=1.0))
    return _sessao_rasp

# O Raspberry mantém o estado da missão; a GS replica esse estado.
sincronia = fluxo_gs.Sincronia()

def aplicar_situacao(sit):
    """Atualiza o modo e o estado na interface e no MQTT."""
    if not sit:
        return
    telemetry_data["modo"] = fluxo_gs.modo_tela(sit["modo"])
    telemetry_data["estado"] = sit["estado"]
    telemetry_data["com_artefato"] = sit.get("com_artefato", False)
    if telemetria_mqtt:
        telemetria_mqtt.com_artefato = bool(sit.get("com_artefato"))
        telemetria_mqtt.definir_modo(fluxo_gs.modo_contrato(sit["modo"]))
        telemetria_mqtt.definir_estado(sit["estado"])

async def _pedir(payload, silencioso=False):
    """Envia um comando HTTP e retorna a resposta do Raspberry."""
    corpo = None
    try:
        async with sessao_rasp().post(FLASK_RASP_URL, json=payload) as resp:
            if resp.status == 200:
                corpo = await resp.json()
                if not silencioso:
                    print(f"[FLASK RASP OK] Enviado: {payload}")
            else:
                print(f"[FLASK RASP ERRO] HTTP {resp.status}: {payload}")
    except Exception as e:
        print(f"[FLASK RASP OFFLINE] Não foi possível enviar {payload}: {type(e).__name__} {e}")
    aplicar_situacao(sincronia.resposta(corpo))
    return corpo

def pedir_rasp(payload, silencioso=False):
    """Registra o pedido pendente e agenda seu envio."""
    sincronia.antes_de_pedir()
    return asyncio.create_task(_pedir(payload, silencioso))

_trava_modo = asyncio.Lock()

def pedir_modo(comando):
    """Agenda uma troca de modo."""
    sincronia.antes_de_pedir()
    return asyncio.create_task(trocar_modo(comando))

async def trocar_modo(comando):
    """Serializa as trocas de modo e aguarda a confirmação do Raspberry."""
    async with _trava_modo:
        ok = await _pedir({"tipo": "modo", "comando": comando})
        if not ok:
            if telemetria_mqtt:
                telemetria_mqtt.definir_modo("MANUAL")
            print(f"[MODO] A Rasp não confirmou '{comando}': declarado MANUAL ao servidor")

async def ler_telemetria_rasp():
    """Consulta a telemetria a cada 0,2 s e mantém o sinal de vida da GS."""
    global situacao_yolo, ultima_telemetria_yolo
    n = 0
    while True:
        try:
            async with sessao_rasp().get(TELEMETRIA_RASP_URL) as resp:
                resposta = await resp.json() if resp.status == 200 else None
        except Exception:
            resposta = None
        if isinstance(resposta, dict) and "estado_versao" in resposta:
            situacao_yolo = (
                resposta.get("sessao"),
                resposta.get("estado_versao"),
                resposta.get("estado"),
                resposta.get("com_artefato", False)
            )
            ultima_telemetria_yolo = time.monotonic()
        else:
            situacao_yolo = None
            ultima_telemetria_yolo = 0.0
        telemetry_data.update(telemetria_rasp.painel(resposta))
        aplicar_situacao(sincronia.leitura(resposta))
        n += 1
        if telemetria_mqtt:
            telemetry_data["mqtt"] = telemetria_mqtt.situacao
            if n % 5 == 0:
                telemetria_mqtt.bateria(telemetry_data["bateria_v"])
        await asyncio.sleep(0.2)

# Recepção de vídeo e inferência YOLO
async def webrtc_yolo_worker():
    while True:
        pc = RTCPeerConnection()
        stop_event = asyncio.Event()

        @pc.on("track")
        def on_track(track):
            if track.kind == "video":
                asyncio.ensure_future(process_track(track, stop_event))

        pc.addTransceiver("video", direction="recvonly")
        offer = await pc.createOffer()
        await pc.setLocalDescription(offer)

        try:
            print(f"[WebRTC] Conectando ao Raspberry Pi em {WHEP_URL}...")
            timeout_cfg = aiohttp.ClientTimeout(total=10)
            async with aiohttp.ClientSession(timeout=timeout_cfg) as session:
                async with session.post(
                    WHEP_URL,
                    data=pc.localDescription.sdp,
                    headers={"Content-Type": "application/sdp"}
                ) as resp:
                    if resp.status not in (200, 201):
                        print(f"[WebRTC] Erro HTTP {resp.status}. Tentando novamente em 3s...")
                        await pc.close()
                        await asyncio.sleep(3)
                        continue
                    answer_sdp = await resp.text()

            await pc.setRemoteDescription(RTCSessionDescription(sdp=answer_sdp, type="answer"))
            print("[WebRTC] Vídeo conectado!")
            print("[YOLO] Aguardando BUSCA_ARTEFATO...")
            telemetry_data["comunicacao"] = "Online"
            await stop_event.wait()
        except Exception as e:
            print(f"[WebRTC] Falha na conexão ({type(e).__name__}): {e}. Reconectando em 3s...")
            telemetry_data["comunicacao"] = "Offline"
        finally:
            await pc.close()
            await asyncio.sleep(3)


def yolo_ativo():
    return (
        situacao_yolo is not None
        and situacao_yolo[2] == "BUSCA_ARTEFATO"
        and not situacao_yolo[3]
        and telemetry_data["estado"] == "BUSCA_ARTEFATO"
        and time.monotonic() - ultima_telemetria_yolo
            <= YOLO_TIMEOUT_TELEMETRIA
    )


def executar_yolo(img):
    """Executa a inferência e seleciona a detecção de maior confiança."""

    results = model(img, stream=False, conf=0.4, verbose=False)

    detected_labels = []
    raw_names = []
    melhor = (None, 0.0)
    img_processada = img

    for r in results:
        img_processada = r.plot()

        for box in r.boxes:
            cls_id = int(box.cls[0])
            conf = float(box.conf[0])
            name = model.names[cls_id]

            raw_names.append(name)
            detected_labels.append(f"{name} ({conf:.2f})")

            if conf > melhor[1]:
                melhor = (name, conf)

    return img_processada, detected_labels, raw_names, melhor


async def process_track(track, stop_event):
    global latest_jpeg, ultima_peca_detectada

    tarefa_yolo = None
    situacao_inferencia = None
    proximo_yolo = 0.0
    ativo_anterior = False

    try:
        while not stop_event.is_set():


            frame = await track.recv()
            img_raw = frame.to_ndarray(format="bgr24")

            img = cv2.undistort(
                img_raw, camera_matrix, dist_coeffs
            )

            agora = time.monotonic()
            ativo = yolo_ativo()

            # Registra mudanças na ativação do YOLO.
            if ativo != ativo_anterior:
                if ativo:
                    print("[YOLO] ATIVADO - BUSCA_ARTEFATO")
                    proximo_yolo = 0.0
                else:
                    print("[YOLO] DESATIVADO")
                    telemetry_data["amostra_detectada"] = "Nenhuma"
                    ultima_peca_detectada = "Nenhuma"

                ativo_anterior = ativo


            if tarefa_yolo is not None and tarefa_yolo.done():
                try:
                    resultado = tarefa_yolo.result()

                    # Ignora inferências iniciadas em outra versão do estado.
                    if ativo and situacao_inferencia == situacao_yolo:
                        img_yolo, labels, nomes, melhor = resultado
                        img = img_yolo

                        if labels:
                            telemetry_data["amostra_detectada"] = labels[0]
                            ultima_peca_detectada = nomes[0]
                        else:
                            telemetry_data["amostra_detectada"] = "Nenhuma"
                            ultima_peca_detectada = "Nenhuma"

                        # Confirma a detecção pelos critérios do MQTT.
                        if telemetria_mqtt and telemetria_mqtt.deteccao(*melhor):
                            d = telemetria_mqtt.ultima_deteccao

                            telemetry_data["estado"] = telemetria_mqtt.estado

                            telemetry_data["deteccao_publicada"] = (
                                f"{d['artifact']} ({d['conf']:.2f})"
                            )

                            print(f"[YOLO] Artefato encontrado: {d}")

                            pedir_rasp({
                                "tipo": "estado",
                                "comando": "ARTEFATO_ENCONTRADO"
                            })

                except Exception as e:
                    print(f"[YOLO] Erro na inferencia: {e}")

                tarefa_yolo = None

            # Executa apenas uma inferência por vez.
            if (
                yolo_ativo()
                and tarefa_yolo is None
                and agora >= proximo_yolo
            ):
                situacao_inferencia = situacao_yolo

                tarefa_yolo = asyncio.create_task(
                    asyncio.to_thread(executar_yolo, img.copy())
                )

                proximo_yolo = agora + YOLO_INTERVALO

            # Mira central da câmera.
            h, w, _ = img.shape
            cx, cy = w // 2, h // 2

            cv2.line(
                img, (cx - 20, cy), (cx + 20, cy),
                (220, 220, 220), 1
            )

            cv2.line(
                img, (cx, cy - 20), (cx, cy + 20),
                (220, 220, 220), 1
            )

            # Atualiza o vídeo mesmo com o YOLO desativado.
            ret, buffer = cv2.imencode(
                '.jpg', img,
                [int(cv2.IMWRITE_JPEG_QUALITY), 85]
            )

            if ret:
                latest_jpeg = buffer.tobytes()

    except Exception as e:
        print(f"[WebRTC] Stream encerrado: {e}")

    finally:
        telemetry_data["comunicacao"] = "Offline"
        telemetry_data["amostra_detectada"] = "Nenhuma"
        ultima_peca_detectada = "Nenhuma"

        # Finaliza a inferência antes de reconectar.
        if tarefa_yolo is not None:
            try:
                await tarefa_yolo
            except Exception:
                pass

        stop_event.set()

# Relay de vídeo para a competição
# Encaminha H.264 via WHIP sem recodificar.

def criar_relay():
    if PROBLEMA_RELAY:
        print(f"[RELAY] {PROBLEMA_RELAY}")
        return None
    fonte, whip = config_gs.urls(CONFIG)
    print(f"[RELAY] {fonte} -> {whip}")

    def status(texto):
        telemetry_data["relay"] = texto
    return WhipRelay(fonte, whip, CONFIG["equipe"], CONFIG["senha"], on_status=status)

async def get_config(request):
    """Disponibiliza ao navegador a configuração pública da câmera."""
    return web.json_response({"servidor": CONFIG["servidor"], "equipe": CONFIG["equipe"]})

# Rotas da interface web
async def index(request):
    return web.FileResponse(HTML_PATH)

async def video_feed(request):
    response = web.StreamResponse(
        status=200,
        reason='OK',
        headers={'Content-Type': 'multipart/x-mixed-replace; boundary=frame'}
    )
    await response.prepare(request)
    try:
        while True:
            if latest_jpeg is not None:
                await response.write(
                    b'--frame\r\n'
                    b'Content-Type: image/jpeg\r\n\r\n' + latest_jpeg + b'\r\n'
                )
            await asyncio.sleep(0.03)
    except Exception:
        pass
    return response

async def get_telemetry(request):
    return web.json_response(telemetry_data)

async def receive_command(request):
    data = await request.json()
    tipo = data.get("tipo")
    comando = data.get("comando")

    if tipo == "emergencia":
        print("[EMERGÊNCIA] PARADA IMEDIATA ACIONADA!")
        pedir_rasp({"tipo": "emergencia", "comando": "STOP"})
        return web.json_response({"status": "emergencia_acionada"})

    if tipo == "modo":
        telemetry_data["modo"] = comando
        print(f"[MODO ALTERADO] -> {comando}")
        pedir_modo(comando)
        return web.json_response({"status": "ok", "modo": comando})

    if tipo == "estado":
        if comando not in mqtt_gs.ESTADOS:
            return web.json_response({"status": "erro", "motivo": f"estado invalido: {comando}"}, status=400)
        telemetry_data["estado"] = comando
        if comando == "ARTEFATO_ENCONTRADO":
            telemetry_data["deteccao_publicada"] = "aguardando YOLO..."
        if telemetria_mqtt:
            telemetria_mqtt.definir_estado(comando)
        pedir_rasp({"tipo": "estado", "comando": comando})
        print(f"[ESTADO] -> {comando}")
        return web.json_response({"status": "ok", "estado": comando})

    if tipo == "evento":
        if comando not in ("coletado", "nao_coletado", "descarregado"):
            return web.json_response({"status": "erro", "motivo": f"evento invalido: {comando}"}, status=400)
        pedir_rasp({"tipo": "evento", "comando": comando})
        print(f"[EVENTO] {comando}")
        return web.json_response({"status": "ok", "evento": comando})

    if tipo == "velocidade":
        valor = fluxo_gs.velocidade_valida(data.get("valor"))
        if valor is None:
            return web.json_response({"status": "erro", "motivo":
                                      f"velocidade deve ser inteiro de {fluxo_gs.VEL_MIN} a {fluxo_gs.VEL_MAX}"},
                                     status=400)
        pedir_rasp({"tipo": "velocidade", "valor": valor})
        print(f"[VELOCIDADE] -> {valor} contagens/s")
        return web.json_response({"status": "ok", "velocidade": valor})

    if tipo == "manual":
        if telemetry_data["modo"] != "Manual":
            return web.json_response({"status": "ignorado", "motivo": "Modo Automático ativo"})

        acao = MAPA_COMANDOS_MANUAIS.get(comando, comando)
        movimento = acao.startswith("LOCOMOCAO_")
        if not movimento:
            print(f"[COMANDO MANUAL] Tecla: {comando} -> {acao}")
        pedir_rasp({
            "tipo": "manual",
            "tecla": comando,
            "acao": acao
        }, silencioso=movimento)
        return web.json_response({"status": "ok", "tecla": comando, "acao": acao})

    return web.json_response({"status": "erro"}, status=400)

# Recebe o identificador da AprilTag e informa a última detecção.
async def apriltag_request_from_rasp(request):
    try:
        data = await request.json()
        tag_id = data.get("tag_id", "??")
    except Exception:
        tag_id = request.query.get("tag_id", "??")

    telemetry_data["tag_alvo"] = f"ID {tag_id}"
    if telemetria_mqtt and str(tag_id).isdigit():
        telemetria_mqtt.tag_alvo = int(tag_id)
    print(f"[APRILTAG RASP] Tag ID {tag_id} recebida! Respondendo peça YOLO: {ultima_peca_detectada}")

    return web.json_response({
        "status": "ok",
        "tag_id": tag_id,
        "peca": ultima_peca_detectada,
        "detalhe": telemetry_data["amostra_detectada"]
    })

def criar_telemetria_mqtt():
    if PROBLEMA_RELAY:
        print(f"[MQTT] {PROBLEMA_RELAY}")
        return None
    porta = int(CONFIG.get("mqtt_porta", 1883))
    print(f"[MQTT] {CONFIG['servidor']}:{porta} como {CONFIG['equipe']} -> rover/{CONFIG['equipe']}/...")
    tel = mqtt_gs.TelemetriaMQTT(CONFIG["servidor"], CONFIG["equipe"], CONFIG["senha"], porta=porta)
    tel.definir_modo("MANUAL")
    tel.definir_estado("IDLE")
    tel.iniciar()
    return tel

async def start_background_tasks(app):
    global telemetria_mqtt
    telemetria_mqtt = criar_telemetria_mqtt()
    app['webrtc_task'] = asyncio.create_task(webrtc_yolo_worker())
    app['telemetria_task'] = asyncio.create_task(ler_telemetria_rasp())
    pedir_modo("Manual")  # Inicia a operação em modo manual.
    relay = criar_relay()
    app['relay_task'] = asyncio.create_task(relay.executar()) if relay else None

async def cleanup_background_tasks(app):
    if telemetria_mqtt:
        await asyncio.to_thread(telemetria_mqtt.parar)
    if _sessao_rasp is not None:
        await _sessao_rasp.close()
    for nome in ('webrtc_task', 'telemetria_task', 'relay_task'):
        tarefa = app[nome]
        if tarefa is None:
            continue
        tarefa.cancel()
        try:
            await tarefa
        except asyncio.CancelledError:
            pass

def create_app():
    app = web.Application()
    app.router.add_get('/', index)
    app.router.add_get('/video_feed', video_feed)
    app.router.add_get('/telemetry', get_telemetry)
    app.router.add_post('/cmd', receive_command)
    app.router.add_post('/apriltag', apriltag_request_from_rasp)
    app.router.add_get('/apriltag', apriltag_request_from_rasp)
    app.router.add_get('/config', get_config)

    app.on_startup.append(start_background_tasks)
    app.on_cleanup.append(cleanup_background_tasks)
    return app

if __name__ == '__main__':
    print("=====================================================")
    print(" GROUND STATION INICIADA! Abra no navegador do PC:")
    print("  -> http://localhost:8080")
    print(f" Envio ao servidor da competição: {PROBLEMA_RELAY or 'ligado'}")
    print("=====================================================")
    # Permite acesso às rotas pela rede local.
    web.run_app(create_app(), host='0.0.0.0', port=8080)
