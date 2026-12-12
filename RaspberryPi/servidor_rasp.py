"""Servidor HTTP, comunicação serial e navegação autônoma por AprilTags."""

import math
import os
import re
import threading
import time
import traceback
import unicodedata
import uuid

import serial
from flask import Flask, jsonify, request
from serial.tools import list_ports

# Identificadores USB de placas Arduino e conversores seriais.
ARDUINO_VID = (0x2341, 0x2A03, 0x1A86, 0x0403)
MOVIMENTOS = {"LOCOMOCAO_FRENTE", "LOCOMOCAO_RE", "LOCOMOCAO_ESQUERDA", "LOCOMOCAO_DIREITA"}
# Limites de pulso dos quatro servos, em microssegundos.
LIMITES_SERVO = [(1000, 2400), (1000, 2100), (700, 1700), (1500, 2100)]
PASSO_GRAUS = 10
ESTADOS = ("IDLE", "BUSCA", "NAVEGACAO", "BUSCA_ARTEFATO", "ARTEFATO_ENCONTRADO", "COLETA")
ESTADOS_AUTONOMOS = ("BUSCA", "NAVEGACAO", "BUSCA_ARTEFATO")
# Validade do comando manual e intervalo de renovação, em segundos.
SEGURAR = 0.2
REPETIR = 0.1
VELOCIDADE_INICIAL = 800
VEL_MIN, VEL_MAX = 400, 1200

# Distância de chegada (m) e tolerâncias de centralização (px).
RAIO_PARA = 0.65
DISTANCIA_SEGUE = 100
DISTANCIA_CENTRALIZA = 40
# Limites de idade da imagem e de ausência de contato com a GS (s).
QUADRO_VELHO = 1.0
SEM_GS = 0.5
TAG_FAMILIA = "tag25h9"
# Referências de velocidade em contagens/s.
VELOCIDADE_BUSCA = 600
VELOCIDADE_NAVEGACAO = 100
TAG_TAMANHO = 0.048
# Duração dos movimentos e pausas, em segundos.
PULSO_BUSCA = 0.3
PAUSA_BUSCA = 0.4
PULSO_GIRO_NAV = 0.1
PULSO_FRENTE_NAV = 2
PAUSA_GIRO_NAV = 0.05
PAUSA_TRANSICAO_BUSCA = 1.0
# Parâmetros intrínsecos da câmera: fx, fy, cx, cy.
CAMERA_PARAMS = [998.977449, 1001.35905, 635.360253, 350.799641]

# A autonomia lê o vídeo do MediaMTX sem disputar a câmera USB.
CAMERA_AUTONOMIA = os.environ.get("CAMERA_AUTONOMIA", "rtsp://127.0.0.1:8554/cam")

class VisaoAprilTag:
    """Detecta AprilTags em uma thread separada do controle."""

    def __init__(self, fonte=CAMERA_AUTONOMIA):
        self.fonte = fonte
        self.trava = threading.Lock()
        self.instante, self.largura, self.tags = None, 640, []
        self.thread = None

    def iniciar(self):
        if self.thread is None:

            self.thread = threading.Thread(target=self._laco, daemon=True, name="apriltag")
            self.thread.start()

    def ultimas(self):
        with self.trava:
            return self.instante, self.largura, list(self.tags)

    def _detectar(self, detector, cinza, instante, largura):
        """Detecta as tags e armazena o resultado mais recente."""
        try:
            tags = detector.detect(cinza, estimate_tag_pose=True, camera_params=CAMERA_PARAMS,
                                   tag_size=TAG_TAMANHO)
        except Exception as erro:
            print(f"AUTONOMIA: erro no detector ({type(erro).__name__}: {erro}); seguindo")
            return False
        with self.trava:
            self.instante, self.largura, self.tags = instante, largura, tags
        return True

    def _laco(self):
        try:
            import cv2
            from pupil_apriltags import Detector
        except ImportError as erro:
            print(f"AUTONOMIA SEM CAMERA: falta biblioteca ({erro}). Na Rasp: "
                  "pip install --break-system-packages pupil-apriltags opencv-python-headless")
            return

        detector = Detector(families=TAG_FAMILIA, nthreads=1, quad_decimate=1.0, quad_sigma=0.0,
                            refine_edges=1, decode_sharpening=0.25, debug=0)

        # Mantém apenas o quadro mais recente para reduzir atrasos.
        trava_q, chegou = threading.Lock(), threading.Event()
        novo = [None]

        def ler():
            while True:
                cap = cv2.VideoCapture(self.fonte)
                if not cap.isOpened():
                    print(f"AUTONOMIA: não abri a câmera {self.fonte}; tentando de novo em 2 s")
                    time.sleep(2)
                    continue
                while True:
                    ok, quadro = cap.read()
                    if not ok:
                        print("AUTONOMIA: a câmera parou; reabrindo")
                        break
                    with trava_q:
                        novo[0] = (time.time(), quadro)
                    chegou.set()
                cap.release()
                time.sleep(1)

        threading.Thread(target=ler, daemon=True, name="apriltag-camera").start()
        while True:
            chegou.wait(1.0)
            chegou.clear()
            with trava_q:
                item, novo[0] = novo[0], None
            if item is None:
                continue
            instante, quadro = item
            try:
                cinza = cv2.cvtColor(quadro, cv2.COLOR_BGR2GRAY)
            except Exception as erro:
                print(f"AUTONOMIA: quadro inválido ({erro})")
                continue
            self._detectar(detector, cinza, instante, quadro.shape[1])

def distancia_tag(tag):
    """Distância estimada em metros, com fator de correção empírico."""
    x, y, z = (float(v[0]) for v in tag.pose_t)
    return math.sqrt(x * x + y * y + z * z) / 2.0

def calcula_distancia_centro(tag, largura):
    """Deslocamento horizontal da tag em pixels; positivo à esquerda."""
    return largura / 2 - float(tag.center[0])

def descrever_tag(tag, largura):
    """Formata a leitura de uma tag para diagnóstico."""
    distancia = distancia_tag(tag)
    dx = calcula_distancia_centro(tag, largura)
    lado = "centro" if abs(dx) <= DISTANCIA_SEGUE else ("esquerda" if dx > 0 else "direita")
    if distancia < RAIO_PARA:
        acao = "CHEGOU (se for o alvo)"
    else:
        acao = "longe"
    return f"tag {tag.tag_id}: {distancia:.2f} m, {lado} ({dx:+.0f} px) -> {acao}"

def ver_tags():
    """Exibe as detecções sem movimentar o rover."""

    visao = VisaoAprilTag()
    visao.iniciar()
    print(f"Lendo {visao.fonte} (RAIO_PARA={RAIO_PARA} m). Ctrl+C sai.")
    inicio, contagem, ultimo = time.time(), 0, None
    while True:
        time.sleep(0.05)
        instante, largura, tags = visao.ultimas()
        if instante is None or instante == ultimo:
            continue
        ultimo, contagem = instante, contagem + 1
        cabeca = f"{contagem / (time.time() - inicio):4.1f} quadros/s, atraso {time.time() - instante:.2f} s |"
        print(cabeca, "; ".join(descrever_tag(t, largura) for t in tags) if tags else "nenhuma tag")

def sem_acento(texto):
    return unicodedata.normalize("NFKD", texto).encode("ascii", "ignore").decode("ascii")

class Ponte:
    """Gerencia a serial, os comandos e o estado da missão."""

    def __init__(self, porta_serial):
        self.serial = porta_serial
        self.trava = threading.Lock()
        self.movimento = None
        self.proxima_repeticao = 0.0
        self.pulsos = [1300, 2100, 1700, 2000]
        self.tel = None
        self.tel_em = None
        self.ultima_resposta = None
        self.resto = b""
        self.modo = "MANUAL"
        self.dist_cm = None
        self.velocidade = VELOCIDADE_INICIAL
        self.trava_estado = threading.RLock()
        self.estado = "IDLE"
        # A versão aumenta quando o modo ou estado muda.
        self.estado_versao = 0
        self.com_artefato = False
        self.sessao = uuid.uuid4().hex[:8]

        self.visao = VisaoAprilTag()
        self.modo_auto = "BUSCA"
        # A tag 0 identifica a área de descarga.
        self.coletados = [0]
        self.tag_alvo_id = None

        self.ultimo_quadro = None
        self.ultimo_contato_gs = None
        self._sem_gs = False
        self.fim_pulso_busca = None
        self.fim_pausa_busca = 0.0

    def mudar_estado(self, estado):
        """Atualiza o estado e sua versão para sincronização com a GS."""
        if estado not in ESTADOS:
            raise ValueError(f"estado fora do contrato: {estado!r}")
        with self.trava_estado:
            if estado == self.estado:
                return
            self.estado = estado
            self.estado_versao += 1
            if estado == "ARTEFATO_ENCONTRADO":
                self.movimento = None
                self.enviar("STOP")

    def situacao(self):
        with self.trava_estado:
            return {"estado": self.estado, "estado_versao": self.estado_versao, "modo": self.modo,
                    "com_artefato": self.com_artefato, "sessao": self.sessao}

    def _mudar_modo(self, texto):
        with self.trava_estado:
            self.movimento = None
            self.fim_pulso_busca = None
            self.fim_pausa_busca = 0.0
            if texto != self.modo:
                self.modo = texto
                self.estado_versao += 1
        self.enviar(f"MODO_{texto}")
        if texto == "AUTOMATICO" and self.estado == "IDLE":
            self.mudar_estado("BUSCA")

    def enviar(self, texto):
        with self.trava:
            self.serial.write((texto + "\n").encode())

    def comando(self, dados, agora):
        """Processa comandos HTTP e retorna o código e o corpo da resposta."""
        if not isinstance(dados, dict):
            return 400, {"status": "erro", "motivo": "o corpo precisa ser um JSON objeto"}
        tipo = dados.get("tipo")
        if tipo == "emergencia":
            with self.trava_estado:
                self._mudar_modo("MANUAL")
                self.parar()
            return 200, {"status": "recebido", "enviado": "STOP"}
        if tipo == "modo":
            texto = sem_acento(str(dados.get("comando", ""))).strip().upper()
            if texto not in ("MANUAL", "AUTOMATICO"):
                return 400, {"status": "erro", "motivo": "comando de modo deve ser Manual ou Automatico"}
            self._mudar_modo(texto)
            return 200, {"status": "recebido", "enviado": f"MODO_{texto}"}
        if tipo == "estado":
            estado = str(dados.get("comando", "")).strip().upper()
            if estado not in ESTADOS:
                return 400, {"status": "erro", "motivo": f"estado fora do contrato: {estado}"}
            self.mudar_estado(estado)
            return 200, {"status": "recebido", "enviado": estado}
        if tipo == "evento":
            evento = str(dados.get("comando", "")).strip().lower()
            with self.trava_estado:
                # Após a coleta, o destino passa a ser a tag 0.
                if evento == "coletado":
                    self.com_artefato = True
                    if self.tag_alvo_id is not None and self.tag_alvo_id not in self.coletados:
                        self.coletados.append(self.tag_alvo_id)
                    self.tag_alvo_id = 0
                    self._mudar_modo("AUTOMATICO")
                    self.mudar_estado("BUSCA")
                elif evento in ("nao_coletado", "descarregado"):
                    if evento == "nao_coletado" and self.tag_alvo_id is not None:
                        self.coletados.append(self.tag_alvo_id)
                    self.tag_alvo_id = None
                    self.com_artefato = False
                    self.mudar_estado("BUSCA")
                else:
                    return 400, {"status": "erro", "motivo": f"evento desconhecido: {evento}"}
            return 200, {"status": "recebido", "enviado": evento}
        if tipo == "velocidade":
            valor = dados.get("valor")
            if type(valor) is not int or not VEL_MIN <= valor <= VEL_MAX:
                return 400, {"status": "erro", "motivo": f"velocidade deve ser inteiro de {VEL_MIN} a {VEL_MAX}"}
            self.velocidade = valor
            self.enviar(f"VEL {valor}")
            return 200, {"status": "recebido", "enviado": f"VEL {valor}"}
        if tipo == "manual":
            acao = sem_acento(str(dados.get("acao", ""))).strip().upper()
            if acao in MOVIMENTOS:
                self.movimento = (acao, agora + SEGURAR)
                self.repetir(agora, forcar=True)
                return 200, {"status": "recebido", "enviado": acao}
            achou = re.fullmatch(r"GARRA_SERVO_([1-4])_(ANTI_)?HORARIO", acao)
            if achou:
                canal = int(achou.group(1)) - 1
                minimo, maximo = LIMITES_SERVO[canal]
                passo = (maximo - minimo) * PASSO_GRAUS // 180
                delta = passo if achou.group(2) else -passo
                self.pulsos[canal] = min(maximo, max(minimo, self.pulsos[canal] + delta))
                linha = f"S {canal} {self.pulsos[canal]}"
                self.enviar(linha)
                if self.estado == "ARTEFATO_ENCONTRADO":
                    self.mudar_estado("COLETA")
                return 200, {"status": "recebido", "enviado": linha}
            return 400, {"status": "erro", "motivo": f"acao desconhecida: {acao}"}
        return 400, {"status": "erro", "motivo": f"tipo desconhecido: {tipo!r}"}

    def automatico(self, agora):
        """Busca, segue e centraliza AprilTags; retorna à tag 0 após a coleta."""

        self.visao.iniciar()

        if not self.com_artefato:
            self.enviar("S 3 2000")
        instante, largura, tags = self.visao.ultimas()

        # Alterna pulsos de movimento e pausas para nova leitura.
        if self.fim_pulso_busca is not None:
            if agora >= self.fim_pulso_busca:
                self.parar()
                self.fim_pulso_busca = None
                if self.estado == "NAVEGACAO":
                    self.fim_pausa_busca = agora + PAUSA_GIRO_NAV
                else:
                    self.fim_pausa_busca = agora + PAUSA_BUSCA
            return
        if instante is not None and instante < self.fim_pausa_busca:
            return

        if agora < self.fim_pausa_busca:
            return
        if instante is None or agora - instante > QUADRO_VELHO or instante == self.ultimo_quadro:
            return
        self.ultimo_quadro = instante

        # Ignora tags já coletadas, exceto a de descarga durante o retorno.
        if self.com_artefato:
            tags = [t for t in tags if t.tag_id == 0]
        else:
            tags = [t for t in tags if t.tag_id not in self.coletados]
        alvo = next((t for t in tags if t.tag_id == self.tag_alvo_id), None)
        if alvo is None and tags:
            alvo = tags[0]
            self.tag_alvo_id = alvo.tag_id
        if alvo is None:
            if self.estado == "NAVEGACAO" or self.estado == "BUSCA_ARTEFATO":
                self.parar()
                self.mudar_estado("BUSCA")
                self.modo_auto = "BUSCA"
                self.fim_pausa_busca = agora + PAUSA_TRANSICAO_BUSCA
                return

            self.modo_auto = "BUSCA"
        else:
            if distancia_tag(alvo) < RAIO_PARA:

                if self.com_artefato:
                    self.parar()
                    self.mudar_estado("IDLE")
                    self._mudar_modo("MANUAL")
                    return

                # Centralização final antes de liberar a busca pelo YOLO.
                dx = calcula_distancia_centro(alvo, largura)

                self.mudar_estado("NAVEGACAO")

                if dx > DISTANCIA_CENTRALIZA:
                    self.enviar(f"VEL {VELOCIDADE_NAVEGACAO}")
                    self.mover("LOCOMOCAO_ESQUERDA", agora, PULSO_GIRO_NAV)
                    self.fim_pulso_busca = agora + PULSO_GIRO_NAV

                elif dx < -DISTANCIA_CENTRALIZA:
                    self.enviar(f"VEL {VELOCIDADE_NAVEGACAO}")
                    self.mover("LOCOMOCAO_DIREITA", agora, PULSO_GIRO_NAV)
                    self.fim_pulso_busca = agora + PULSO_GIRO_NAV

                else:
                    self.parar()
                    self.mudar_estado("BUSCA_ARTEFATO")

                return
            if tags:
                for t in tags:  
                    if distancia_tag(t) < distancia_tag(alvo):
                        alvo = t

            self.modo_auto = "TRAJETO"

        if self.modo_auto == "BUSCA":
            self.mudar_estado("BUSCA")
            self.enviar(f"VEL {VELOCIDADE_BUSCA}")
            self.mover("LOCOMOCAO_DIREITA", agora, PULSO_BUSCA)
            self.fim_pulso_busca = agora + PULSO_BUSCA
        elif self.modo_auto == "TRAJETO":
            self.mudar_estado("NAVEGACAO")
            self.enviar(f"VEL {VELOCIDADE_NAVEGACAO}")
            self.seguir(calcula_distancia_centro(alvo, largura), agora)

    def seguir(self, dx, agora):

        if dx > DISTANCIA_SEGUE:
            self.mover("LOCOMOCAO_ESQUERDA", agora, PULSO_GIRO_NAV)
            self.fim_pulso_busca = agora + PULSO_GIRO_NAV

        elif dx < -DISTANCIA_SEGUE:
            self.mover("LOCOMOCAO_DIREITA", agora, PULSO_GIRO_NAV)
            self.fim_pulso_busca = agora + PULSO_GIRO_NAV

        else:
            self.mover("LOCOMOCAO_FRENTE", agora, PULSO_FRENTE_NAV)

    def mover(self, acao, agora, segundos):
        """Renova o movimento durante o intervalo solicitado."""
        novo = not self.movimento or self.movimento[0] != acao
        self.movimento = (acao, agora + segundos)
        if novo:
            self.repetir(agora, forcar=True)

    def parar(self):
        self.movimento = None
        self.enviar("STOP")

    def ciclo(self, agora):
        """Executa o controle e a leitura serial a cada ciclo."""
        # Pausa a autonomia se a comunicação com a GS for perdida.
        with self.trava_estado:
            if self.modo == "AUTOMATICO" and self.estado in ESTADOS_AUTONOMOS:
                if self.ultimo_contato_gs is None or agora - self.ultimo_contato_gs > SEM_GS:
                    if not self._sem_gs:
                        print("SEM NOTÍCIA DA GS: autonomia pausada (robô parado)")
                        self.parar()
                        self._sem_gs = True
                else:
                    self._sem_gs = False
                    try:
                        self.automatico(agora)
                    except Exception:
                        print("ERRO NA AUTONOMIA (robô parado):")
                        traceback.print_exc()
                        self.parar()
        self.repetir(agora)
        self.ler(agora)

    def repetir(self, agora, forcar=False):
        """Renova comandos de movimento enquanto estiverem válidos."""
        if self.movimento and agora >= self.movimento[1]:
            self.movimento = None
        if self.movimento and (forcar or agora >= self.proxima_repeticao):
            self.enviar(self.movimento[0])
            self.proxima_repeticao = agora + REPETIR

    def ler(self, agora):
        """Processa as mensagens recebidas do Arduino."""
        self.resto += self.serial.read(200)
        while b"\n" in self.resto:
            linha, self.resto = self.resto.split(b"\n", 1)
            linha = linha.decode(errors="replace").strip()
            if linha.startswith("TEL "):
                campos = {}
                for par in linha[4:].split():
                    chave, igual, valor = par.partition("=")
                    if igual:
                        campos[chave] = int(valor) if re.fullmatch(r"-?[0-9]+", valor) else valor
                campos["dist_cm"] = self.dist_cm
                self.tel, self.tel_em = campos, agora
            elif linha.startswith("DIST "):
                try:
                    valor = float(linha[5:])
                except ValueError:
                    continue
                self.dist_cm = None if valor < 0 else valor
                if self.tel is not None:
                    self.tel["dist_cm"] = self.dist_cm
            elif linha == "ARDUINO_PRONTO":
                self.enviar(f"VEL {self.velocidade}")
            elif linha.startswith(("OK", "ERRO")):
                self.ultima_resposta = linha

def achar_porta():
    if os.environ.get("ARDUINO_PORTA"):
        return os.environ["ARDUINO_PORTA"]
    portas = list(list_ports.comports())
    for p in portas:
        if p.vid in ARDUINO_VID:
            return p.device
    vistas = ", ".join(f"{p.device} ({p.description})" for p in portas) or "nenhuma"
    raise RuntimeError(f"Nao achei o Arduino. Portas seriais vistas: {vistas}. Use ARDUINO_PORTA=/dev/ttyACM1")

def create_app(serial_obj=None, iniciar_thread=True):
    if serial_obj is None:
        porta = achar_porta()
        serial_obj = serial.Serial(porta, 115200, timeout=0, exclusive=True)
        print(f"Usando a porta {porta}")
        time.sleep(2)
        serial_obj.reset_input_buffer()
    ponte = Ponte(serial_obj)
    ponte.enviar(f"VEL {ponte.velocidade}")

    def laco():
        while True:
            try:
                ponte.ciclo(time.time())
            except (serial.SerialException, OSError) as erro:
                print("PERDI A CONEXAO com o Arduino:", erro)
                return
            time.sleep(0.02)

    if iniciar_thread:
        threading.Thread(target=laco, daemon=True).start()

    app = Flask(__name__)
    app.config["PONTE"] = ponte

    # Qualquer requisição atualiza o último contato da GS.
    @app.before_request
    def contato_da_gs():
        ponte.ultimo_contato_gs = time.time()

    @app.route("/comando", methods=["POST"])
    def comando():
        codigo, corpo = ponte.comando(request.get_json(silent=True), time.time())
        corpo.update(ponte.situacao())
        print("pedido:", request.get_json(silent=True), "->", corpo.get("enviado", corpo.get("motivo")))
        return jsonify(corpo), codigo

    @app.route("/telemetria")
    def telemetria():
        idade = None if ponte.tel_em is None else round(time.time() - ponte.tel_em, 2)
        return jsonify({"telemetria": ponte.tel, "idade_s": idade, "ultima_resposta": ponte.ultima_resposta,
                        "movimento": ponte.movimento[0] if ponte.movimento else None,
                        "velocidade": ponte.velocidade, **ponte.situacao()})

    return app

if __name__ == "__main__":

    import sys
    if sys.argv[1:] == ["tags"]:
        try:
            ver_tags()
        except KeyboardInterrupt:
            pass
    else:
        print("Uso: python3 servidor_rasp.py tags   (mostra as AprilTags que a autonomia vê, sem andar)\n"
              "O servidor roda pelo serviço: sudo systemctl restart robo")
