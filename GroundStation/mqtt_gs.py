"""Publicação de telemetria e confirmação de detecções via MQTT."""
import json
import threading
import time
import unicodedata
import uuid

import paho.mqtt.client as mqtt

ESTADOS = ("IDLE", "BUSCA", "NAVEGACAO", "BUSCA_ARTEFATO", "ARTEFATO_ENCONTRADO", "COLETA")
MODOS = ("MANUAL", "AUTONOMO")

# Classes do YOLO e identificadores aceitos pelo servidor.
ARTEFATOS = {
    "ampulheta": "hiperboloide",
    "alto arco": "argola_grande",
    "baixo arco": "argola_pequena",
    "torre": "cilindro",
    "relogio": "exotico",
}

KEEPALIVE_S = 5  # Intervalo de keepalive (s).
CONF_MIN = 0.5  # Confiança mínima.
TEMPO_ESTAVEL_MS = 1000  # Tempo de confirmação (ms).
ESTADOS_DO_GATILHO = ("BUSCA_ARTEFATO",)  # Estado que permite detectar.
FALHA_VIDEO_MS = 500  # Intervalo máximo entre inferências (ms).
AUSENCIA_MS = 2000  # Tempo de ausência para liberar a classe (ms).


def agora_ms():
    return int(time.time() * 1000)


def normalizar(nome):
    texto = unicodedata.normalize("NFKD", str(nome)).encode("ascii", "ignore").decode("ascii")
    return " ".join(texto.lower().replace("-", " ").replace("_", " ").split())


def artefato_do_yolo(nome):
    """Converte a classe do YOLO para o identificador do servidor."""
    return ARTEFATOS.get(normalizar(nome))


class TelemetriaMQTT:
    def __init__(self, servidor, equipe, senha, porta=1883, cliente=None, relogio=agora_ms):
        self.base = f"rover/{equipe}"
        self.relogio = relogio
        self.trava = threading.Lock()
        self.servidor, self.porta = servidor, porta
        self.conectado = False
        self.situacao = "Desconectado"
        self.modo = None
        self.estado = None
        self.tag_alvo = None  # ID opcional da AprilTag.
        self.com_artefato = False
        self.ultima_deteccao = None
        self._candidato, self._desde_ms, self._ultimo_quadro_ms = None, 0, None
        self._ja_publicados = {}  # Classes bloqueadas e instante da última observação.

        if cliente is None:
            cliente = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id=f"{equipe}-gs-{uuid.uuid4().hex[:6]}")
            cliente.username_pw_set(equipe, senha)
            cliente.will_set(f"{self.base}/status", "offline", qos=1, retain=True)
            cliente.reconnect_delay_set(min_delay=1, max_delay=5)
            cliente.on_connect = self._ao_conectar
            cliente.on_disconnect = self._ao_desconectar
        self.cliente = cliente

    # Conexão MQTT
    def iniciar(self):
        """Inicia a conexão MQTT com reconexão automática."""
        self.situacao = "Conectando"
        self.cliente.connect_async(self.servidor, self.porta, keepalive=KEEPALIVE_S)
        self.cliente.loop_start()

    def parar(self):
        """Publica o status offline antes de desconectar."""
        try:
            self.cliente.publish(f"{self.base}/status", "offline", qos=1, retain=True).wait_for_publish(2)
        except Exception:
            pass
        self.cliente.disconnect()
        self.cliente.loop_stop()

    def _ao_conectar(self, cliente, userdata, flags, codigo, propriedades):
        if codigo != 0:
            self.conectado = False
            self.situacao = f"Recusado: {codigo}"
            return
        self.conectado = True
        self.situacao = "Online"
        with self.trava:
            self._publicar("status", "online", qos=1, retain=True, cru=True)
            if self.modo:  # Republica o modo e o estado após reconectar.
                self._publicar("mode", {"mode": self.modo}, qos=1, retain=True)
            if self.estado:
                self._publicar("state", {"state": self.estado}, qos=1, retain=True)

    def _ao_desconectar(self, cliente, userdata, flags, codigo, propriedades):
        self.conectado = False
        if not self.situacao.startswith("Recusado"):
            self.situacao = "Reconectando"

    def _publicar(self, sufixo, dados, qos, retain, cru=False):
        if cru:
            payload = dados
        else:
            payload = json.dumps({"ts": self.relogio(), **dados}, ensure_ascii=False)
        self.cliente.publish(f"{self.base}/{sufixo}", payload, qos=qos, retain=retain)
        return payload

    # Publicação de telemetria
    def definir_modo(self, modo):
        if modo not in MODOS:
            raise ValueError(f"modo fora do contrato: {modo!r} (use {MODOS})")
        with self.trava:
            if modo == self.modo:
                return
            self.modo = modo
            self._publicar("mode", {"mode": modo}, qos=1, retain=True)

    def definir_estado(self, estado):
        if estado not in ESTADOS:
            raise ValueError(f"estado fora do contrato: {estado!r} (use {ESTADOS})")
        with self.trava:
            if estado == self.estado:
                return
            self._mudar_estado(estado)

    def _mudar_estado(self, estado):
        self._candidato = None
        self._desde_ms = 0
        self._ultimo_quadro_ms = None

        self.estado = estado
        self._publicar("state", {"state": estado}, qos=1, retain=True)

    def bateria(self, v, pct=None, i=None):
        if v is None:
            return
        dados = {"v": round(float(v), 2)}
        if pct is not None:
            dados["pct"] = round(float(pct), 1)
        if i is not None:
            dados["i"] = round(float(i), 2)
        self._publicar("battery", dados, qos=0, retain=False)

    def deteccao(self, nome_yolo, conf):
        """Confirma uma classe estável e publica a detecção uma única vez."""
        with self.trava:
            agora = self.relogio()
            vista = artefato_do_yolo(nome_yolo) if nome_yolo is not None else None
            if vista in self._ja_publicados:
                self._ja_publicados[vista] = agora
            for classe, visto_em in list(self._ja_publicados.items()):
                if agora - visto_em >= AUSENCIA_MS:
                    del self._ja_publicados[classe]

            if self._ultimo_quadro_ms is not None and agora - self._ultimo_quadro_ms > FALHA_VIDEO_MS:
                self._candidato = None
            self._ultimo_quadro_ms = agora

            artefato = vista if conf >= CONF_MIN else None
            if artefato is None:
                self._candidato = None
                return None
            if artefato != self._candidato:
                self._candidato, self._desde_ms = artefato, agora
            if self.estado not in ESTADOS_DO_GATILHO or self.com_artefato or artefato in self._ja_publicados \
                    or agora - self._desde_ms < TEMPO_ESTAVEL_MS:
                return None

            # Publica o estado antes da detecção.
            self._mudar_estado("ARTEFATO_ENCONTRADO")
            dados = {"artifact": artefato, "conf": round(float(conf), 2)}
            if self.tag_alvo is not None:
                dados["tag"] = int(self.tag_alvo)
            self._ja_publicados[artefato] = agora
            self._candidato = None
            self.tag_alvo = None
            self.ultima_deteccao = dados
            return self._publicar("detection", dados, qos=1, retain=False)
