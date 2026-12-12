"""Retransmissão do vídeo H.264 do rover ao servidor via WebRTC/WHIP, sem recodificação."""

import asyncio
import fractions
import threading
import time
from urllib.parse import urljoin

import aiohttp
import av
from aiortc import (
    RTCConfiguration,
    RTCPeerConnection,
    RTCRtpSender,
    RTCSessionDescription,
)
from aiortc.mediastreams import MediaStreamError, MediaStreamTrack


VIDEO_TIME_BASE = fractions.Fraction(1, 90000)
LIMITE_KBPS = 1500
TENTAR_DE_NOVO_S = 3
INTERVALO_STATS_S = 5


def _tipos_nal(dados: bytes) -> set:
    """Identifica os tipos de NAL em um buffer Annex-B."""
    tipos = set()
    i = dados.find(b"\x00\x00\x01")

    while i != -1 and i + 3 < len(dados):
        tipos.add(dados[i + 3] & 0x1F)
        i = dados.find(b"\x00\x00\x01", i + 3)

    return tipos


def _opcoes_entrada(url: str) -> dict:
    u = url.lower()

    if u.startswith("rtsp"):
        return {
            "rtsp_transport": "tcp",
            "fflags": "nobuffer",
            "flags": "low_delay",
        }

    if u.startswith("udp"):
        return {
            "fifo_size": "1000000",
            "overrun_nonfatal": "1",
            "fflags": "nobuffer",
            "flags": "low_delay",
        }

    return {"fflags": "nobuffer"}


class TrilhaH264Passthrough(MediaStreamTrack):
    """Trilha WebRTC que recebe pacotes H.264 já codificados."""

    kind = "video"

    def __init__(self, fila: asyncio.Queue):
        super().__init__()
        self._fila = fila

    async def recv(self):
        pacote = await self._fila.get()

        if pacote is None:
            self.stop()
            raise MediaStreamError

        return pacote


class WhipRelay:
    def __init__(
        self,
        source_url,
        whip_url,
        team_id,
        password,
        on_status=None,
    ):
        self.source_url = source_url
        self.whip_url = whip_url
        self.token = f"{team_id}:{password}"
        self._on_status = on_status or (lambda s: None)

    def _status(self, texto):
        self._on_status(texto)

    # Leitura dos pacotes de vídeo

    def _leitor(self, loop, fila, parar, estado):
        """Recebe os pacotes H.264 em uma thread separada."""
        t0 = time.monotonic()
        ultimo_pts = -1

        try:
            container = av.open(
                self.source_url,
                options=_opcoes_entrada(self.source_url),
                timeout=(5.0, 5.0),
            )

            with container:
                stream = container.streams.video[0]
                ctx = stream.codec_context

                if ctx.name != "h264":
                    raise RuntimeError(
                        f"O vídeo recebido é {ctx.name}; esperado H.264"
                    )

                perfil = (ctx.profile or "").lower()

                if perfil and "baseline" not in perfil:
                    print(
                        f"[RELAY] AVISO: perfil H.264 '{ctx.profile}' "
                        "(esperado baseline)."
                    )

                if ctx.width and (ctx.width, ctx.height) != (640, 480):
                    print(
                        f"[RELAY] AVISO: resolução "
                        f"{ctx.width}x{ctx.height} (esperado 640x480)."
                    )

                extradata = bytes(ctx.extradata or b"")

                extradata_annexb = extradata.startswith(
                    (b"\x00\x00\x01", b"\x00\x00\x00\x01")
                )

                for pkt in container.demux(stream):
                    if parar.is_set():
                        break

                    if pkt.size == 0:
                        continue

                    dados = bytes(pkt)
                    chave = bool(pkt.is_keyframe)

                    # Repete os parâmetros SPS/PPS nos keyframes.
                    if chave and extradata_annexb and 7 not in _tipos_nal(dados):
                        dados = extradata + dados

                    # Converte os timestamps para o relógio RTP de 90 kHz.
                    if pkt.pts is not None and pkt.time_base is not None:
                        pts = int(
                            pkt.pts * pkt.time_base / VIDEO_TIME_BASE
                        )
                    else:
                        pts = int((time.monotonic() - t0) * 90000)

                    if pts <= ultimo_pts:
                        pts = ultimo_pts + 1

                    ultimo_pts = pts

                    saida = av.Packet(dados)
                    saida.pts = saida.dts = pts
                    saida.time_base = VIDEO_TIME_BASE

                    estado["bytes"] += len(dados)
                    estado["frames"] += 1

                    loop.call_soon_threadsafe(
                        self._empurrar,
                        fila,
                        saida,
                        chave,
                        estado,
                    )

        except Exception as e:
            estado["erro"] = f"{type(e).__name__}: {e}"

        finally:
            loop.call_soon_threadsafe(
                self._empurrar,
                fila,
                None,
                False,
                estado,
            )

    @staticmethod
    def _empurrar(fila, pacote, chave, estado):
        """Controla a fila para evitar acúmulo de latência."""

        if pacote is None:
            estado["fim"] = True
            estado["primeiro"].set()

            while not fila.empty():
                fila.get_nowait()

            fila.put_nowait(None)
            return

        if estado["esperando_chave"] and not chave:
            return

        if chave:
            estado["esperando_chave"] = False

        # Se a fila encher, descarta os pacotes e aguarda um keyframe.
        if fila.full():
            while not fila.empty():
                fila.get_nowait()

            estado["descartes"] += 1

            if not chave:
                estado["esperando_chave"] = True
                return

        fila.put_nowait(pacote)
        estado["primeiro"].set()

    # Sessão WebRTC/WHIP

    async def _sessao(self):
        loop = asyncio.get_running_loop()
        fila = asyncio.Queue(maxsize=90)
        parar = threading.Event()

        estado = {
            "bytes": 0,
            "frames": 0,
            "descartes": 0,
            "erro": None,
            "fim": False,
            "esperando_chave": False,
            "primeiro": asyncio.Event(),
        }

        threading.Thread(
            target=self._leitor,
            args=(loop, fila, parar, estado),
            daemon=True,
            name="relay-leitor",
        ).start()

        pc = None
        location = None

        try:
            self._status("Aguardando vídeo do robô")

            await asyncio.wait_for(
                estado["primeiro"].wait(),
                timeout=15,
            )

            if estado["fim"]:
                raise RuntimeError(
                    f"Fonte de vídeo indisponível ({estado['erro']})"
                )

            # A conexão ocorre pela rede local, sem servidores STUN.
            pc = RTCPeerConnection(
                RTCConfiguration(iceServers=[])
            )

            trilha = TrilhaH264Passthrough(fila)

            transceiver = pc.addTransceiver(
                trilha,
                direction="sendonly",
            )

            h264 = [
                c for c in RTCRtpSender.getCapabilities("video").codecs
                if c.mimeType.lower() == "video/h264"
            ]

            if not h264:
                raise RuntimeError(
                    "Este aiortc/PyAV não tem suporte a H.264"
                )

            transceiver.setCodecPreferences(h264)

            fim = asyncio.Event()
            trilha.on("ended", fim.set)

            @pc.on("connectionstatechange")
            async def _estado_mudou():
                if pc.connectionState in ("failed", "closed"):
                    fim.set()

            # Negociação SDP com o servidor WHIP.
            await pc.setLocalDescription(await pc.createOffer())

            self._status("Conectando ao servidor")

            headers = {
                "Authorization": f"Bearer {self.token}",
                "Content-Type": "application/sdp",
            }

            async with aiohttp.ClientSession(
                timeout=aiohttp.ClientTimeout(total=10)
            ) as http:

                async with http.post(
                    self.whip_url,
                    data=pc.localDescription.sdp,
                    headers=headers,
                ) as resp:

                    corpo = await resp.text()

                    if resp.status in (401, 403):
                        raise RuntimeError(
                            f"Servidor recusou as credenciais "
                            f"(HTTP {resp.status})"
                        )

                    if resp.status not in (200, 201):
                        raise RuntimeError(
                            f"Servidor respondeu HTTP {resp.status}: "
                            f"{corpo[:200]}"
                        )

                    loc = resp.headers.get("Location")
                    location = (
                        urljoin(self.whip_url, loc) if loc else None
                    )

            await pc.setRemoteDescription(
                RTCSessionDescription(
                    sdp=corpo,
                    type="answer",
                )
            )

            # Aguarda até 15 segundos pelo estabelecimento da conexão.
            for _ in range(150):
                if pc.connectionState == "connected" or fim.is_set():
                    break

                await asyncio.sleep(0.1)

            if pc.connectionState != "connected":
                raise RuntimeError(
                    f"WebRTC não conectou (estado: {pc.connectionState})"
                )

            print(
                f"[RELAY] Publicando em {self.whip_url} "
                "(H.264 sem recodificação)."
            )

            self._status("Ativa")

            ult_bytes = 0
            ult_frames = 0
            ult_t = time.monotonic()

            # Monitora a taxa de transmissão e os descartes.
            while not fim.is_set():
                try:
                    await asyncio.wait_for(
                        fim.wait(),
                        timeout=INTERVALO_STATS_S,
                    )

                except asyncio.TimeoutError:
                    pass

                agora = time.monotonic()
                dt = max(agora - ult_t, 1e-6)

                kbps = (estado["bytes"] - ult_bytes) * 8 / dt / 1000
                fps = (estado["frames"] - ult_frames) / dt

                ult_bytes = estado["bytes"]
                ult_frames = estado["frames"]
                ult_t = agora

                if fim.is_set():
                    break

                print(
                    f"[RELAY] {fps:.0f} fps | "
                    f"{kbps:.0f} kbps | "
                    f"descartes: {estado['descartes']}"
                )

                if kbps > LIMITE_KBPS:
                    print(
                        f"[RELAY] AVISO: {kbps:.0f} kbps acima "
                        f"do limite de {LIMITE_KBPS} kbps."
                    )

            if estado["erro"]:
                print(f"[RELAY] Fonte encerrou: {estado['erro']}")

        finally:
            parar.set()

            # Encerra a sessão WHIP no servidor.
            if location:
                try:
                    async with aiohttp.ClientSession(
                        timeout=aiohttp.ClientTimeout(total=3)
                    ) as http:

                        await http.delete(
                            location,
                            headers={
                                "Authorization": f"Bearer {self.token}"
                            },
                        )

                except Exception:
                    pass

            if pc is not None:
                await pc.close()

    async def executar(self):
        """Mantém a transmissão ativa com reconexão automática."""
        while True:
            try:
                await self._sessao()
                self._status("Reconectando")

            except asyncio.CancelledError:
                self._status("Desligada")
                raise

            except Exception as e:
                print(f"[RELAY] Falha: {type(e).__name__}: {e}")
                self._status(f"Erro: {e}"[:60])

            await asyncio.sleep(TENTAR_DE_NOVO_S)