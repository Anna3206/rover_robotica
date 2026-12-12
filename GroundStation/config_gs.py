"""Leitura das configurações da Ground Station."""

import json
import os

PADRAO = {
    "rasp_ip": "192.168.50.172",
    "servidor": "",
    "equipe": "",
    "senha": "",
}


def carregar(caminho):
    """Retorna a configuração e o motivo de desativação do envio, se houver."""
    config = dict(PADRAO)

    if os.path.exists(caminho):
        try:
            with open(caminho, encoding="utf-8") as f:
                config.update(json.load(f))
        except json.JSONDecodeError as e:
            raise SystemExit(
                f"[CONFIG] {caminho} não é um JSON válido (linha {e.lineno}): {e.msg}"
            )

    if not config["servidor"]:
        return config, "Desligado (sem servidor no config.json)"

    faltando = [
        k for k in ("equipe", "senha")
        if not config.get(k) or config[k] == "roverNN"
    ]
    if faltando:
        return config, f"Desligado (falta {' e '.join(faltando)} no config.json)"

    return config, None


def urls(config):
    """Retorna a fonte RTSP do rover e o destino WHIP."""
    fonte = config.get("video_robo") or f"rtsp://{config['rasp_ip']}:8554/cam"
    whip = f"http://{config['servidor']}:8889/rover/{config['equipe']}/whip"
    return fonte, whip
