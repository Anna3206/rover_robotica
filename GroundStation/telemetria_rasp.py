"""Converte a telemetria do Raspberry Pi nos campos do painel."""

CONTAGENS_POR_CM = 47  # Encoder em quadratura, roda de 5 cm.
TEL_VELHA_S = 3.0
VAZIO = "—"


def _num(texto):
    return str(texto).replace(".", ",")


def painel(resposta):
    campos = {
        "encoder_esq": VAZIO,
        "encoder_dir": VAZIO,
        "vel_esq": None,
        "vel_dir": None,
        "vel_linear": VAZIO,
        "pwm_esq": VAZIO,
        "pwm_dir": VAZIO,
        "distancia_frontal": VAZIO,
        "bateria": "sem sensor",
        "bateria_v": None,
        "velocidade": None,
    }

    if resposta is None:
        campos["arduino"] = "Rasp offline"
        return campos

    campos["velocidade"] = resposta.get("velocidade")
    tel = resposta.get("telemetria")
    idade = resposta.get("idade_s")

    # Descarta leituras antigas do Arduino.
    if not tel or idade is None or idade > TEL_VELHA_S:
        campos["arduino"] = "Sem resposta"
        return campos

    campos["arduino"] = "Online"

    for lado in ("esq", "dir"):
        encoder = tel.get(f"enc_{lado}")
        pwm = tel.get(f"pwm_{lado}")

        if encoder is not None:
            campos[f"encoder_{lado}"] = encoder

        if pwm is not None:
            campos[f"pwm_{lado}"] = str(pwm)

    # Velocidade linear pela média das velocidades das rodas.
    ve, vd = tel.get("vel_esq"), tel.get("vel_dir")
    campos["vel_esq"], campos["vel_dir"] = ve, vd

    if ve is not None and vd is not None:
        campos["vel_linear"] = f"{_num(round((ve + vd) / 2 / CONTAGENS_POR_CM, 1))} cm/s"

    if tel.get("dist_cm") is not None:
        campos["distancia_frontal"] = f"{round(tel['dist_cm'])} cm"

    # Leitura opcional de tensão, em milivolts.
    if tel.get("bat_mv") is not None:
        campos["bateria_v"] = round(tel["bat_mv"] / 1000, 2)
        campos["bateria"] = f"{_num(campos['bateria_v'])} V"

    return campos