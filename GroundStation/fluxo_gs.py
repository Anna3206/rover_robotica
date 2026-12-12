"""Sincronização dos estados da missão entre o Raspberry Pi e a Ground Station."""

VEL_MIN, VEL_MAX = 400, 1200


def velocidade_valida(valor):
    """Valida a referência de velocidade em contagens/s."""
    if type(valor) is int and VEL_MIN <= valor <= VEL_MAX:
        return valor
    return None


def modo_tela(modo_rasp):
    return "Automático" if modo_rasp == "AUTOMATICO" else "Manual"


def modo_contrato(modo_rasp):
    return "AUTONOMO" if modo_rasp == "AUTOMATICO" else "MANUAL"


class Sincronia:
    def __init__(self):
        self.sessao = None
        self.versao_vista = -1
        self.pendentes = 0

    def antes_de_pedir(self):
        self.pendentes += 1

    def _nova(self, corpo, aceita_igual):
        if not corpo or "estado_versao" not in corpo:
            return None

        # Reinicia a contagem de versões se a Rasp reiniciar.
        if corpo.get("sessao") != self.sessao:
            self.sessao = corpo.get("sessao")
            self.versao_vista = -1

        v = corpo["estado_versao"]

        # Evita que respostas antigas sobrescrevam o estado atual.
        if v > self.versao_vista or (
            aceita_igual and v == self.versao_vista
        ):
            self.versao_vista = v
            return corpo

        return None

    def resposta(self, corpo):
        self.pendentes = max(0, self.pendentes - 1)

        if corpo is None:
            self.versao_vista = -1
            return None

        return self._nova(corpo, aceita_igual=True)

    def leitura(self, corpo):
        # Ignora leituras periódicas enquanto há comandos pendentes.
        if self.pendentes:
            return None

        return self._nova(corpo, aceita_igual=False)