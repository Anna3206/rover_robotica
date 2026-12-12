"""Controle manual do rover pelo terminal do Raspberry Pi."""

import curses
import sys
import time

import serial


PORTA = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

MOVIMENTOS = {
    "w": "LOCOMOCAO_FRENTE",
    "s": "LOCOMOCAO_RE",
    "a": "LOCOMOCAO_ESQUERDA",
    "d": "LOCOMOCAO_DIREITA",
}

LIMITES_SERVO = [
    (1000, 2400),
    (1000, 2100),
    (700, 1700),
    (1500, 2100),
]

PASSO_GRAUS = 10
SEGURAR = 0.5
REPETIR = 0.1


class Controle:
    def __init__(self, enviar):
        self.enviar = enviar
        self.movimento = None
        self.proxima_repeticao = 0.0
        self.pulsos = [1300, 2100, 1700, 2000]
        self.velocidade = 200

    def tecla(self, tecla, agora):
        if tecla in MOVIMENTOS:
            self.movimento = (MOVIMENTOS[tecla], agora + SEGURAR)
            return MOVIMENTOS[tecla]

        if tecla == " ":
            self.movimento = None
            self.enviar("STOP")
            return "STOP"

        # Movimentação incremental dos servos.
        if tecla in ("1", "2", "3", "4", "5", "6", "7", "8"):
            canal = (int(tecla) - 1) // 2
            minimo, maximo = LIMITES_SERVO[canal]

            passo = (maximo - minimo) * PASSO_GRAUS // 180
            delta = passo if tecla in ("1", "4", "5", "7") else -passo

            self.pulsos[canal] = min(
                maximo,
                max(minimo, self.pulsos[canal] + delta)
            )

            self.enviar(f"S {canal} {self.pulsos[canal]}")

            return f"Servo {canal + 1}: {self.pulsos[canal]} us"

        # Ajuste da referência de velocidade.
        if tecla in ("z", "x"):
            delta = 50 if tecla == "x" else -50

            self.velocidade = min(
                800,
                max(100, self.velocidade + delta)
            )

            self.enviar(f"VEL {self.velocidade}")

            return f"Velocidade: {self.velocidade}"

        return ""

    def repetir(self, agora):
        # Renova o comando enquanto o movimento estiver ativo.
        if self.movimento and agora >= self.movimento[1]:
            self.movimento = None

        if self.movimento and agora >= self.proxima_repeticao:
            self.enviar(self.movimento[0])
            self.proxima_repeticao = agora + REPETIR


def principal(tela):
    arduino = serial.Serial(
        PORTA,
        115200,
        timeout=0,
        exclusive=True
    )

    time.sleep(2)
    arduino.reset_input_buffer()

    def enviar(texto):
        arduino.write((texto + "\n").encode())

    controle = Controle(enviar)
    enviar(f"VEL {controle.velocidade}")

    tela.nodelay(True)

    ultima_tel = "(aguardando)"
    ultimo_evento = ""
    resto = b""

    try:
        while True:
            agora = time.monotonic()
            tecla = tela.getch()

            if tecla != -1:
                letra = chr(tecla).lower() if 0 <= tecla < 256 else ""

                if letra == "q":
                    break

                ultimo_evento = (
                    controle.tecla(letra, agora) or ultimo_evento
                )

            controle.repetir(agora)

            # Recepção da telemetria pela serial.
            resto += arduino.read(200)

            while b"\n" in resto:
                linha, resto = resto.split(b"\n", 1)
                linha = linha.decode(errors="replace").strip()

                if linha.startswith("TEL "):
                    ultima_tel = linha

            tela.erase()

            tela.addstr(
                0, 0,
                "W A S D: mover | ESPACO: parar | 1-8: braco | z/x: velocidade | q: sair"
            )

            tela.addstr(2, 0, f"Ultimo comando: {ultimo_evento}")
            tela.addstr(3, 0, f"Velocidade alvo: {controle.velocidade}")
            tela.addstr(5, 0, ultima_tel[:curses.COLS - 1])

            tela.refresh()
            time.sleep(0.02)

    finally:
        # Interrompe o movimento ao encerrar o programa.
        try:
            enviar("STOP")
        finally:
            arduino.close()


if __name__ == "__main__":
    try:
        curses.wrapper(principal)

    except serial.SerialException as erro:
        sys.exit(f"Nao foi possivel abrir {PORTA}: {erro}")

    print("Controle encerrado.")