// Firmware do rover: Arduino Uno R3 (ATmega328P).
// Serial USB: 115200 baud, comandos terminados em LF.

#include <Arduino.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#if !defined(__AVR_ATmega328P__)
#error "Selecione Arduino Uno R3 (ATmega328P)"
#endif
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

Adafruit_PWMServoDriver pwm(0x40);
bool pcaPresente = false;

// Sensores: HC-SR04 e MPU6050 (I2C).
const uint8_t pino_trigger = 9;
const uint8_t pino_echo = 8;
const uint8_t MPU = 0x68;
const unsigned long SENSORES_MS = 300;
const unsigned long ECO_TIMEOUT_US = 15000;
unsigned long ultimaLeitura = 0;

int16_t lerPalavraMPU() {
  uint16_t alto = (uint8_t)Wire.read();
  uint16_t baixo = (uint8_t)Wire.read();
  return (int16_t)((alto << 8) | baixo);
}

// Envia aceleração e distância (cm) pela serial.
void lerSensores() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) == 0 &&
    Wire.requestFrom((uint8_t)MPU, (uint8_t)14, (uint8_t)true) == 14) {
    int16_t AcX = lerPalavraMPU();
    int16_t AcY = lerPalavraMPU();
    int16_t AcZ = lerPalavraMPU();
    // Descarta temperatura e giroscópio, não utilizados na telemetria.
    for (int i = 0; i < 4; i++) lerPalavraMPU();
    Serial.print(F("MPU "));
    Serial.print(AcX); Serial.print(F(" "));
    Serial.print(AcY); Serial.print(F(" "));
    Serial.println(AcZ);
  }

  digitalWrite(pino_trigger, LOW);
  delayMicroseconds(2);
  digitalWrite(pino_trigger, HIGH);
  delayMicroseconds(10);
  digitalWrite(pino_trigger, LOW);
  // Limita a espera do eco para não bloquear o controle por muito tempo.
  unsigned long duracao = pulseIn(pino_echo, HIGH, ECO_TIMEOUT_US);
  float distancia = duracao == 0 ? -1.0f : duracao * 0.0343f / 2.0f;
  Serial.print(F("DIST "));
  Serial.println(distancia);
}

// Servos: índice lógico 0–3, canais físicos 0, 1, 2 e 4.
// Limites e posições iniciais em microssegundos; manter iguais aos do Raspberry Pi.
const uint8_t CANAIS_SERVO[4] = {0, 1, 2, 4};
const int MINIMOS[4] = {1000, 1000, 700, 1500};
const int MAXIMOS[4] = {2400, 2100, 1700, 2100};
int pulsos[4] = {1300, 2100, 1700, 2000};
bool verificarPCA() {
  Wire.beginTransmission(0x40);
  return Wire.endTransmission() == 0;
}

// Configura o PCA9685 a 50 Hz e aplica os últimos pulsos registrados.
bool inicializarPCA() {
  if (!verificarPCA()) {
    pcaPresente = false;
    return false;
  }

  if (!pwm.begin()) {
    pcaPresente = false;
    return false;
  }

  pwm.setPWMFreq(50);
  delay(10);

  for (int i = 0; i < 4; i++) {
    pwm.writeMicroseconds(CANAIS_SERVO[i], pulsos[i]);
  }

  pcaPresente = verificarPCA();

  if (pcaPresente) {
    Serial.println(F("PCA9685 CONECTADA"));
  }

  return pcaPresente;
}

// Pinos da ponte H e dos encoders de cada roda.
// lado define o sentido relativo durante o giro; sinal corrige a leitura do encoder.
struct Roda {
  int en, in1, in2;
  int lado, encA, encB, sinal;
};
const Roda RODAS[] = {
  {5, A0, A1, -1, 2, 3, -1}, // esquerda
  {6, A2, A3, +1, 4, 7, -1} // direita
};
const int N_RODAS = sizeof(RODAS) / sizeof(RODAS[0]);

// Validade de um comando de movimento e período da telemetria (ms).
const unsigned long PULSO_MS = 250;
const unsigned long TELEMETRIA_MS = 1000;
unsigned long prazoMs = PULSO_MS;

// Parâmetros do controle de velocidade: contagens de quadratura por segundo.
const unsigned long TS_PID_MS = 50;
const float ALFA = 0.5;
const float ACEL = 1200.0;
const float INTEG_MAX_PWM = 120.0;
const float PWM_MIN_PADRAO = 100.0;
const float PWM_MAX_PADRAO = 200.0;
const unsigned long PAUSA_INVERSAO_MS = 300;
const float FATOR_CURVA = 1.0;

// Feedforward: zona morta + referência / ganho.
float ffZona = 35.0;
float ffGanho = 40.0;
float pwmMax = PWM_MAX_PADRAO;
bool logPid = false;
float kp = 0.02, ki = 0.03, kd = 0.0;
float velAlvo = 800.0;

// Estado da comunicação serial e dos controladores.
char comando[40];
int indice = 0;
bool linhaLonga = false;
bool andando = false;
float fator[N_RODAS];
float velMedida[N_RODAS];
float refAbs[N_RODAS];
float vProjAnt[N_RODAS];
float integral[N_RODAS];
long contagemAnt[N_RODAS];
int pwmSaida[N_RODAS];
unsigned long tempoAmostra[N_RODAS];
int ultimoSentido[N_RODAS];
unsigned long liberaInversao[N_RODAS];
unsigned long proximoPid = 0;
volatile long contagem[N_RODAS];
volatile uint8_t estadoEnc[N_RODAS];
bool modoAutomatico = false;
unsigned long fimMovimento = 0;
unsigned long proximaTelemetria = 0;

// Decodifica as transições A/B em quadratura (x4).
void atualizarEncoder(int i, uint8_t novo) {
  static const int8_t PASSO[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  estadoEnc[i] = ((estadoEnc[i] << 2) | novo) & 0x0F;
  contagem[i] += PASSO[estadoEnc[i]] * RODAS[i].sinal;
}

// Interrupção por mudança de estado em D2, D3, D4 e D7.
ISR(PCINT2_vect) {
  uint8_t p = PIND;
  atualizarEncoder(0, ((p >> 2) & 1) * 2 + ((p >> 3) & 1));
  atualizarEncoder(1, ((p >> 4) & 1) * 2 + ((p >> 7) & 1));
}

// Leitura atômica do contador de 32 bits no AVR.
long lerContagem(int i) {
  noInterrupts();
  long c = contagem[i];
  interrupts();
  return c;
}

float limitar(float x, float minimo, float maximo) {
  return x < minimo ? minimo : (x > maximo ? maximo : x);
}

// PWM inicial antes da atuação do PID.
int pwmInicial(float alvoAbs) {
  return (int)(limitar(ffZona + alvoAbs / ffGanho, PWM_MIN_PADRAO, pwmMax) + 0.5);
}

// Desliga a roda e reinicia as variáveis do controlador.
void pararRoda(int i) {
  if (fator[i] != 0) {
    ultimoSentido[i] = fator[i] > 0 ? 1 : -1;
    liberaInversao[i] = millis() + PAUSA_INVERSAO_MS;
  }
  digitalWrite(RODAS[i].in1, LOW);
  digitalWrite(RODAS[i].in2, LOW);
  analogWrite(RODAS[i].en, 0);
  fator[i] = 0;
  integral[i] = 0;
  velMedida[i] = 0;
  vProjAnt[i] = 0;
  refAbs[i] = 0;
  pwmSaida[i] = 0;
}

// Avanço: +1 frente, -1 ré. Giro: +1 esquerda, -1 direita.
// Comandos repetidos renovam o prazo sem reiniciar o PID.
void mover(int avanco, int giro) {
  bool jaAndava = andando;
  for (int i = 0; i < N_RODAS; i++) {
    float novo = (avanco != 0) ? avanco : giro * RODAS[i].lado * FATOR_CURVA;
    if (novo == 0) {
      pararRoda(i);
      continue;
    }
    int sentidoNovo = novo > 0 ? 1 : -1;
    // Interrompe o movimento antes de inverter o sentido.
    if (fator[i] != 0 && sentidoNovo != (fator[i] > 0 ? 1 : -1)) {
      pararRoda(i);
      continue;
    }
    if (fator[i] == 0) {
      if (ultimoSentido[i] != 0 && sentidoNovo != ultimoSentido[i] && (long)(millis() - liberaInversao[i]) < 0) continue;
      integral[i] = 0;
      velMedida[i] = 0;
      vProjAnt[i] = 0;
      refAbs[i] = 0;
      contagemAnt[i] = lerContagem(i);
      tempoAmostra[i] = millis();
      digitalWrite(RODAS[i].in1, novo > 0);
      digitalWrite(RODAS[i].in2, novo < 0);
      pwmSaida[i] = pwmInicial(0);
      analogWrite(RODAS[i].en, pwmSaida[i]);
    }
    fator[i] = novo;
  }
  andando = (avanco != 0 || giro != 0);
  if (andando && !jaAndava) proximoPid = millis() + TS_PID_MS;
  fimMovimento = millis() + prazoMs;
}

// Atualiza os controladores de velocidade das duas rodas.
void passoPid() {
  unsigned long agora = millis();
  proximoPid = agora + TS_PID_MS;
  for (int i = 0; i < N_RODAS; i++) {
    if (fator[i] == 0) continue;
    float dt = (agora - tempoAmostra[i]) / 1000.0;
    tempoAmostra[i] = agora;
    if (dt < 0.001) continue;
    long c = lerContagem(i);
    // Filtra a velocidade calculada a partir dos encoders.
    velMedida[i] += ALFA * ((c - contagemAnt[i]) / dt - velMedida[i]);
    contagemAnt[i] = c;

    float alvoAbs = fabs(fator[i]) * velAlvo;
    // Rampa de aceleração da referência.
    refAbs[i] += limitar(alvoAbs - refAbs[i], -ACEL * dt, ACEL * dt);
    float vProj = velMedida[i] * (fator[i] > 0 ? 1.0 : -1.0);
    float erro = refAbs[i] - vProj;
    // Derivada sobre a medida para evitar picos na mudança da referência.
    float derivada = (vProj - vProjAnt[i]) / dt;
    vProjAnt[i] = vProj;

    float ff = ffZona + refAbs[i] / ffGanho;
    float u = ff + kp * erro + ki * integral[i] - kd * derivada;

    // Anti-windup: limita a integração durante saturação e aceleração.
    bool saturaAlto = u > pwmMax;
    bool saturaBaixo = u < PWM_MIN_PADRAO;

    bool subindo = fabs(alvoAbs - refAbs[i]) > 1.0;
    if (!subindo && (!saturaAlto || erro < 0) && (!saturaBaixo || erro > 0)) integral[i] += erro * dt;
    if (ki > 0) integral[i] = limitar(integral[i], -INTEG_MAX_PWM / ki, INTEG_MAX_PWM / ki);

    u = ff + kp * erro + ki * integral[i] - kd * derivada;
    pwmSaida[i] = (int)(limitar(u, PWM_MIN_PADRAO, pwmMax) + 0.5);
    analogWrite(RODAS[i].en, pwmSaida[i]);
  }
  if (logPid) {
    Serial.print(F("PIDLOG t="));
    Serial.print((long)agora);
    Serial.print(F(" ref_esq="));
    Serial.print((long)refAbs[0]);
    Serial.print(F(" ref_dir="));
    Serial.print((long)refAbs[1]);
    Serial.print(F(" vel_esq="));
    Serial.print((long)velMedida[0]);
    Serial.print(F(" vel_dir="));
    Serial.print((long)velMedida[1]);
    Serial.print(F(" pwm_esq="));
    Serial.print(pwmSaida[0]);
    Serial.print(F(" pwm_dir="));
    Serial.println(pwmSaida[1]);
  }
}

void responderOk(const char *texto) {
  Serial.print(F("OK "));
  Serial.println(texto);
}

// TEL: modo, movimento, pulsos dos servos, encoders, velocidades e PWM.
void enviarTelemetria() {
  Serial.print(F("TEL modo="));
  Serial.print(modoAutomatico ? F("AUTOMATICO") : F("MANUAL"));
  Serial.print(F(" andando="));
  Serial.print(andando ? 1 : 0);
  for (int i = 0; i < 4; i++) {
    Serial.print(F(" s"));
    Serial.print(i);
    Serial.print(F("="));
    Serial.print(pulsos[i]);
  }
  Serial.print(F(" enc_esq="));
  Serial.print(lerContagem(0));
  Serial.print(F(" enc_dir="));
  Serial.print(lerContagem(1));
  Serial.print(F(" vel_esq="));
  Serial.print((long)velMedida[0]);
  Serial.print(F(" vel_dir="));
  Serial.print((long)velMedida[1]);
  Serial.print(F(" pwm_esq="));
  Serial.print(pwmSaida[0]);
  Serial.print(F(" pwm_dir="));
  Serial.print(pwmSaida[1]);
  Serial.println();
}

// Valida quantidade, faixa e formato dos parâmetros numéricos.
bool lerNumeros(const char *p, int n, float *v, const float *minimo, const float *maximo) {
  char *fim;
  for (int k = 0; k < n; k++) {
    v[k] = strtod(p, &fim);
    if (fim == p || !(v[k] >= minimo[k] && v[k] <= maximo[k])) return false;
    p = fim;
  }
  while (*p == ' ') p++;
  return *p == '\0';
}

// Interpreta os comandos recebidos do Raspberry Pi ou Monitor Serial.
void processarComando(const char* texto) {

  if (strcmp_P(texto, PSTR("PING")) == 0) {
    Serial.println(F("PONG"));
    return;
  }

  // Testes individuais das rodas.
  if (strcmp_P(texto, PSTR("TESTE_ESQ")) == 0) {
    mover(0, 0);
    mover(1, 0);
    pararRoda(1);
    responderOk(texto);
    return;
  }

  if (strcmp_P(texto, PSTR("TESTE_DIR")) == 0) {
    mover(0, 0);
    mover(1, 0);
    pararRoda(0);
    responderOk(texto);
    return;
  }

  if (strcmp_P(texto, PSTR("STOP")) == 0) {
    mover(0, 0);
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("MODO_MANUAL")) == 0) {
    modoAutomatico = false;
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("MODO_AUTOMATICO")) == 0) {
    modoAutomatico = true;
    mover(0, 0);
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("LOCOMOCAO_FRENTE")) == 0) {
    mover(1, 0);
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("LOCOMOCAO_RE")) == 0) {
    mover(-1, 0);
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("LOCOMOCAO_ESQUERDA")) == 0) {
    mover(0, 1);
    responderOk(texto);
    return;
  }
  if (strcmp_P(texto, PSTR("LOCOMOCAO_DIREITA")) == 0) {
    mover(0, -1);
    responderOk(texto);
    return;
  }

  // VEL: referência em contagens/s.
  if (strncmp_P(texto, PSTR("VEL "), 4) == 0) {
    char *fim;
    long v = strtol(texto + 4, &fim, 10);
    if (fim == texto + 4 || *fim != '\0' || v < 50 || v > 1800) {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }
    velAlvo = v;
    Serial.print(F("OK VEL "));
    Serial.println(v);
    return;
  }

  // PWMMAX: limite superior do PWM.
  if (strncmp_P(texto, PSTR("PWMMAX "), 7) == 0) {
    char *fim;
    long v = strtol(texto + 7, &fim, 10);
    if (fim == texto + 7 || *fim != '\0' || v < 40 || v > 255) {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }
    pwmMax = v;
    Serial.print(F("OK PWMMAX "));
    Serial.println(v);
    return;
  }

  // PRAZO: validade do movimento em ms; valores longos apenas em bancada.
  if (strncmp_P(texto, PSTR("PRAZO "), 6) == 0) {
    char *fim;
    long v = strtol(texto + 6, &fim, 10);
    if (fim == texto + 6 || *fim != '\0' || v < 250 || v > 5000) {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }
    prazoMs = v;
    Serial.print(F("OK PRAZO "));
    Serial.println(v);
    return;
  }

  // PID kp ki kd: ajuste dos ganhos.
  if (strncmp_P(texto, PSTR("PID "), 4) == 0) {
    static const float MIN3[3] = {0, 0, 0};
    static const float MAX3[3] = {100, 100, 100};

    float g[3];

    if (!lerNumeros(texto + 4, 3, g, MIN3, MAX3)) {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }

    kp = g[0];
    ki = g[1];
    kd = g[2];

    for (int i = 0; i < N_RODAS; i++) integral[i] = 0;

    Serial.print(F("OK PID "));
    Serial.print(kp, 3);
    Serial.print(F(" "));
    Serial.print(ki, 3);
    Serial.print(F(" "));
    Serial.println(kd, 3);
    return;
  }

  // FF zona ganho: ajuste do feedforward.
  if (strncmp_P(texto, PSTR("FF "), 3) == 0) {
    static const float MIN2[2] = {0, 1}, MAX2[2] = {200, 100};
    float f[2];
    if (!lerNumeros(texto + 3, 2, f, MIN2, MAX2)) {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }
    ffZona = f[0];
    ffGanho = f[1];
    Serial.print(F("OK FF "));
    Serial.print(ffZona, 1);
    Serial.print(F(" "));
    Serial.println(ffGanho, 1);
    return;
  }

  // LOG 1/0: ativa ou desativa os registros do PID.
  if (strncmp_P(texto, PSTR("LOG "), 4) == 0) {
    if ((texto[4] != '0' && texto[4] != '1') || texto[5] != '\0') {
      Serial.println(F("ERRO: valor invalido"));
      return;
    }
    logPid = (texto[4] == '1');
    Serial.print(F("OK LOG "));
    Serial.println(logPid ? F("1") : F("0"));
    return;
  }

  int canal, pulso;
  char extra;

  // S canal pulso: índice lógico do servo e largura do pulso em us.
  if (sscanf_P(texto, PSTR("S %d %d %c"),
    &canal, &pulso, &extra) == 2) {

    if (canal >= 0 && canal <= 3 &&
      pulso >= MINIMOS[canal] &&
      pulso <= MAXIMOS[canal]) {

      if (!verificarPCA()) {
        pcaPresente = false;
        Serial.println(F("ERRO: PCA9685 ausente"));
        return;
      }

      if (!pcaPresente) {
        if (!inicializarPCA()) {
          Serial.println(F("ERRO: falha ao inicializar PCA9685"));
          return;
        }
      }

      pwm.writeMicroseconds(CANAIS_SERVO[canal], pulso);
      pulsos[canal] = pulso;

      Serial.print(F("OK SERVO "));
      Serial.print(canal);
      Serial.print(F(" PULSO "));
      Serial.println(pulso);

    }
    else {
      Serial.println(F("ERRO: valor invalido"));
    }

  }
  else {
    Serial.println(F("ERRO: comando desconhecido"));
  }
}

// Recebe comandos sem bloquear e descarta linhas maiores que o buffer.
void lerSerial() {
  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\n') {
      if (linhaLonga) {
        Serial.println(F("ERRO: comando longo"));
        linhaLonga = false;
      }
      else {
        comando[indice] = '\0';
        processarComando(comando);
      }
      indice = 0;
    }

    else if (c != '\r') {
      if (indice < (int)sizeof(comando) - 1) {
        comando[indice++] = c;
      }
      else {

        linhaLonga = true;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("INICIANDO"));
  Wire.begin();

  // Evita travamento indefinido do barramento I2C.
  Wire.setWireTimeout(25000, true);

  for (int i = 0; i < N_RODAS; i++) {
    pinMode(RODAS[i].en, OUTPUT);
    pinMode(RODAS[i].in1, OUTPUT);
    pinMode(RODAS[i].in2, OUTPUT);
  }
  mover(0, 0);

  for (int i = 0; i < N_RODAS; i++) {
    pinMode(RODAS[i].encA, INPUT_PULLUP);
    pinMode(RODAS[i].encB, INPUT_PULLUP);
  }
  noInterrupts();
  // Habilita interrupções nas quatro fases dos encoders.
  PCMSK2 = _BV(PCINT18) | _BV(PCINT19) | _BV(PCINT20) | _BV(PCINT23);
  PCIFR = _BV(PCIF2);
  uint8_t p = PIND;
  estadoEnc[0] = ((p >> 2) & 1) * 2 + ((p >> 3) & 1);
  estadoEnc[1] = ((p >> 4) & 1) * 2 + ((p >> 7) & 1);
  PCICR |= _BV(PCIE2);
  interrupts();

  if (!inicializarPCA()) {
    Serial.println(F("AVISO: PCA9685 nao detectada"));
  }

  pinMode(pino_trigger, OUTPUT);
  digitalWrite(pino_trigger, LOW);
  pinMode(pino_echo, INPUT);

  // Retira o MPU6050 do modo de repouso.
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  Serial.println(F("ARDUINO_PRONTO"));
}

void loop() {

  lerSerial();

  // Watchdog: para a locomoção se os comandos não forem renovados.
  if (andando && (long)(millis() - fimMovimento) >= 0) mover(0, 0);

  if (andando && (long)(millis() - proximoPid) >= 0) passoPid();

  if ((long)(millis() - proximaTelemetria) >= 0) {
    enviarTelemetria();
    proximaTelemetria = millis() + TELEMETRIA_MS;
  }

  if (millis() - ultimaLeitura >= SENSORES_MS) {
    ultimaLeitura = millis();
    lerSensores();
  }

}
