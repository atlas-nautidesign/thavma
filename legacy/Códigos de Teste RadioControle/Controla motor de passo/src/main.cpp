#include <sbus.h>

// ---------- Pinos do EasyDriver ----------
const int STEP_PIN   = 18;
const int DIR_PIN    = 19;
const int ENABLE_PIN = 21;

// ---------- SBUS ----------
bfs::SbusRx sbus_rx(&Serial2, 16, 17, true);

// ---------- Valores reais do seu canal 1 ----------
const int CANAL_MOTOR  = 0;
const int VAL_DIREITA  = 550;
const int VAL_MEIO     = 1220;
const int VAL_ESQUERDA = 1925;

const int ZONA_MORTA = 20;

// ---------- Velocidade ----------
const int VEL_MIN = 100;
const int VEL_MAX = 1000;
const int VEL_PARADO = 0; // 0 = sinaliza "motor parado", tratado separadamente

// ---------- Estado atual (atualizado pela leitura do SBUS, usado pelo gerador de pulso) ----------
volatile int delayAtualMicros = VEL_PARADO;
volatile int direcaoAtual = HIGH;
volatile bool motorParado = true;

void setup() {
  Serial.begin(115200);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);

  sbus_rx.Begin();
}

void loop() {
  // ---------- Leitura do controle (só roda quando chega frame novo) ----------
  if (sbus_rx.Read()) {
    bfs::SbusData dados = sbus_rx.data();
    int valorCanal = dados.ch[CANAL_MOTOR];
    int desvio = valorCanal - VAL_MEIO;

    if (abs(desvio) < ZONA_MORTA) {
      motorParado = true;
    } else {
      motorParado = false;
      if (desvio > 0) {
        direcaoAtual = HIGH;
        int magnitude = constrain(desvio, ZONA_MORTA, VAL_ESQUERDA - VAL_MEIO);
        delayAtualMicros = map(magnitude, ZONA_MORTA, VAL_ESQUERDA - VAL_MEIO, VEL_MAX, VEL_MIN);
      } else {
        direcaoAtual = LOW;
        int magnitude = constrain(abs(desvio), ZONA_MORTA, VAL_MEIO - VAL_DIREITA);
        delayAtualMicros = map(magnitude, ZONA_MORTA, VAL_MEIO - VAL_DIREITA, VEL_MAX, VEL_MIN);
      }
    }
  }

  // ---------- Geração de pulso (roda em TODO ciclo do loop, sempre) ----------
  if (motorParado) {
    return;
  }

  digitalWrite(DIR_PIN, direcaoAtual);

  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(delayAtualMicros);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(delayAtualMicros);
}
