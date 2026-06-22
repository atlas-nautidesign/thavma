#include <Arduino.h>
#include <sbus.h>

const int RPWM_PIN = 26;
const int LPWM_PIN = 27;

bfs::SbusRx sbus_rx(&Serial2, 16, 17, true);

const int CANAL_DC  = 2;
const int DC_FRENTE = 320;
const int DC_MEIO   = 960;
const int DC_RE     = 1745;
const int DC_ZONA_MORTA = 120;

const int PWM_MIN = 0;
const int PWM_MAX = 255;
const int DC_PASSO_RAMPA = 4;

float pwmAtual = 0;
int pwmAlvo = 0;
int ultimoValorAplicado = -999; // valor inválido inicial, força a primeira escrita

void setup() {
  pinMode(RPWM_PIN, OUTPUT);
  pinMode(LPWM_PIN, OUTPUT);
  analogWrite(RPWM_PIN, 0);
  analogWrite(LPWM_PIN, 0);

  sbus_rx.Begin();
}

void loop() {
  if (sbus_rx.Read()) {
    bfs::SbusData dados = sbus_rx.data();
    int valorCanal = dados.ch[CANAL_DC];
    int desvio = valorCanal - DC_MEIO;

    if (abs(desvio) < DC_ZONA_MORTA) {
      pwmAlvo = 0;
    } else if (desvio > 0) {
      int magnitude = constrain(desvio, DC_ZONA_MORTA, DC_RE - DC_MEIO);
      pwmAlvo = map(magnitude, DC_ZONA_MORTA, DC_RE - DC_MEIO, PWM_MIN, PWM_MAX);
    } else {
      int magnitude = constrain(abs(desvio), DC_ZONA_MORTA, DC_MEIO - DC_FRENTE);
      pwmAlvo = -map(magnitude, DC_ZONA_MORTA, DC_MEIO - DC_FRENTE, PWM_MIN, PWM_MAX);
    }
  }

  // Rampa
  if (pwmAtual < pwmAlvo) {
    pwmAtual += DC_PASSO_RAMPA;
    if (pwmAtual > pwmAlvo) pwmAtual = pwmAlvo;
  } else if (pwmAtual > pwmAlvo) {
    pwmAtual -= DC_PASSO_RAMPA;
    if (pwmAtual < pwmAlvo) pwmAtual = pwmAlvo;
  }

  int v = (int)pwmAtual;

  // -------- SÓ escreve no PWM se o valor mudou --------
  if (v != ultimoValorAplicado) {
    if (v > 0) {
      analogWrite(LPWM_PIN, 0);
      analogWrite(RPWM_PIN, v);
    } else if (v < 0) {
      analogWrite(RPWM_PIN, 0);
      analogWrite(LPWM_PIN, -v);
    } else {
      analogWrite(RPWM_PIN, 0);
      analogWrite(LPWM_PIN, 0);
    }
    ultimoValorAplicado = v;
  }

  delayMicroseconds(500); // pequena pausa, ajuda a estabilizar o ciclo do loop
}