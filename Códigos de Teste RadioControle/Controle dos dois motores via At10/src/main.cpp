#include <Arduino.h>
#include <sbus.h>

// ====================================================
// ---------- Pinos do EasyDriver (Motor de Passo) ----------
// ====================================================
const int STEP_PIN   = 18;
const int DIR_PIN    = 19;
const int ENABLE_PIN = 21;

// ====================================================
// ---------- Pinos da Ponte H HW-039 (Motor DC) ----------
// ====================================================
const int RPWM_PIN = 26;
const int LPWM_PIN = 27;
// R_EN e L_EN ligados fisicamente no positivo -> sempre habilitados

// ====================================================
// ---------- SBUS ----------
// ====================================================
bfs::SbusRx sbus_rx(&Serial2, 16, 17, true);

// ---------- Canal 1: Motor de Passo ----------
const int CANAL_PASSO    = 0;
const int PASSO_DIREITA  = 550;
const int PASSO_MEIO     = 1220;
const int PASSO_ESQUERDA = 1925;
const int PASSO_ZONA_MORTA = 40;

const int PASSO_VEL_MIN = 50;
const int PASSO_VEL_MAX = 600;

// ---------- Canal 3: Motor DC ----------
const int CANAL_DC  = 2;
const int DC_FRENTE = 320;
const int DC_MEIO   = 960;
const int DC_RE     = 1745;
const int DC_ZONA_MORTA = 120;

const int PWM_MIN = 0;
const int PWM_MAX = 255;
const int DC_PASSO_RAMPA = 4;

// ====================================================
// ---------- Estado do Motor de Passo ----------
// ====================================================
int passoDelayMicros = 0;
int passoDirecao = HIGH;
bool passoParado = true;

// ====================================================
// ---------- Estado do Motor DC ----------
// ====================================================
float dcPwmAtual = 0;
int dcPwmAlvo = 0;
int dcUltimoValorAplicado = -999; // valor inválido inicial, força a primeira escrita

void setup() {
  // Motor de passo
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);

  // Motor DC
  pinMode(RPWM_PIN, OUTPUT);
  pinMode(LPWM_PIN, OUTPUT);
  analogWrite(RPWM_PIN, 0);
  analogWrite(LPWM_PIN, 0);

  sbus_rx.Begin();
}

// ====================================================
// ---------- Funções do Motor de Passo ----------
// ====================================================
void atualizarMotorPasso(int valorCanal) {
  int desvio = valorCanal - PASSO_MEIO;

  if (abs(desvio) < PASSO_ZONA_MORTA) {
    passoParado = true;
    return;
  }

  passoParado = false;

  if (desvio > 0) {
    passoDirecao = HIGH;
    int magnitude = constrain(desvio, PASSO_ZONA_MORTA, PASSO_ESQUERDA - PASSO_MEIO);
    passoDelayMicros = map(magnitude, PASSO_ZONA_MORTA, PASSO_ESQUERDA - PASSO_MEIO, PASSO_VEL_MAX, PASSO_VEL_MIN);
  } else {
    passoDirecao = LOW;
    int magnitude = constrain(abs(desvio), PASSO_ZONA_MORTA, PASSO_MEIO - PASSO_DIREITA);
    passoDelayMicros = map(magnitude, PASSO_ZONA_MORTA, PASSO_MEIO - PASSO_DIREITA, PASSO_VEL_MAX, PASSO_VEL_MIN);
  }
}

void gerarPulsoPasso() {
  if (passoParado) return;

  digitalWrite(DIR_PIN, passoDirecao);
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(passoDelayMicros);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(passoDelayMicros);
}

// ====================================================
// ---------- Funções do Motor DC ----------
// ====================================================
void atualizarMotorDC(int valorCanal) {
  int desvio = valorCanal - DC_MEIO;

  if (abs(desvio) < DC_ZONA_MORTA) {
    dcPwmAlvo = 0;
  } else if (desvio > 0) {
    int magnitude = constrain(desvio, DC_ZONA_MORTA, DC_RE - DC_MEIO);
    dcPwmAlvo = map(magnitude, DC_ZONA_MORTA, DC_RE - DC_MEIO, PWM_MIN, PWM_MAX);
  } else {
    int magnitude = constrain(abs(desvio), DC_ZONA_MORTA, DC_MEIO - DC_FRENTE);
    dcPwmAlvo = -map(magnitude, DC_ZONA_MORTA, DC_MEIO - DC_FRENTE, PWM_MIN, PWM_MAX);
  }
}

void aplicarRampaDC() {
  if (dcPwmAtual < dcPwmAlvo) {
    dcPwmAtual += DC_PASSO_RAMPA;
    if (dcPwmAtual > dcPwmAlvo) dcPwmAtual = dcPwmAlvo;
  } else if (dcPwmAtual > dcPwmAlvo) {
    dcPwmAtual -= DC_PASSO_RAMPA;
    if (dcPwmAtual < dcPwmAlvo) dcPwmAtual = dcPwmAlvo;
  }

  int v = (int)dcPwmAtual;

  // SÓ escreve no PWM se o valor mudou (regra que corrigiu o problema)
  if (v != dcUltimoValorAplicado) {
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
    dcUltimoValorAplicado = v;
  }
}

// ====================================================
// ---------- Loop principal ----------
// ====================================================
void loop() {
  if (sbus_rx.Read()) {
    bfs::SbusData dados = sbus_rx.data();

    atualizarMotorPasso(dados.ch[CANAL_PASSO]);
    atualizarMotorDC(dados.ch[CANAL_DC]);
  }

  // Executam em TODO ciclo do loop, independente de frame novo do SBUS
  gerarPulsoPasso();
  aplicarRampaDC();
}