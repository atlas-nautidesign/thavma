#include <Arduino.h>
#include <OneWire.h> 
#include <Wire.h> 
#include <AS5600.h> 
#include "freertos/FreeRTOS.h" 
#include "freertos/task.h"
#include <sbus.h>

//inicilaização structs maquinas de estado
//======================================================================
// SISTEMA
//======================================================================

enum Modes
{
    INIT = 0,
    WAIT_RADIO = 1,
    IDLE = 2,
    ARMING = 3,
    SOFTSTART = 4,
    RUNNING = 5,
    STOPPING = 6,
    FAULT = 7
};

struct Status
{
    Modes state = INIT;

    bool emergency = false;
    bool radioConnected = false;
    bool radioFailsafe = false;

    bool overCurrent = false;
    bool overTemperature = false;

    bool motorEnabled = false;

    unsigned long bootTime = 0;
};
Status status;


//======================================================================
// COMANDOS DO RÁDIO
//======================================================================

struct RadioData
{
    int steeringRaw = 0;
    int throttleRaw = 0; //Atenção valores Raw são os lidos diretamente do rádio, sem normalização ou deadzone aplicada
    float steering = 0.0f;
    float throttle = 0.0f; //Valores normalizados de -1 a 1, considerando deadzone e limites do rádio

    bool connected = false;
    bool failsafe = false;

    unsigned long lastPacket = 0;
};
RadioData radio;



//======================================================================
// MOTOR DC
//======================================================================

struct MotorDC
{
    //--------------------
    // Referências
    //--------------------
    const int baseFreq = 16000; 
    const int resolutionPWM = 8;
    int targetPWM = 0; // intenção
    float targetCurrent = 0.0f;

    //--------------------
    // Valores reais
    //--------------------

    int pwm = 0; //0-255      // execução atual
    float current = 0.0f;     //feedback
    float rpm = 0.0f;

    //--------------------
    // Estado
    //--------------------

    int direction = 0;        // -1 / 0 / +1

    bool enabled = false;

} motor;


//======================================================================
// MOTOR DE PASSO
//======================================================================

struct StepperMotor
{
    float targetAngle = 0.0f;

    float currentAngle = 0.0f;

    int currentStep = 0;

    int stepsPerRevolution = 200;

    bool enabled = true;

} stepper;

struct ChannelConfig
{
    int min;
    int center;
    int max;
    int deadzone;
};

ChannelConfig dcChannel =
{
    320,
    960,
    1745,
    120
};

ChannelConfig stepChannel =
{
    550,
    1220,
    1925,
    40
};

//======================================================================
// SENSORES
//======================================================================

struct SensorData
{
    float current = 0.0f;

    float temperature = 0.0f;
    
    float rpm = 0.0f;

    float angle = 0.0f;

} sensor;

//======================================================================
// PID
//======================================================================

struct PIDController
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;

    float error = 0.0f;

    float previousError = 0.0f;

    float integral = 0.0f;

    float derivative = 0.0f;

    float output = 0.0f;

};

PIDController pidCurrent;


//======================================================================
// SOFT START
//======================================================================

struct SoftStart {
    bool enabled = true;
    float throttleReference = 0.0f; // Vai subir aos poucos de 0 até o valor do rádio
    float rampRate = 0.5f;          // Velocidade da rampa (ajuste na bancada)
    float maxCurrent = 28.0f;
};
SoftStart softStart;


//======================================================================
// TELEMETRIA
//======================================================================

struct Telemetry
{
    unsigned long lastUpdate = 0;

    unsigned long period = 100;

} telemetry;

struct Supervisor
{
    bool startRequest = false;

    bool stopRequest = false;

    bool faultRequest = false;

    bool enablePID = false;

    bool enableSoftStart = false;

    bool enableMotor = false;

} supervisor;

//======================================================================
// PINOUTS
//======================================================================
// Pinos Uart 2 Fly to ground
#define RX_PIN 16 
#define TX_PIN 17 
HardwareSerial RadioUART(2);
bfs::SbusRx sbus_rx(&RadioUART, RX_PIN, TX_PIN, true);
//incialização do objeto sbus_rx Radio com os pinos RX e TX do ESP32 e inversão de sinal habilitada

#define TX_TELEMETRY 25   // ou qualquer GPIO livre
HardwareSerial TelemetryUART(1);


//Pinos Motor DC (BTS7960)
#define RPWM_PIN 26
#define LPWM_PIN 27
#define REN_PIN 14 //PARA FRENTE
#define LEN_PIN 12 //PARA TRÁS

//Pinos Sensores
#define ACS_PIN 32 // sensor corrente
#define ONE_WIRE_BUS 4 //sensores temperatura
OneWire ds(ONE_WIRE_BUS);
#define RPM_PIN 13 //Sensor RPM


// Sensor angular as5600 
#define I2C_SDA 22
#define I2C_SCL 23
#define AS5600_ADDRESS  0x36

//Pinos Motor de Passo
#define STEP_PIN 18 
#define DIR_PIN 19 
#define EN_PIN 21

//======================================================================
// PROTÓTIPOS - SUPERVISOR
//======================================================================

void supervisorTask(void *pvParameters);
void updateStateMachine();
void checkProtections();
void emergencyStop();


//======================================================================
// PROTÓTIPOS - RÁDIO SBUS
//======================================================================

void initRadio();
void updateRadio();
bool isRadioConnected();
bool isRadioFailsafe();
void processRadioCommands();
int normalizeChannel(int value, ChannelConfig &cfg);

//======================================================================
// PROTÓTIPOS - MOTOR DC
//======================================================================

void motorTask(void *pvParameters); // - lê input (radio / PID / state machine)
                                    //- chama updateMotor()
                                    //- chama proteção
                                    //- chama writeMotorPWM()
void updateMotor(); // - calcula targetPWM final - aplica softstart - aplica limitação por corrente
void writeMotorPWM(); // - só escreve no ledc - só decide RPWM/LPWM - zero lógica
void setMotor(float input); // - decide direção e pwm final - só escreve em motor struct
void enableMotor(); 
void disableMotor(); // - só habilita/desabilita o motor (REN/LEN) - não mexe no ledc
float resolveMotorCommand(); // - decide input final do motor (radio / PID / state machine) - só retorna float

//======================================================================
// PROTÓTIPOS - MOTOR DE PASSO
//======================================================================

void stepperTask(void *pvParameters);

void updateStepper();


//======================================================================
// PROTÓTIPOS - PID
//======================================================================

void initPID();
void resetPID();

float computePID(float reference, float measurement);


//======================================================================
// PROTÓTIPOS - SOFT START
//======================================================================

void initSoftStart();

void updateSoftStart();


//======================================================================
// PROTÓTIPOS - SENSORES
//======================================================================

void currentSensorTask(void *pvParameters);
void sensorTask(void *pvParameters);

void updateSensors();

float readCurrent();

float readTemperature();

float readRPM();

float readAngle();


//======================================================================
// PROTÓTIPOS - TELEMETRIA
//======================================================================

void telemetryTask(void *pvParameters);

void sendTelemetry();

//======================================================================
// PROTÓTIPOS - INTERRUPÇÕES
//======================================================================

void IRAM_ATTR rpmInterrupt();

void setup()
{
    // =========================================================
    // SERIAL DEBUG
    // =========================================================
    
    delay(200);

    // =========================================================
    // BOOT TIME SYSTEM
    // =========================================================
    status.bootTime = millis();
    status.state = INIT;

    // =========================================================
    // GPIO MOTOR DC (BTS7960)
    // =========================================================
    pinMode(REN_PIN, OUTPUT);
    pinMode(LEN_PIN, OUTPUT);

    digitalWrite(REN_PIN, LOW);
    digitalWrite(LEN_PIN, LOW);

    ledcSetup(0, motor.baseFreq, motor.resolutionPWM);   // RPWM
    ledcSetup(1, motor.baseFreq, motor.resolutionPWM);   // LPWM

    ledcAttachPin(RPWM_PIN, 0);
    ledcAttachPin(LPWM_PIN, 1);

    


    // =========================================================
    // MOTOR DE PASSO
    // =========================================================
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(EN_PIN, OUTPUT);

    digitalWrite(EN_PIN, LOW); // habilitado por padrão


    // =========================================================
    // SENSOR DE CORRENTE / ANALÓGICO
    // =========================================================
    pinMode(ACS_PIN, INPUT);


    // =========================================================
    // RPM INTERRUPT
    // =========================================================
    pinMode(RPM_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RPM_PIN), rpmInterrupt, FALLING);


    // =========================================================
    // I2C - AS5600
    // =========================================================
    Wire.begin(I2C_SDA, I2C_SCL);


    // =========================================================
    // RADIO (SBUS)
    // =========================================================
    initRadio();


    // =========================================================
    // PID / CONTROLE
    // =========================================================
    initPID();
    initSoftStart();


    // =========================================================
    // ESTADO INICIAL DO SISTEMA
    // =========================================================
    status.state = WAIT_RADIO;


    // =========================================================
    // TASKS FREERTOS
    // =========================================================

    xTaskCreatePinnedToCore(
        supervisorTask,
        "supervisorTask",
        4096,
        NULL,
        3,
        NULL,
        1
    );

    xTaskCreatePinnedToCore(
        motorTask,
        "motorTask",
        4096,
        NULL,
        3,
        NULL,
        1
    );

    xTaskCreatePinnedToCore(
        stepperTask,
        "stepperTask",
        4096,
        NULL,
        2,
        NULL,
        1
    );

    xTaskCreatePinnedToCore(
        sensorTask,
        "sensorTask",
        4096,
        NULL,
        2,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        telemetryTask,
        "telemetryTask",
        4096,
        NULL,
        1,
        NULL,
        0
    );

      // no setup
      xTaskCreatePinnedToCore(
      currentSensorTask,
      "currentSensorTask",
      2048,
      NULL,
      2,
      NULL,
      0
);


    // =========================================================
    // FINALIZAÇÃO SEGURA
    // =========================================================
    emergencyStop(); // garante tudo desligado no boot

    TelemetryUART.println("[SYSTEM] INIT COMPLETE -> WAIT_RADIO");
}

void loop() {
    // 1. Lê os pacotes crus do rádio
    updateRadio();

    // 2. Transforma em valores de -1.0 a +1.0 (Resolvemos o bug fantasma!)
    processRadioCommands();

    // 3. Pensa no que fazer (Máquina de Estados)
    updateStateMachine();

    // 4. Respira para não travar o microcontrolador (Roda a 100Hz)
    vTaskDelay(pdMS_TO_TICKS(10)); 
}

// ---------------------
// Inicio funções de radio
// ---------------------
void initRadio()
{
    // SBUS já configurado pelo hardware serial externo (Serial2)
    RadioUART.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
    TelemetryUART.begin(115200, SERIAL_8N1, -1, TX_TELEMETRY);
    radio.connected = false;
    radio.failsafe = true;
    radio.lastPacket = millis();
    TelemetryUART.println("Telemetria INIT OK");
}

void updateRadio()
{
    // =====================================================
    // LEITURA (SBUS já vem pronto na lib)
    // =====================================================
    if (sbus_rx.Read())
    {
        bfs::SbusData data = sbus_rx.data();

        radio.steeringRaw = data.ch[0]; //Analogico do controle horizontal
        radio.throttleRaw = data.ch[2]; //Analogico do controle vertical

        radio.failsafe = data.failsafe;

        radio.lastPacket = millis();

        // rádio vivo
        radio.connected = true;
    }

    // =====================================================
    // TIMEOUT (perda de sinal real)
    // =====================================================
    if (millis() - radio.lastPacket > 100)
    {
        radio.connected = false;
        radio.failsafe = true;
    }

    // =====================================================
    // TELEMETRIA INTERNA
    // =====================================================
    // nada de decisão aqui, só estado bruto
}

void processRadioCommands()
{
    int t = normalizeChannel(radio.throttleRaw, dcChannel);
    int s = normalizeChannel(radio.steeringRaw, stepChannel);

    //escala final padronizada de -1 a 1 
    float range = (t >= 0)
    ? (dcChannel.max - dcChannel.center)
    : (dcChannel.center - dcChannel.min);
    radio.throttle = (float)t / (float)range;

    range = (s >= 0)
    ? (stepChannel.max - stepChannel.center)
    : (stepChannel.center - stepChannel.min);
    radio.steering = (float)s / (float)range;      
}

int normalizeChannel(int value, ChannelConfig &cfg) //recebe dados armazenados do rádio e normaliza para o range de controle do sistema, considerando deadzone e limites
{
    int d = value - cfg.center;

    if (abs(d) <= cfg.deadzone)
        return 0;

    // remove deadzone “fisicamente”
    if (d > 0)
        d -= cfg.deadzone;
    else
        d += cfg.deadzone;

    // escala assimétrica corrigida
    if (d > 0)
    {
        int range = cfg.max - cfg.center;
        return constrain(d, 0, range);
    }
    else
    {
        int range = cfg.center - cfg.min;
        return constrain(d, -range, 0);
    }
}

bool isRadioConnected() //função getter para ver se radio está conectado
{
    return radio.connected;
}

bool isRadioFailsafe() //função getter para ver se radio está em failsafe
{
    return radio.failsafe;
}

void motorTask(void *pvParameters) {
    while (1) {
        if (!motor.enabled) {
            disableMotor();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        
        // 1. Atualiza a rampa de aceleração baseada no rádio
        updateSoftStart();

        // 2. Decide o que mandar pro motor baseado na rampa e no estado
        float var = resolveMotorCommand();
        
        // 3. Aplica a direção e restrições de PWM
        setMotor(var);
        
        // 4. Mistura com PID de segurança (se a corrente passar do limite)
        updateMotor();
        
        // 5. Escreve o sinal físico nos pinos
        writeMotorPWM();

        vTaskDelay(pdMS_TO_TICKS(5)); // Roda a ~200Hz
    }
}

void setMotor(float input)
{
    // deadzone final de segurança
    if (abs(input) < 0.05f)
    {
        motor.direction = 0;
        motor.targetPWM = 0;
        return;
    }

    motor.direction = (input >= 0) ? 1 : -1;
    motor.targetPWM = (int)(abs(input) * 255.0f);

    motor.targetPWM = constrain(motor.targetPWM, 0, 255);
}

float resolveMotorCommand() {
    switch (status.state) {
        case IDLE:
            softStart.throttleReference = 0.0f;
            return 0.0f; 

        case SOFTSTART:
        case RUNNING:
            return softStart.throttleReference; // Agora só retorna a referência. Quem muda de estado é o updateStateMachine

        case STOPPING:
        case FAULT:
        default:
            softStart.throttleReference = 0.0f;
            return 0.0f;
    }
}

void updateMotor() {
    // 1. Comando base vindo do rádio (setMotor)
    int base = motor.targetPWM;
    float pidOut = 0;

    // 2. Proteção PID (Atua apenas se a corrente ameaçar passar do limite)
    if (motor.current > softStart.maxCurrent) {
        // A referência é o limite máximo (ex: 28A). O PID calcula o quanto precisa "tirar"
        pidOut = computePID(softStart.maxCurrent, motor.current); 
    } else {
        pidCurrent.integral = 0; // Zera o acumulador se tudo estiver bem
    }

    // 3. Mistura: PWM base - Corte do PID (pidOut será negativo porque erro é negativo)
    motor.pwm = base + (int)pidOut;

    // 4. Limites finais (nunca menor que 0, nunca maior que 255)
    motor.pwm = constrain(motor.pwm, 0, 255);

    // 5. Hard Fallback (Corte seco se o PID não der conta)
    if (status.overCurrent) {
        motor.pwm = 0;
    }
}

void writeMotorPWM()
{
    // Se o motor está desligado OU o comando é zero, corta os ENABLES para o barco ir no embalo
    if (!motor.enabled || motor.pwm == 0)
    {
        ledcWrite(0, 0);
        ledcWrite(1, 0);
        digitalWrite(REN_PIN, LOW);
        digitalWrite(LEN_PIN, LOW);
        return;
    }

    int pwm = constrain(motor.pwm, 0, 255);

    // Se temos movimento, garantimos os Enables ligados
    digitalWrite(REN_PIN, HIGH);
    digitalWrite(LEN_PIN, HIGH);

    if (motor.direction > 0)
    {
        ledcWrite(0, pwm);
        ledcWrite(1, 0);
    }
    else if (motor.direction < 0)
    {
        ledcWrite(0, 0);
        ledcWrite(1, pwm);
    }
}

void enableMotor()
{
    motor.enabled = true;
    // Não liga os pinos fisicamente aqui, deixamos a writeMotorPWM cuidar disso
}
void disableMotor() 
{
    motor.enabled = false;
    motor.pwm = 0;
    ledcWrite(0, 0);
    ledcWrite(1, 0);
    digitalWrite(REN_PIN, LOW);
    digitalWrite(LEN_PIN, LOW);
}

void initPID() {
    // Valores base sugeridos. 
    // O Kp está baixo de propósito. Se a corrente passar de 28A, 
    // o PID vai subtrair PWM suavemente para baixar a corrente.
    pidCurrent.kp = 1.5f; 
    pidCurrent.ki = 0.2f;
    pidCurrent.kd = 0.05f;
    
    pidCurrent.error = 0.0f;
    pidCurrent.previousError = 0.0f;
    pidCurrent.integral = 0.0f;
    pidCurrent.derivative = 0.0f;
    pidCurrent.output = 0.0f;
}

void updateStateMachine()
{
    switch (status.state)
    {
        case INIT:
            status.state = WAIT_RADIO;
            break;

        case WAIT_RADIO:
            if (isRadioConnected())
                status.state = IDLE;
            break;

        case IDLE:
            if (!isRadioConnected() || isRadioFailsafe())
            {
                status.state = FAULT;
                return;
            }
            // Espera armamento (piloto deu um toque para frente)
            if (radio.throttle > 0.05f) 
            {
                status.state = ARMING;
            }
            break;

        case ARMING:
            softStart.throttleReference = 0.0f; // CORRIGIDO: era currentReference
            pidCurrent.integral = 0.0f;
            enableMotor();
            status.state = SOFTSTART;
            break;

        case SOFTSTART:
            // Transição segura de task: checa se a rampa já alcançou o controle
            if (abs(softStart.throttleReference - radio.throttle) < 0.01f) {
                status.state = RUNNING;
            }
            break;

        case RUNNING:
            // Se cair o sinal no meio do lago, vai pra falha imediatamente
            if (!isRadioConnected() || isRadioFailsafe()) {
                status.state = FAULT;
            }
            // Se o piloto tirar a mão do controle (zero), o sistema entra em repouso
            else if (abs(radio.throttle) < 0.05f && abs(softStart.throttleReference) < 0.05f) {
                status.state = IDLE;
            }
            break;

        case STOPPING:
            break;

        case FAULT:
            emergencyStop();
            // ROTA DE FUGA: Se o rádio reconectar E o acelerador estiver seguro (zerado), permite reiniciar
            if (isRadioConnected() && !isRadioFailsafe() && abs(radio.throttle) < 0.05f) {
                status.state = IDLE;
            }
            break;

        default:
            status.state = FAULT;
            break;
    }
}



void emergencyStop()
{
    disableMotor();
    digitalWrite(REN_PIN, LOW);
    digitalWrite(LEN_PIN, LOW);
}


float computePID(float reference, float measurement)
{
    float error = reference - measurement;

    pidCurrent.integral += error;
    pidCurrent.integral = constrain(pidCurrent.integral, -100, 100);

    pidCurrent.derivative = error - pidCurrent.previousError;

    pidCurrent.output =
        pidCurrent.kp * error +
        pidCurrent.ki * pidCurrent.integral +
        pidCurrent.kd * pidCurrent.derivative;

    pidCurrent.previousError = error;

    return pidCurrent.output;
}

void currentSensorTask(void *pvParameters)
{
    float filteredCurrent = 0.0f; 
    const float alpha = 0.1f; // Fator de suavização. Se a leitura estiver com muito ruído, abaixe para 0.05f.

    while (1)
    {
        int adc = analogRead(ACS_PIN);
        float voltage = adc * (3.3f / 4095.0f);
        
        float offset = 1.65f;      
        float sensitivity = 0.1f;  

        float instantCurrent = (voltage - offset) / sensitivity;

        // Mistura 10% da leitura nova com 90% da leitura antiga (Filtro exponencial)
        filteredCurrent = (alpha * instantCurrent) + ((1.0f - alpha) * filteredCurrent);

        motor.current = filteredCurrent;
        sensor.current = filteredCurrent;

        vTaskDelay(pdMS_TO_TICKS(10)); // Roda cravado a 100 Hz
    }
}

void updateSoftStart() {
    if (!softStart.enabled) {
        softStart.throttleReference = radio.throttle; // Se desligado, repassa direto
        return;
    }

    float step = softStart.rampRate * 0.005f; 

    // =================================================================
    // 1. PROTEÇÃO CONTRA ESTALO (CRUZAMENTO DE ZERO)
    // =================================================================
    // Se está indo para frente e pede ré, OU indo de ré e pede frente:
    if ((softStart.throttleReference > 0.0f && radio.throttle < 0.0f) || 
        (softStart.throttleReference < 0.0f && radio.throttle > 0.0f)) {
        
        softStart.throttleReference = 0.0f; // Corta para 0 (embalo) imediatamente
        return; // No próximo ciclo (5ms) ele inicia a rampa na nova direção
    }

    // =================================================================
    // 2. MOVIMENTO PARA FRENTE
    // =================================================================
    if (radio.throttle >= 0.0f && softStart.throttleReference >= 0.0f) {
        if (radio.throttle > softStart.throttleReference) {
            softStart.throttleReference += step; // Acelera suave
            if (softStart.throttleReference > radio.throttle) {
                softStart.throttleReference = radio.throttle;
            }
        } else {
            softStart.throttleReference = radio.throttle; // Tira o pé = embalo imediato
        }
    }
    // =================================================================
    // 3. MOVIMENTO PARA TRÁS (RÉ)
    // =================================================================
    else if (radio.throttle <= 0.0f && softStart.throttleReference <= 0.0f) {
        // Lembrete matemático: -1.0 é MENOR que -0.5
        if (radio.throttle < softStart.throttleReference) { 
            softStart.throttleReference -= step; // Acelera suave na ré
            if (softStart.throttleReference < radio.throttle) {
                softStart.throttleReference = radio.throttle;
            }
        } else {
            softStart.throttleReference = radio.throttle; // Tira o pé da ré = embalo imediato
        }
    }
}

void initSoftStart() {
    softStart.enabled = true;
    softStart.throttleReference = 0.0f; // Garante que a rampa nasce zerada no boot
    
    // Esse é o multiplicador da rampa. 
    // Comece com 2.0f na bancada amanhã. 
    // Se achar muito lento, suba para 5.0f. Se achar muito rápido, caia para 1.0f.
    softStart.rampRate = 2.0f; 
    
    softStart.maxCurrent = 28.0f; // Limite de segurança para o PID que fizemos antes
}

// ==========================================
// TASKS TEMPORÁRIAS (Evita erro do compilador)
// ==========================================
void supervisorTask(void *pvParameters) {
    while(1) { vTaskDelay(pdMS_TO_TICKS(100)); }
}

void stepperTask(void *pvParameters) {
    while(1) { vTaskDelay(pdMS_TO_TICKS(100)); }
}

void sensorTask(void *pvParameters) {
    while(1) { vTaskDelay(pdMS_TO_TICKS(100)); }
}

void telemetryTask(void *pvParameters) {
    while(1) { vTaskDelay(pdMS_TO_TICKS(100)); }
}

void IRAM_ATTR rpmInterrupt() {
    // Escreva a lógica de contagem de RPM aqui depois
}