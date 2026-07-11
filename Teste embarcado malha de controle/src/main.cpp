#include <Arduino.h>
#include <OneWire.h> 
#include <Wire.h> 
#include <AS5600.h> 
#include "freertos/FreeRTOS.h" 
#include "freertos/task.h"
#include <sbus.h>

//======================================================================
// SISTEMA - MÁQUINA DE ESTADOS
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
    int throttleRaw = 0; // Valores Raw lidos diretamente do rádio
    float steering = 0.0f;
    float throttle = 0.0f; // Valores normalizados de -1 a 1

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
    const int baseFreq = 16000; 
    const int resolutionPWM = 8;
    int targetPWM = 0; 
    float targetCurrent = 0.0f;

    int pwm = 0; // 0-255
    float current = 0.0f; 
    float rpm = 0.0f;

    int direction = 0; // -1 / 0 / +1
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

ChannelConfig dcChannel = { 320, 960, 1745, 120 };
ChannelConfig stepChannel = { 550, 1220, 1925, 40 };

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
    float throttleReference = 0.0f; 
    float rampRate = 0.5f;          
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
// PINOUTS E CONFIGURAÇÃO DE HARDWARE SERIAL
//======================================================================

#define RX_PIN 16 
#define TX_PIN 17 
HardwareSerial RadioUART(2);
bfs::SbusRx sbus_rx(&RadioUART, RX_PIN, TX_PIN, true);

#define TX_TELEMETRY 25   
HardwareSerial TelemetryUART(1);

// Pinos Motor DC (BTS7960)
#define RPWM_PIN 26
#define LPWM_PIN 27
#define REN_PIN 14 
#define LEN_PIN 12 

// Pinos Sensores
#define ACS_PIN 32 
#define ONE_WIRE_BUS 4 
OneWire ds(ONE_WIRE_BUS);
#define RPM_PIN 13 

// Sensor angular AS5600 
#define I2C_SDA 22
#define I2C_SCL 23
#define AS5600_ADDRESS  0x36

// Pinos Motor de Passo
#define STEP_PIN 18 
#define DIR_PIN 19 
#define EN_PIN 21

//======================================================================
// PROTÓTIPOS
//======================================================================
void supervisorTask(void *pvParameters);
void updateStateMachine();
void checkProtections();
void emergencyStop();

void initRadio();
void updateRadio();
bool isRadioConnected();
bool isRadioFailsafe();
void processRadioCommands();
int normalizeChannel(int value, ChannelConfig &cfg);

void motorTask(void *pvParameters); 
void updateMotor(); 
void writeMotorPWM(); 
void setMotor(float input); 
void enableMotor(); 
void disableMotor(); 
float resolveMotorCommand(); 

void stepperTask(void *pvParameters);
void updateStepper();

void initPID();
void resetPID();
float computePID(float reference, float measurement);

void initSoftStart();
void updateSoftStart();

void currentSensorTask(void *pvParameters);
void sensorTask(void *pvParameters);
void updateSensors();
float readCurrent();
float readTemperature();
float readRPM();
float readAngle();

void telemetryTask(void *pvParameters);
void sendTelemetry();
void IRAM_ATTR rpmInterrupt();

//======================================================================
// SETUP
//======================================================================
void setup()
{
    delay(200);

    status.bootTime = millis();
    status.state = INIT;

    // GPIO MOTOR DC (BTS7960)
    pinMode(REN_PIN, OUTPUT);
    pinMode(LEN_PIN, OUTPUT);
    digitalWrite(REN_PIN, LOW);
    digitalWrite(LEN_PIN, LOW);

    ledcSetup(0, motor.baseFreq, motor.resolutionPWM);   // RPWM
    ledcSetup(1, motor.baseFreq, motor.resolutionPWM);   // LPWM
    ledcAttachPin(RPWM_PIN, 0);
    ledcAttachPin(LPWM_PIN, 1);

    // MOTOR DE PASSO
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, LOW); 

    // SENSOR DE CORRENTE / INTERRUPÇÕES / I2C
    pinMode(ACS_PIN, INPUT);
    pinMode(RPM_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(RPM_PIN), rpmInterrupt, FALLING);
    Wire.begin(I2C_SDA, I2C_SCL);

    // INICIALIZAÇÃO DO RÁDIO E UARTs
    initRadio();

    // CONTROLE
    initPID();
    initSoftStart();

    status.state = WAIT_RADIO;

    // TASKS FREERTOS
    xTaskCreatePinnedToCore(supervisorTask, "supervisorTask", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(motorTask, "motorTask", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(stepperTask, "stepperTask", 4096, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(sensorTask, "sensorTask", 4096, NULL, 2, NULL, 0);
    xTaskCreatePinnedToCore(telemetryTask, "telemetryTask", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(currentSensorTask, "currentSensorTask", 2048, NULL, 2, NULL, 0);

    emergencyStop(); 
    TelemetryUART.println("[SYSTEM] INIT COMPLETE -> WAIT_RADIO");
}

//======================================================================
// LOOP PRINCIPAL
//======================================================================
void loop() {
    updateRadio();
    processRadioCommands();
    updateStateMachine();
    vTaskDelay(pdMS_TO_TICKS(10)); 
}

//======================================================================
// RÁDIO SBUS E TELEMETRIA (COM UART RECONFIGURADA)
//======================================================================
void initRadio()
{
    // Configuração estrita do rádio: 115200 bps, 8 bits de dados, Paridade Even (Par), 2 bits de parada
    RadioUART.begin(115200, SERIAL_8E2, RX_PIN, TX_PIN);
    
    // Telemetria: 115200 bps, 8 bits, Sem Paridade, 1 bit de parada (Pino RX desativado no -1)
    TelemetryUART.begin(115200, SERIAL_8N1, -1, TX_TELEMETRY);
    
    radio.connected = false;
    radio.failsafe = true;
    radio.lastPacket = millis();
    
    TelemetryUART.println("Telemetria e RadioUART (8E2) INIT OK");
}

void updateRadio()
{
    if (sbus_rx.Read())
    {
        bfs::SbusData data = sbus_rx.data();
        radio.steeringRaw = data.ch[0]; 
        radio.throttleRaw = data.ch[2]; 
        radio.failsafe = data.failsafe;
        radio.lastPacket = millis();
        radio.connected = true;
    }

    if (millis() - radio.lastPacket > 100)
    {
        radio.connected = false;
        radio.failsafe = true;
    }
}

void processRadioCommands()
{
    int t = normalizeChannel(radio.throttleRaw, dcChannel);
    int s = normalizeChannel(radio.steeringRaw, stepChannel);

    float range = (t >= 0)
        ? (dcChannel.max - dcChannel.center)
        : (dcChannel.center - dcChannel.min);
    radio.throttle = (float)t / (float)range;

    range = (s >= 0)
        ? (stepChannel.max - stepChannel.center)
        : (stepChannel.center - stepChannel.min);
    radio.steering = (float)s / (float)range;      
}

int normalizeChannel(int value, ChannelConfig &cfg) 
{
    int d = value - cfg.center;
    if (abs(d) <= cfg.deadzone) return 0;

    if (d > 0) d -= cfg.deadzone;
    else d += cfg.deadzone;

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

bool isRadioConnected() { return radio.connected; }
bool isRadioFailsafe() { return radio.failsafe; }

//======================================================================
// CONTROLE DO MOTOR DC
//======================================================================
void motorTask(void *pvParameters) {
    while (1) {
        if (!motor.enabled) {
            disableMotor();
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        
        updateSoftStart();
        float var = resolveMotorCommand();
        setMotor(var);
        updateMotor();
        writeMotorPWM();

        vTaskDelay(pdMS_TO_TICKS(5)); // Roda a ~200Hz
    }
}

void setMotor(float input)
{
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
            return softStart.throttleReference; 
        case STOPPING:
        case FAULT:
        default:
            softStart.throttleReference = 0.0f;
            return 0.0f;
    }
}

void updateMotor() {
    int base = motor.targetPWM;
    float pidOut = 0;

    if (motor.current > softStart.maxCurrent) {
        pidOut = computePID(softStart.maxCurrent, motor.current); 
    } else {
        pidCurrent.integral = 0; 
    }

    motor.pwm = base + (int)pidOut;
    motor.pwm = constrain(motor.pwm, 0, 255);

    if (status.overCurrent) {
        motor.pwm = 0;
    }
}

void writeMotorPWM()
{
    if (!motor.enabled || motor.pwm == 0)
    {
        ledcWrite(0, 0);
        ledcWrite(1, 0);
        digitalWrite(REN_PIN, LOW);
        digitalWrite(LEN_PIN, LOW);
        return;
    }

    int pwm = constrain(motor.pwm, 0, 255);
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

void enableMotor() { motor.enabled = true; }

void disableMotor() 
{
    motor.enabled = false;
    motor.pwm = 0;
    ledcWrite(0, 0);
    ledcWrite(1, 0);
    digitalWrite(REN_PIN, LOW);
    digitalWrite(LEN_PIN, LOW);
}

//======================================================================
// PID E SOFT-START
//======================================================================
void initPID() {
    pidCurrent.kp = 1.5f; 
    pidCurrent.ki = 0.2f;
    pidCurrent.kd = 0.05f;
    pidCurrent.error = 0.0f;
    pidCurrent.previousError = 0.0f;
    pidCurrent.integral = 0.0f;
    pidCurrent.derivative = 0.0f;
    pidCurrent.output = 0.0f;
}

float computePID(float reference, float measurement)
{
    float error = reference - measurement;
    pidCurrent.integral += error;
    pidCurrent.integral = constrain(pidCurrent.integral, -100, 100);
    pidCurrent.derivative = error - pidCurrent.previousError;
    pidCurrent.output = pidCurrent.kp * error + pidCurrent.ki * pidCurrent.integral + pidCurrent.kd * pidCurrent.derivative;
    pidCurrent.previousError = error;
    return pidCurrent.output;
}

void initSoftStart() {
    softStart.enabled = true;
    softStart.throttleReference = 0.0f; 
    softStart.rampRate = 2.0f; 
    softStart.maxCurrent = 28.0f; 
}

void updateSoftStart() {
    if (!softStart.enabled) {
        softStart.throttleReference = radio.throttle; 
        return;
    }

    float step = softStart.rampRate * 0.005f; 

    if ((softStart.throttleReference > 0.0f && radio.throttle < 0.0f) || 
        (softStart.throttleReference < 0.0f && radio.throttle > 0.0f)) {
        softStart.throttleReference = 0.0f; 
        return; 
    }

    if (radio.throttle >= 0.0f && softStart.throttleReference >= 0.0f) {
        if (radio.throttle > softStart.throttleReference) {
            softStart.throttleReference += step; 
            if (softStart.throttleReference > radio.throttle) softStart.throttleReference = radio.throttle;
        } else {
            softStart.throttleReference = radio.throttle; 
        }
    }
    else if (radio.throttle <= 0.0f && softStart.throttleReference <= 0.0f) {
        if (radio.throttle < softStart.throttleReference) { 
            softStart.throttleReference -= step; 
            if (softStart.throttleReference < radio.throttle) softStart.throttleReference = radio.throttle;
        } else {
            softStart.throttleReference = radio.throttle; 
        }
    }
}

//======================================================================
// SUPERVISOR DE ESTADOS
//======================================================================
void updateStateMachine()
{
    switch (status.state)
    {
        case INIT:
            status.state = WAIT_RADIO;
            break;

        case WAIT_RADIO:
            if (isRadioConnected()) status.state = IDLE;
            break;

        case IDLE:
            if (!isRadioConnected() || isRadioFailsafe())
            {
                status.state = FAULT;
                return;
            }
            if (radio.throttle > 0.05f) status.state = ARMING;
            break;

        case ARMING:
            softStart.throttleReference = 0.0f; 
            pidCurrent.integral = 0.0f;
            enableMotor();
            status.state = SOFTSTART;
            break;

        case SOFTSTART:
            if (abs(softStart.throttleReference - radio.throttle) < 0.01f) {
                status.state = RUNNING;
            }
            break;

        case RUNNING:
            if (!isRadioConnected() || isRadioFailsafe()) {
                status.state = FAULT;
            }
            else if (abs(radio.throttle) < 0.05f && abs(softStart.throttleReference) < 0.05f) {
                status.state = IDLE;
            }
            break;

        case STOPPING:
            break;

        case FAULT:
            emergencyStop();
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

//======================================================================
// LEITURA DE CORRENTE
//======================================================================
void currentSensorTask(void *pvParameters)
{
    float filteredCurrent = 0.0f; 
    const float alpha = 0.1f; 

    while (1)
    {
        int adc = analogRead(ACS_PIN);
        float voltage = adc * (3.3f / 4095.0f);
        float offset = 1.65f;      
        float sensitivity = 0.1f;  
        float instantCurrent = (voltage - offset) / sensitivity;

        filteredCurrent = (alpha * instantCurrent) + ((1.0f - alpha) * filteredCurrent);
        motor.current = filteredCurrent;
        sensor.current = filteredCurrent;

        vTaskDelay(pdMS_TO_TICKS(10)); // 100 Hz
    }
}

//======================================================================
// TASKS GERAIS (FREERTOS)
//======================================================================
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
    // Lógica de contagem de RPM
}