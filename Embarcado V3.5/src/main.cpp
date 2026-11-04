#include <Arduino.h>
#include <Wire.h>
#include <AS5600.h>                  
#include <Adafruit_MPU6050.h>        
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <sbus.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <PS4Controller.h>
#include "esp_system.h"
#include "driver/pcnt.h"
#include "esp_adc_cal.h"

// ======================================================================
// PINOS CONFIGURADOS E GLOBAIS
// ======================================================================
#define SBUS_RX_PIN 16
#define TELEM_TX_PIN 4  
#define RPWM_PIN 26
#define LPWM_PIN 27
#define REN_PIN 17      
#define LEN_PIN 5       
#define ACS_PIN 32
#define RPM_PIN 13
#define TEMP_PIN 33
#define I2C_SDA 22
#define I2C_SCL 23
#define STEP_PIN 18 
#define DIR_PIN 19 
#define EN_PIN 21
#define ENCODER_HOLES 8.0f
#define MAX_MOTOR_RPM 2900.0f

HardwareSerial SbusUART(2);
HardwareSerial TelemUART(1); 
bfs::SbusRx sbus_rx(&SbusUART, SBUS_RX_PIN, -1, true);

// ======================================================================
// ISR (INTERRUPÇÃO DE HARDWARE) PARA O MOTOR DE PASSO
// ======================================================================
volatile int32_t isr_ticks_per_step = 0; 
volatile uint32_t isr_tick_counter = 0;
volatile bool isr_step_high = false;

// Esta função roda na interrupção do hardware a cada 25 microsegundos (40 kHz).
void IRAM_ATTR onStepperTimer() {
    if (isr_ticks_per_step <= 0) {
        if (isr_step_high) {
            digitalWrite(STEP_PIN, LOW);
            isr_step_high = false;
        }
        return;
    }

    isr_tick_counter++;
    if (isr_tick_counter >= isr_ticks_per_step) {
        isr_tick_counter = 0;
        isr_step_high = true;
        digitalWrite(STEP_PIN, HIGH);
    } else if (isr_step_high && isr_tick_counter >= 1) { 
        // Mantém o pulso em HIGH por 25us, depois desce.
        isr_step_high = false;
        digitalWrite(STEP_PIN, LOW);
    }
}

// ======================================================================
// CONTROLE DE ENTRADA
// ======================================================================

class RadioControl {
private:
    float throttle = 0.0f;
    float steering = 0.0f;
    bool connected = false;
    bool failsafe = true;
    unsigned long lastSbusPacket = 0;
    bool usingPS4 = false;

    const uint32_t SBUS_TIMEOUT_MS = 30;

    float normalizeSbus(int raw, int minVal, int center, int maxVal, int deadzone) {
        int d = raw - center;
        if (abs(d) <= deadzone) return 0.0f;
        if (d > 0) {
            d -= deadzone;
            return constrain((float)d / (maxVal - center - deadzone), 0.0f, 1.0f);
        }
        d += deadzone;
        return constrain((float)d / (center - minVal - deadzone), -1.0f, 0.0f);
    }

    bool validSbusChannels(int steeringChannel, int throttleChannel) {
        if (steeringChannel < 300 || steeringChannel > 2000) return false;
        if (throttleChannel < 300 || throttleChannel > 2000) return false;
        return true;
    }

    void activateFailsafe() {
        throttle = 0.0f;
        steering = 0.0f;
        connected = false;
        failsafe = true;
    }

public:
    void begin() {
        sbus_rx.Begin();
        PS4.begin("1C:C3:AB:3C:B3:C0");
        lastSbusPacket = millis();
        connected = false;
        failsafe = true;
        usingPS4 = false;
        TelemUART.println("[SISTEMA] SBUS e receptor PS4 iniciados!");
    }

    void update() {
        uint32_t now = millis();
        bool ps4Connected = PS4.isConnected();

        if (ps4Connected) {
            usingPS4 = true;
            connected = true;
            failsafe = false;

            int rawThrottle = PS4.LStickY();
            int rawSteering = PS4.RStickX();

            if (abs(rawThrottle) < 15) rawThrottle = 0;
            if (abs(rawSteering) < 15) rawSteering = 0;

            throttle = constrain((float)rawThrottle / 127.0f, -1.0f, 1.0f);
            steering = constrain((float)rawSteering / 127.0f, -1.0f, 1.0f);
        } else if (usingPS4) {
            usingPS4 = false;
            throttle = 0.0f;
            steering = 0.0f;
        }

        while (sbus_rx.Read()) {
            bfs::SbusData data = sbus_rx.data();

            if (data.failsafe || data.lost_frame) {
                if (!usingPS4) activateFailsafe();
                continue;
            }

            if (!validSbusChannels(data.ch[0], data.ch[2])) {
                if (!usingPS4) {
                    throttle = 0.0f;
                    steering = 0.0f;
                }
                continue;
            }

            lastSbusPacket = now;

            if (!usingPS4) {
                connected = true;
                failsafe = false;
                steering = normalizeSbus(data.ch[0], 550, 1220, 1925, 40);
                throttle = -normalizeSbus(data.ch[2], 320, 960, 1745, 120);
            }
        }

        if (!usingPS4) {
            if (now - lastSbusPacket > SBUS_TIMEOUT_MS) {
                activateFailsafe();
            }
        }
    }

    float getThrottle() const { return failsafe ? 0.0f : throttle; }
    float getSteering() const { return failsafe ? 0.0f : steering; }
    bool isConnected() const { return connected && !failsafe; }
};

// ======================================================================
// TELEMETRIA
// ======================================================================
class SerialTelemetry {
public:
    void sendData(float current, float rpm, float angle, int state, float throttle, float steering, float adcMeasure, float adcVoltage, float zerovoltage, float currentPWM, int currentDir) {
        TelemUART.printf(
            "I:%.2f,R:%.0f,A:%.1f,E:%d,T:%.0f,S:%.0f,ADC:%.0f,V:%.3f,Z_V:%.3f,P:%.0f,D:%d\r\n",
            current, rpm, angle, state, throttle * 100.0f, steering * 100.0f, adcMeasure, adcVoltage, zerovoltage, currentPWM, currentDir
        );
    }
};

// ======================================================================
// SENSORES
// ======================================================================
class CurrentSensor {
private:
    uint8_t pin;
    float currentFiltered = 0.0f;
    bool filterInitialized = false;
    float zeroVoltage = 1.610f;
    float lastADCVoltage = 0.0f;
    float lastInstantCurrent = 0.0f;

    const float SENSOR_SENSITIVITY = 0.100f; // 100mV/A para módulo ACS712 de 20A
    const float R_TOP = 4700.0f;
    const float R_BOTTOM = 10000.0f;
    const float DIVIDER_RATIO = R_BOTTOM / (R_TOP + R_BOTTOM);
    const float ADC_SENSITIVITY = SENSOR_SENSITIVITY * DIVIDER_RATIO;
    const int NUM_SAMPLES = 8;
    const float FILTER_ALPHA = 0.50f;
    const float CURRENT_DEADZONE = 0.20;

    esp_adc_cal_characteristics_t adc_chars;

public:
    // O construtor espera o número do pino (ex: 32)
    CurrentSensor(uint8_t analogPin) : pin(analogPin) {}

    void begin() {
        pinMode(pin, INPUT);
        
        // 1. ATENUAÇÃO GLOBAL: Força todo o hardware do ESP32 para a escala de 3.3V (11dB)
        analogSetAttenuation(ADC_11db);
        
        // 2. Resolução de 12 bits (0 a 4095)
        analogReadResolution(12);
        
        // 3. Informa a matemática de calibração que a escala é 11dB e 12 bits
        esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &adc_chars);
        
        // Dá tempo para o hardware do ADC estabilizar na nova escala
        delay(100); 
        
        // Calibra a tensão de repouso (zero da corrente)
        calibrateZero();
    }

    void calibrateZero() {
        analogSetPinAttenuation(pin, ADC_11db);
        uint32_t sumVoltage_mv = 0;
        const int numSamples = 500;
        for (int i = 0; i < numSamples; i++) {
            uint32_t raw = analogRead(pin);
            sumVoltage_mv += esp_adc_cal_raw_to_voltage(raw, &adc_chars);
            delay(2);
        }
        zeroVoltage = (float)sumVoltage_mv / (numSamples * 1000.0f);
    }

    void update() {
        analogSetPinAttenuation(pin, ADC_11db);
        uint32_t sumRaw = 0;
        for (int i = 0; i < NUM_SAMPLES; i++) sumRaw += analogRead(pin);
        
        uint32_t averageRaw = sumRaw / NUM_SAMPLES;
        float adcVoltage = esp_adc_cal_raw_to_voltage(averageRaw, &adc_chars) / 1000.0f;
        
        lastADCVoltage = adcVoltage;
        float instantCurrent = (adcVoltage - zeroVoltage) / ADC_SENSITIVITY;
        lastInstantCurrent = instantCurrent;

        if (!filterInitialized) {
            currentFiltered = instantCurrent;
            filterInitialized = true;
        } else {
            currentFiltered = FILTER_ALPHA * instantCurrent + (1.0f - FILTER_ALPHA) * currentFiltered;
        }

        if (fabs(currentFiltered) < CURRENT_DEADZONE) currentFiltered = 0.0f;
    }

    float getCurrent() const { return currentFiltered; }
    float getRawCurrent() { return lastInstantCurrent; }
    float getADCVoltage() { return lastADCVoltage; }
    float getZeroVoltage() const { return zeroVoltage; }
};

class RpmSensor {
private:
    float currentRPM = 0.0f;
    unsigned long lastCheckTime = 0;
    unsigned long lastValidPulseTime = 0;
    const int numeroFuros = 8;
    const unsigned long intervalMs = 50;
    
    volatile bool sampleReady = false;
    unsigned long lastSampleDtMs = intervalMs;
    pcnt_unit_t pcntUnit = PCNT_UNIT_0;

public:
    void begin(uint8_t pin) {
        pinMode(pin, INPUT_PULLUP);
        pcnt_config_t pcnt_config = {
            .pulse_gpio_num = pin,
            .ctrl_gpio_num = PCNT_PIN_NOT_USED,
            .lctrl_mode = PCNT_MODE_KEEP,
            .hctrl_mode = PCNT_MODE_KEEP,
            .pos_mode = PCNT_COUNT_INC,
            .neg_mode = PCNT_COUNT_DIS,
            .counter_h_lim = 30000,
            .counter_l_lim = 0,
            .unit = pcntUnit,
            .channel = PCNT_CHANNEL_0
        };
        pcnt_unit_config(&pcnt_config);
        pcnt_set_filter_value(pcntUnit, 1023);
        pcnt_filter_enable(pcntUnit);
        pcnt_counter_pause(pcntUnit);
        pcnt_counter_clear(pcntUnit);
        pcnt_counter_resume(pcntUnit);
        lastCheckTime = millis();
        lastValidPulseTime = millis();
    }

    void update() {
        unsigned long now = millis();
        if (now - lastCheckTime >= intervalMs) {
            int16_t pulses = 0;
            pcnt_get_counter_value(pcntUnit, &pulses);
            pcnt_counter_clear(pcntUnit);

            unsigned long dt = now - lastCheckTime;
            lastCheckTime = now;
            lastSampleDtMs = dt;

            if (pulses > 0 && dt > 0) {
                float rps = ((float)pulses / numeroFuros) * (1000.0f / dt);
                currentRPM = rps * 60.0f;
                lastValidPulseTime = now;
            }

            if (now - lastValidPulseTime > 300) {
                currentRPM = 0.0f;
            }
            sampleReady = true;
        }
    }

    float getRPM() const { return currentRPM; }
    bool consumeNewSample() {
        if (sampleReady) {
            sampleReady = false;
            return true;
        }
        return false;
    }
    float getSampleDtSeconds() const { return lastSampleDtMs / 1000.0f; }
};

class SteeringEncoder {
private:
    AS5600 as5600;
    float angle = 0.0f;
    unsigned long lastConnectionTest = 0;
    const unsigned long CONNECTION_TEST_INTERVAL = 10000;
    bool sensorConnected = false;

public:
    void begin() {
        as5600.begin();
        lastConnectionTest = millis();
        sensorConnected = as5600.isConnected();
    }

    void update() {
        unsigned long now = millis();
        if (now - lastConnectionTest >= CONNECTION_TEST_INTERVAL) {
            lastConnectionTest = now;
            sensorConnected = as5600.isConnected();
        }
        if (sensorConnected) {
            angle = as5600.readAngle() * 0.087890625f;
        }
    }
    
    float getAngle() const { return angle; }
    bool isConnected() const { return sensorConnected; }
};

class TemperatureManager {
private:
    OneWire oneWire;
    DallasTemperature dallasSensors;
    float temperatures[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    DeviceAddress sensorAddresses[4];
    unsigned long lastRequestTime = 0;
    bool requestPending = false;
    uint8_t numSensors = 0;

public:
    TemperatureManager(uint8_t pin) : oneWire(pin), dallasSensors(&oneWire) {}

    void begin() {
        dallasSensors.begin();
        numSensors = dallasSensors.getDeviceCount();
        if (numSensors > 4) numSensors = 4;
        for (uint8_t i = 0; i < numSensors; i++) dallasSensors.getAddress(sensorAddresses[i], i);
        dallasSensors.setWaitForConversion(false); 
    }

    void update() {
        if (!requestPending) {
            dallasSensors.requestTemperatures();
            lastRequestTime = millis();
            requestPending = true;
        } else if (millis() - lastRequestTime > 800) { 
            for (uint8_t i = 0; i < numSensors; i++) {
                temperatures[i] = dallasSensors.getTempC(sensorAddresses[i]);
            }
            requestPending = false; 
        }
    }
    float getTemp(uint8_t index) const { return (index < 4) ? temperatures[index] : 0.0f; }
};

class SensorSuite {
private:
    CurrentSensor currentSens;
    RpmSensor rpmSens;
    SteeringEncoder as5600Sens;
    TemperatureManager tempManager;

public:
    SensorSuite() : currentSens(ACS_PIN), tempManager(TEMP_PIN) {}

    void begin() {
        Wire.begin(I2C_SDA, I2C_SCL); 
        Wire.setClock(400000); 
        Wire.setTimeOut(20); 
        
        rpmSens.begin(RPM_PIN);
        as5600Sens.begin(); 
        currentSens.begin();
    }

    void update() {
        
        rpmSens.update();
        as5600Sens.update();
        tempManager.update(); 
        currentSens.update();
    }

    float getCurrent() const { return currentSens.getCurrent(); }
    float getRPM() const { return rpmSens.getRPM(); }
    float getAngle() const { return as5600Sens.getAngle(); }
    bool hasNewRpmSample() { return rpmSens.consumeNewSample(); }
    float getRpmSampleDt() const { return rpmSens.getSampleDtSeconds(); }
    float getRawCurrent() { return currentSens.getRawCurrent(); }
    float getADCVoltage() { return currentSens.getADCVoltage(); }
    float getZeroVoltage() { return currentSens.getZeroVoltage(); }
};

// Apenas avisa a classe que a sua variável global da ISR existe
extern volatile int32_t isr_ticks_per_step; 

class SteeringSystem {
private:
    int stepPin = 18, dirPin = 19, enPin = 21; // Confirme se STEP_PIN é 18 no seu código
    float currentVelocity = 0.0f; 
    int lastDir = 1;
    bool isEnabled = false;
    hw_timer_t * timer = NULL;

    const float MAX_SPEED = 3000.0f;   
    const float ACCEL_WEIGHT = 0.15f;  
    const float DEADZONE_CMD = 2.0f; 

public:    
    void begin() {
        pinMode(stepPin, OUTPUT);
        pinMode(dirPin, OUTPUT); 
        pinMode(enPin, OUTPUT);
        
        digitalWrite(enPin, HIGH); // Desabilitado
        digitalWrite(stepPin, LOW); 

        // Configura Timer 3 para 40kHz para chamar a sua onStepperTimer
        timer = timerBegin(3, 80, true); 
        timerAttachInterrupt(timer, &onStepperTimer, true);
        timerAlarmWrite(timer, 25, true); 
        timerAlarmEnable(timer);
    }

    void enable() { 
        if(!isEnabled) {
            digitalWrite(enPin, LOW); // Se o motor ficar mole, mude para HIGH
            isEnabled = true;
        }
    }

    void disable() { 
        if(isEnabled) {
            digitalWrite(enPin, HIGH); 
            isr_ticks_per_step = 0; // Para o motor imediatamente via sua ISR
            currentVelocity = 0.0f;
            isEnabled = false;
        }
    }

    void stepUpdate(float steeringCommand) {
        if (!isEnabled) return;

        // 1. ZONA MORTA
        if (abs(steeringCommand) < DEADZONE_CMD) {
            steeringCommand = 0.0f;
        }

        // Trava de limites
        if (steeringCommand > 100.0f) steeringCommand = 100.0f;
        if (steeringCommand < -100.0f) steeringCommand = -100.0f;

        // 2. CALCULA VELOCIDADE ALVO
        float targetVelocity = (steeringCommand / 100.0f) * MAX_SPEED;

        // 3. CURVA DE ACELERAÇÃO (Soft start / Soft stop)
        currentVelocity = (ACCEL_WEIGHT * targetVelocity) + ((1.0f - ACCEL_WEIGHT) * currentVelocity);

        float speedAbs = abs(currentVelocity);

        // 4. LÓGICA DE PARADA CORRIGIDA
        if (targetVelocity == 0.0f && speedAbs < 30.0f) {
            // O rádio soltou e o motor já freou: corta de vez
            currentVelocity = 0.0f;
            isr_ticks_per_step = 0; 
        } 
        else if (speedAbs < 30.0f) {
            // Está começando a acelerar, mas está muito lento para mover. Segura a ISR.
            isr_ticks_per_step = 0; 
        } 
        else {
            // 5. DEFINE A DIREÇÃO COM SEGURANÇA
            int desiredDir = (currentVelocity > 0) ? 1 : -1;
            
            if (desiredDir != lastDir) {
                lastDir = desiredDir;
                digitalWrite(dirPin, (lastDir > 0) ? HIGH : LOW);
            }

            // 6. ALIMENTA A SUA ISR
            // Volta para 40000 porque a sua ISR usa contagem direta
            int32_t ticks = (int32_t)(40000.0f / speedAbs);
            
            // Impede que a ISR tente pulsar sem tempo de abaixar o pino
            // (Sua ISR gasta 1 tick em HIGH, então o mínimo tem que ser 2)
            if (ticks < 2) ticks = 2; 
            
            isr_ticks_per_step = ticks;
        }
    }
};
// ======================================================================
// PROPULSÃO E MÁQUINA DE REVERSÃO
// ======================================================================


enum class ReverseState {
    NORMAL_OPERATION,
    BRAKING,
    WAITING_FOR_STOP,
    SWITCHING_DIRECTION
};

class PropulsionSystem {
private:
    float currentPWM = 0.0f;
    const float MIN_PWM = 55.0f;

    float rampedTargetRPM = 0.0f; // <--- Declarado aqui
    const float MAX_ACCEL_RPM_PER_SEC = 400.0f; // <--- Declarado aqui

    float maxCurrent = 18.0f;
    const float START_MAX_CURRENT = 20.0f;
    const float START_BOOST_BEGIN = 0.30f;
    const float START_BOOST_END = 0.60f;

    bool enabled = false;

    int activeDirection = 1;
    ReverseState reverseState = ReverseState::NORMAL_OPERATION;
    
    constexpr static float REVERSE_MAX_RPM = 80.0f;
    constexpr static float REVERSE_STABLE_MS = 100;
    constexpr static uint32_t MAX_REVERSE_WAIT_MS = 3000;
    
    uint32_t reverseSafeSince = 0;
    bool reverseReady = false;
    uint32_t reverseRequestTime = 0;

    bool bridgeActive = false;
    uint32_t lastBridgeOffTime = 0;
    const uint32_t BRIDGE_RESTART_DELAY_MS = 300;

    float kp_rpm = 0.02f;
    float ki_rpm = 0.05f;
    float integral_rpm = 0.0f;

    float kp_cur = 0.15f; 
    float ki_cur = 0.30f;
    float integral_cur = 0.0f;

    float calculateEffectiveMaxCurrent(float targetRPM, float currentRPM) const {
        float absTargetRPM = fabs(targetRPM);
        float absCurrentRPM = fabs(currentRPM);
        if (absTargetRPM < 50.0f) return maxCurrent;

        float speedRatio = absCurrentRPM / absTargetRPM;
        if (speedRatio <= START_BOOST_BEGIN) return START_MAX_CURRENT;
        if (speedRatio < START_BOOST_END) {
            float alpha = (speedRatio - START_BOOST_BEGIN) / (START_BOOST_END - START_BOOST_BEGIN);
            return START_MAX_CURRENT + alpha * (maxCurrent - START_MAX_CURRENT);
        }
        return maxCurrent;
    }

public:
    void begin() {
        pinMode(REN_PIN, OUTPUT);
        pinMode(LEN_PIN, OUTPUT);
        ledcSetup(0, 16000, 8);
        ledcSetup(1, 16000, 8);
        ledcAttachPin(RPWM_PIN, 0);
        ledcAttachPin(LPWM_PIN, 1);
        disable();
    }

    void enable() { enabled = true; }

    void disable() {
        enabled = false;
        currentPWM = 0.0f;
        rampedTargetRPM = 0.0f;
        integral_rpm = 0.0f;
        integral_cur = 0.0f;

        reverseState = ReverseState::NORMAL_OPERATION;
        reverseSafeSince = 0;
        reverseReady = false;

        if (bridgeActive) {
            bridgeActive = false;
            lastBridgeOffTime = millis();
        }

        ledcWrite(0, 0); ledcWrite(1, 0);
        digitalWrite(REN_PIN, LOW); digitalWrite(LEN_PIN, LOW);
    }

    float getCurrentPWM() const { return currentPWM; }
    int getCurrentDir() const { return activeDirection; }

    void update(float inputThrottle, float measuredCurrent, float currentRPM, float dt, bool newRpmSample, float rpmSampleDt) {
        if (!enabled) {
            disable();
            return;
        }

        if (dt <= 0.0f) dt = 0.02f;
        if (dt > 0.1f) dt = 0.1f;
        if (rpmSampleDt <= 0.0f) rpmSampleDt = dt;

        const uint32_t now = millis();
        const float absRPM = fabs(currentRPM);
        const float absCurrent = fabs(measuredCurrent);
        const float absThrottle = fabs(inputThrottle);

        int requestedDir = activeDirection;
        if (absThrottle > 0.02f) {
            requestedDir = (inputThrottle > 0.0f) ? 1 : -1;
        }

        const bool reverseRequested = (absThrottle > 0.02f && requestedDir != activeDirection);
        const bool throttleReleased = (absThrottle <= 0.02f);

        float targetRPM = 0.0f;
        float targetPWM = 0.0f;
        int outputDirection = activeDirection;
        
        bool runTractionPI = false;
        bool useLowPassFilter = true;

        // ---------------------------------------------------------------
        // MÁQUINA DE ESTADOS: REVERSÃO
        // ---------------------------------------------------------------
        switch (reverseState) {
            case ReverseState::NORMAL_OPERATION:
                if (reverseRequested) {
                    reverseState = ReverseState::WAITING_FOR_STOP;
                    reverseRequestTime = now;
                    reverseSafeSince = 0;
                    reverseReady = false;
                    integral_rpm = 0.0f;
                    integral_cur = 0.0f;
                    rampedTargetRPM = 0.0f;
                }
                else if (throttleReleased && absRPM > REVERSE_MAX_RPM) {
                    reverseState = ReverseState::BRAKING;
                    reverseRequestTime = now;
                    reverseSafeSince = 0;
                    reverseReady = false;
                    integral_rpm = 0.0f;
                    integral_cur = 0.0f;
                    rampedTargetRPM = 0.0f;
                }
                break;

            case ReverseState::BRAKING:
            case ReverseState::WAITING_FOR_STOP: {
                outputDirection = activeDirection;
                useLowPassFilter = false; 

                const float MAX_BRAKE_CURRENT = 2.0f; 

                if (absCurrent > MAX_BRAKE_CURRENT) {
                    currentPWM -= 5.0f * dt; 
                } else {
                    currentPWM -= 80.0f * dt; 
                }
                
                currentPWM = constrain(currentPWM, 0.0f, 255.0f);

                if (currentPWM == 0.0f && absRPM <= REVERSE_MAX_RPM) {
                    if (reverseSafeSince == 0) reverseSafeSince = now;
                    if (now - reverseSafeSince >= REVERSE_STABLE_MS) {
                        if (reverseState == ReverseState::WAITING_FOR_STOP) {
                            activeDirection = requestedDir;
                            reverseState = ReverseState::SWITCHING_DIRECTION;
                        } else {
                            reverseState = ReverseState::NORMAL_OPERATION;
                        }
                        reverseSafeSince = 0;
                    }
                } else {
                    reverseSafeSince = 0;
                }

                if (reverseState == ReverseState::WAITING_FOR_STOP && (now - reverseRequestTime > MAX_REVERSE_WAIT_MS)) {
                    currentPWM = 0.0f;
                    reverseState = ReverseState::NORMAL_OPERATION;
                }
                break;
            }

            case ReverseState::SWITCHING_DIRECTION:
                outputDirection = activeDirection;
                reverseState = ReverseState::NORMAL_OPERATION;
                integral_rpm = 0.0f;
                integral_cur = 0.0f;
                break;
        }

        // ---------------------------------------------------------------
        // TRAÇÃO NORMAL E DESACELERAÇÃO ATIVA (FREIO REGENERATIVO SUAVE)
        // ---------------------------------------------------------------
        if (reverseState == ReverseState::NORMAL_OPERATION) {
            if (throttleReleased) {
                // MANCHE ZERADO: DESACELERAÇÃO ATIVA RÁPIDA (SEM SOCO)
                // Aumentamos a taxa de descida para o motor não demorar segundos para desligar.
                
                const float MAX_REGEN_CURRENT = -1.5f; // Margem um pouco mais permissiva para o freio
                
                if (measuredCurrent < MAX_REGEN_CURRENT) {
                    // Se o freio na água puxou forte demais, alivia o PWM rapidamente
                    currentPWM += 150.0f * dt; 
                } else {
                    // Desce o PWM de forma ágil (cai de 220 a 0 em ~0.7 segundos)
                    currentPWM -= 300.0f * dt; 
                }
                
                currentPWM = constrain(currentPWM, 0.0f, 255.0f);
                targetPWM = currentPWM; 
                runTractionPI = false;
                integral_rpm = 0.0f;
                integral_cur = 0.0f;
                rampedTargetRPM = absRPM; 
            } 
            else {
                float shapedThrottle = absThrottle * absThrottle; 
                float rawTargetRPM = shapedThrottle * MAX_MOTOR_RPM;
                
                if (rawTargetRPM > rampedTargetRPM) {
                    rampedTargetRPM += MAX_ACCEL_RPM_PER_SEC * dt;
                    if (rampedTargetRPM > rawTargetRPM) rampedTargetRPM = rawTargetRPM;
                } else {
                    rampedTargetRPM -= (MAX_ACCEL_RPM_PER_SEC * 2.0f) * dt; 
                    if (rampedTargetRPM < rawTargetRPM) rampedTargetRPM = rawTargetRPM;
                }

                targetRPM = rampedTargetRPM;
                outputDirection = activeDirection;

                if (targetRPM >= 50.0f) {
                    const float effectiveMaxCurrent = calculateEffectiveMaxCurrent(targetRPM, currentRPM);
                    const float rpmError = targetRPM - absRPM;
                    
                    float nextIntegralRPM = integral_rpm + (ki_rpm * rpmError * rpmSampleDt);
                    float targetCurrent = (kp_rpm * rpmError) + nextIntegralRPM;

                    if (targetCurrent < 0.0f) targetCurrent = 0.0f;
                    if (targetCurrent > effectiveMaxCurrent) targetCurrent = effectiveMaxCurrent;
                    else integral_rpm = nextIntegralRPM;

                    const float currentError = targetCurrent - absCurrent;
                    float nextIntegralCur = integral_cur + (ki_cur * currentError * dt);
                    float piOutput = (kp_cur * currentError) + nextIntegralCur;

                    if (piOutput < 0.0f) piOutput = 0.0f;
                    
                    const float maxPIOutput = 255.0f - MIN_PWM;
                    if (piOutput > maxPIOutput) piOutput = maxPIOutput;
                    else integral_cur = nextIntegralCur;
                    
                    targetPWM = MIN_PWM + piOutput;
                    runTractionPI = true;
                } else {
                    runTractionPI = false;
                }
            }
        }

        // ---------------------------------------------------------------
        // APLICAÇÃO FINAL E HARDWARE
        // ---------------------------------------------------------------
        if (absCurrent > START_MAX_CURRENT) {
            targetPWM = 0.0f;
            currentPWM = 0.0f;
            integral_rpm = 0.0f;
            integral_cur = 0.0f;
        }

        if (useLowPassFilter && runTractionPI) {
            currentPWM = 0.2f * targetPWM + 0.8f * currentPWM;
            currentPWM = constrain(currentPWM, 0.0f, 255.0f);
        }

        int finalPWM = (int)lroundf(currentPWM);
        finalPWM = constrain(finalPWM, 0, 255);

        if (reverseState == ReverseState::SWITCHING_DIRECTION) {
            finalPWM = 0;
        } else if (runTractionPI && targetRPM >= 50.0f) {
            finalPWM = constrain(finalPWM, (int)MIN_PWM, 255);
        }

        const bool deadTimeFinished = bridgeActive || (now - lastBridgeOffTime >= BRIDGE_RESTART_DELAY_MS);

        if (finalPWM > 0 && deadTimeFinished) {
            if (!bridgeActive) {
                digitalWrite(REN_PIN, HIGH);
                digitalWrite(LEN_PIN, HIGH);
                bridgeActive = true;
            }

            if (outputDirection > 0) {
                ledcWrite(1, 0);
                ledcWrite(0, finalPWM);
            } else {
                ledcWrite(0, 0);
                ledcWrite(1, finalPWM);
            }
        } else {
            if (bridgeActive) {
                bridgeActive = false;
                lastBridgeOffTime = now;
            }

            ledcWrite(0, 0);
            ledcWrite(1, 0);
            digitalWrite(REN_PIN, LOW);
            digitalWrite(LEN_PIN, LOW);
        }
    }
};
// ======================================================================
// SUPERVISOR E RTOS
// ======================================================================

enum class SysState { INIT, STANDBY, ACTIVE, FAULT };
enum class ErrorCode { OK, NO_LINK, OVERCURRENT };

class SystemSupervisor {
private:
    SysState state = SysState::INIT;
    ErrorCode lastError = ErrorCode::OK;
    unsigned long overcurrentStartTime = 0;
    const float MAX_CURRENT_AMPS = 30.0f; 
    const unsigned long OVERCURRENT_DELAY_MS = 500; 

public:
    SysState getState() const { return state; }
    
    void update(bool hasRadio, float throttleRadio, float current) {
        if (!hasRadio && state != SysState::INIT) {
            triggerFault(ErrorCode::NO_LINK);
            return;
        }

        if (current > MAX_CURRENT_AMPS) {
            if (overcurrentStartTime == 0) overcurrentStartTime = millis();
            else if (millis() - overcurrentStartTime > OVERCURRENT_DELAY_MS) {
                triggerFault(ErrorCode::OVERCURRENT);
                return;
            }
        } else {
            overcurrentStartTime = 0;
        }

        switch (state) {
            case SysState::INIT:
                if (hasRadio) state = SysState::STANDBY;
                break;
            case SysState::STANDBY:
                if (abs(throttleRadio) > 0.05f) state = SysState::ACTIVE;
                break;
            case SysState::ACTIVE:
                if (abs(throttleRadio) <= 0.05f) state = SysState::STANDBY;
                break;
            case SysState::FAULT:
                bool safeToRecover = (lastError == ErrorCode::NO_LINK && hasRadio) || (lastError != ErrorCode::NO_LINK); 
                if (safeToRecover && abs(throttleRadio) <= 0.05f) {
                    lastError = ErrorCode::OK;
                    state = SysState::STANDBY;
                    overcurrentStartTime = 0;
                }
                break;
        }
    }
private:
    void triggerFault(ErrorCode code) {
        state = SysState::FAULT;
        lastError = code;
    }
};

RadioControl radio;
SensorSuite sensors;
SteeringSystem steering;
PropulsionSystem propulsion;
SystemSupervisor supervisor;
SerialTelemetry telemetry; 

void commsTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1) {
        radio.update();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10)); 
    }
}

void controlTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20); 
    const float dt = 0.02f; 

    while (1) {
        // Leitura unificada: todos os sensores, incluindo AS5600, atualizam aqui a 50Hz.
        sensors.update(); 
        bool newRpmSample = sensors.hasNewRpmSample();
        float rpmSampleDt = sensors.getRpmSampleDt();

        supervisor.update(radio.isConnected(), radio.getThrottle(), sensors.getCurrent());

        if (supervisor.getState() == SysState::ACTIVE || supervisor.getState() == SysState::STANDBY) {
            propulsion.enable();
            propulsion.update(radio.getThrottle(), sensors.getCurrent(), sensors.getRPM(), dt, newRpmSample, rpmSampleDt);
            
            // Direção sincronizada com a malha da tarefa (Feedback garantido no ms correto)
            steering.enable();
            steering.stepUpdate(radio.getSteering());
        } else {
            propulsion.disable();
            steering.disable();
        }
        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}

void telemetryTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100); 

    while (1) {
        SysState st = supervisor.getState();
        telemetry.sendData(sensors.getCurrent(), sensors.getRPM(), sensors.getAngle(), (int)st, radio.getThrottle(), radio.getSteering(), sensors.getRawCurrent(), sensors.getADCVoltage(), sensors.getZeroVoltage(), propulsion.getCurrentPWM(), propulsion.getCurrentDir());
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void setup() {
    Serial.begin(115200);
    TelemUART.begin(57600, SERIAL_8N1, -1, TELEM_TX_PIN);
    
    radio.begin();
    sensors.begin();
    steering.begin();
    propulsion.begin();

    // Criação das tasks no FreeRTOS (Steering Task foi eliminada)
    xTaskCreatePinnedToCore(commsTask, "Comms", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(controlTask, "Control", 4096, NULL, 5, NULL, 1); 
    xTaskCreatePinnedToCore(telemetryTask, "Telem", 3072, NULL, 1, NULL, 0);
}

void loop() {
    vTaskDelete(NULL); 
}