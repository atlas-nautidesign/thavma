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


// ======================================================================
// PINOS CONFIGURADOS
// ======================================================================
#define SBUS_RX_PIN 16
#define TELEM_TX_PIN 4  // Serial1 TX enviando os dados do gráfico
#define RPWM_PIN 26
#define LPWM_PIN 27
#define REN_PIN 17      // Habilita BTS7960 (Direita)
#define LEN_PIN 5       // Habilita BTS7960 (Esquerda)
#define ACS_PIN 32
#define RPM_PIN 13
#define TEMP_PIN 33
#define I2C_SDA 22
#define I2C_SCL 23
#define STEP_PIN 18 
#define DIR_PIN 19 
#define EN_PIN 21
#define ENCODER_HOLES 28.0f
#define MAX_MOTOR_RPM 2900.0f

// Mutex e variável unificada para o leitor de RPM
volatile unsigned long rpmPulses = 0;
volatile unsigned long lastPulseTime = 0;
portMUX_TYPE mutexRPM = portMUX_INITIALIZER_UNLOCKED;

SemaphoreHandle_t i2cMutex;
HardwareSerial SbusUART(2);
HardwareSerial TelemUART(1); 
bfs::SbusRx sbus_rx(&SbusUART, SBUS_RX_PIN, -1, true);

// Interrupção limpa e segura para o ESP32
void IRAM_ATTR rpmInterrupt() {
    unsigned long now = micros();
    if (now - lastPulseTime > 500) { // Ignora pulsos com menos de 1ms de diferença (limita a 60.000 RPM max)
        rpmPulses++;
        lastPulseTime = now;
    }
}

// ======================================================================
// 1. RÁDIO
// ======================================================================
class RadioControl {
private:
    float throttle = 0.0f;
    float steering = 0.0f;
    bool connected = false;
    bool failsafe = true;
    unsigned long lastPacket = 0;

    float normalize(int raw, int minVal, int center, int maxVal, int deadzone) {
        int d = raw - center;
        if (abs(d) <= deadzone) return 0.0f;
        d = (d > 0) ? d - deadzone : d + deadzone;
        if (d > 0) return constrain((float)d / (maxVal - center - deadzone), 0.0f, 1.0f);
        return constrain((float)d / (center - minVal - deadzone), -1.0f, 0.0f);
    }

public:
    void begin() {
        sbus_rx.Begin(); 
        lastPacket = millis();
    }

    void update() {
        while (sbus_rx.Read()) {
            bfs::SbusData data = sbus_rx.data();
            
            // CORREÇÃO 1: Se houver Failsafe OU Perda de Quadro (lost_frame), corta tudo imediatamente!
            if (data.failsafe || data.lost_frame) {
                failsafe = true;
                connected = false;
                throttle = 0.0f;  // Força o zero nas variáveis internas na hora
                steering = 0.0f;
            } else {
                // CORREÇÃO 2: Filtro de Sanidade Bruto. 
                // Se os canais caírem para perto de zero, é ruído de desligamento.
                if (data.ch[0] < 100 || data.ch[2] < 100) {
                    throttle = 0.0f;
                    steering = 0.0f;
                } else {
                    // Sinal perfeitamente saudável recebido
                    connected = true;
                    failsafe = false;
                    lastPacket = millis();
                    
                    steering = normalize(data.ch[0], 550, 1220, 1925, 40);
                    throttle = -normalize(data.ch[2], 320, 960, 1745, 120);
                }
            }
        }

        // Timeout de 30ms - Resposta rápida de segurança se o receptor sumir do mapa
        if (millis() - lastPacket > 30 ) {
            connected = false;
            failsafe = true;
            throttle = 0.0f;  
            steering = 0.0f;  
        }
    }

    float getThrottle() const { return failsafe ? 0.0f : throttle; }
    float getSteering() const { return failsafe ? 0.0f : steering; }
    bool isConnected() const { return connected && !failsafe; }
};

// ======================================================================
// 2. TELEMETRIA VIA SERIAL1 (GRAFICOS)
// ======================================================================
class SerialTelemetry {
public:
    // Adicionado 'currentDir' no final
    void sendData(float current, float rpm, float angle, int state, float throttle, float steering, float currentPWM, int currentDir, float temperature) {
        
        // Adicionado ',Sentido:%d' no final da string do printf
        TelemUART.printf("Corrente_A:%.2f,RPM:%.0f,Angulo_Graus:%.1f,Estado_Erro:%d,Acelerador_Pct:%.0f,Direcao_Pct:%.0f,!aq! ,PWM_Atual:%.0f,Sentido:%d, Temp_C:%.1f\n", 
                         current,                                                                                                   //Aceleracao_ms2:%.2f,Vel_Kmh:%.2f
                         rpm, 
                         angle, 
                         state, 
                         throttle * 100.0f, 
                         steering * 100.0f, 
                         //accelX, 
                         //velKmh,
                         currentPWM,
                         currentDir,  // 1 = Frente, -1 = Ré
                        temperature);
    }

    // NOVO: envia uma mensagem de texto livre na telemetria
    void sendAlert(const char* msg) {
        TelemUART.printf("ALERTA:%s\n", msg);
    }
};
// ---------------------------------------------------------
// 3.1 Sensor de Corrente (ACS712)
// ---------------------------------------------------------
class CurrentSensor {
private:
    uint8_t pin;
    float currentFiltered = 0.0f;

public:
    CurrentSensor(uint8_t analogPin) : pin(analogPin) {}

    void begin() {
        pinMode(pin, INPUT);
    }

    void update() {
        float sumVoltage = 0.0f; 
        for (int i = 0; i < 10; i++) {
            sumVoltage += analogRead(pin) * (3.3f / 4095.0f);
        }
        // Ajuste a fórmula conforme o modelo do seu ACS (0.68f ou outro fator)
        float instantCurrent = ((sumVoltage / 10.0f) - 1.66666f) / 0.68f; 
        currentFiltered = (0.1f * instantCurrent) + (0.9f * currentFiltered); // Filtro passa-baixa
        
    }

    float getCurrent() const { return currentFiltered; }
};

// ---------------------------------------------------------
// 3.2 Sensor de RPM (Encoder Óptico/Hall)
// ---------------------------------------------------------
class RpmSensor {
private:
    float currentRPM = 0.0f;
    unsigned long lastRpmTime = 0;

public:
    void begin(uint8_t pin) {
        pinMode(pin, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(pin), rpmInterrupt, FALLING);
        lastRpmTime = millis();
    }

    void update() {
        unsigned long now = millis();
        unsigned long dt = now - lastRpmTime; 
        
        if (dt > 0) {
            unsigned long pulses;
            portENTER_CRITICAL(&mutexRPM);
            pulses = rpmPulses;
            rpmPulses = 0;
            portEXIT_CRITICAL(&mutexRPM);

            currentRPM = (pulses * 60000.0f) / (ENCODER_HOLES * dt);
            lastRpmTime = now;
        }
    }

    float getRPM() const { return currentRPM; }
};

// ---------------------------------------------------------
// 3.3 Encoder Magnético I2C (AS5600 - Leme)
// ---------------------------------------------------------
class SteeringEncoder {
private:
    AS5600 as5600;
    float angle = 0.0f;

public:
    void begin() {
        as5600.begin();
    }

    void update(SemaphoreHandle_t& mutex) {
        if (xSemaphoreTake(mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            // Fator de conversão nativo de 12 bits para graus (360 / 4096 = 0.087890625)
            angle = as5600.readAngle() * 0.087890625f; 
            xSemaphoreGive(mutex);
        }
    }

    float getAngle() const { return angle; }
};

// ---------------------------------------------------------
// 3.4 IMU I2C (MPU6050 - Aceleração e Física)
// ---------------------------------------------------------
class ImuSensor {
private:
    Adafruit_MPU6050 mpu;
    float accelX = 0.0f;
    float velocidadeX = 0.0f;
    int64_t lastNavTimeMicros = 0;
    static constexpr float ALFA_DRIFT = 0.98f;

public:
    void begin() {
        Serial.println("Inicializando MPU6050...");
        if (!mpu.begin()) { // Usa o begin() padrão da Adafruit
            Serial.println("Falha na conexao com o MPU6050!");
        } else {
            mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
            mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
        }
        lastNavTimeMicros = esp_timer_get_time();
    }

    void update(SemaphoreHandle_t& mutex, float currentRPM) {
        if (xSemaphoreTake(mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            sensors_event_t a, g, temp;
            mpu.getEvent(&a, &g, &temp);
            xSemaphoreGive(mutex);
            
            int64_t nowMicros = esp_timer_get_time();
            float dtNav = (nowMicros - lastNavTimeMicros) / 1000000.0f;
            lastNavTimeMicros = nowMicros;

            if (dtNav > 0.1f) dtNav = 0.02f; 

            accelX = a.acceleration.x; // Adafruit já entrega em m/s^2
            if (fabs(accelX) < 0.18f) accelX = 0.0f; // Deadband

            velocidadeX += accelX * dtNav;
            velocidadeX *= ALFA_DRIFT; // Reduz o drift ao longo do tempo

            // Zera a velocidade física se o motor não estiver girando
            if (currentRPM < 50.0f && fabs(velocidadeX) < 0.5f) {
                velocidadeX = 0.0f;
            }
        }
    }

    float getAccelX() const { return accelX; }
    float getVelKmh() const { return velocidadeX * 3.6f; }
};

// ---------------------------------------------------------
// 3.5 Gerenciador de Temperatura (DS18B20 - Assíncrono)
// ---------------------------------------------------------
class TemperatureManager {
private:
    OneWire oneWire;
    DallasTemperature dallasSensors;
    float temperatures[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    unsigned long lastRequestTime = 0;
    bool requestPending = false;
    uint8_t numSensors = 0;

public:
    TemperatureManager(uint8_t pin) : oneWire(pin), dallasSensors(&oneWire) {}

    void begin() {
        dallasSensors.begin();
        numSensors = dallasSensors.getDeviceCount();
        if (numSensors > 4) numSensors = 4; // Limita array
        
        // CRÍTICO: Configura o sensor para NÃO bloquear o código (Assíncrono)
        dallasSensors.setWaitForConversion(false); 
    }

    void update() {
        // As conversões de temperatura demoram até 750ms. 
        // Solicitamos a leitura, deixamos o loop rodar, e pegamos o resultado depois.
        if (!requestPending) {
            dallasSensors.requestTemperatures();
            lastRequestTime = millis();
            requestPending = true;
        } else if (millis() - lastRequestTime > 800) { // Passou o tempo seguro de conversão
            for (uint8_t i = 0; i < numSensors; i++) {
                temperatures[i] = dallasSensors.getTempCByIndex(i);
            }
            requestPending = false; // Pronto para nova leitura no próximo ciclo
        }
    }

    float getTemp(uint8_t index) const {
        return (index < 4) ? temperatures[index] : 0.0f;
    }
};

// ---------------------------------------------------------
// 3.6 Maestro (SensorSuite) - Coordena as classes acima
// ---------------------------------------------------------
class SensorSuite {
private:
    CurrentSensor currentSens;
    RpmSensor rpmSens;
    SteeringEncoder as5600Sens;
    ImuSensor mpuSens;
    TemperatureManager tempManager;

public:
    SensorSuite() : 
        currentSens(ACS_PIN), 
        tempManager(TEMP_PIN) {}

    void begin() {
        // O barramento I2C deve ser iniciado aqui, antes dos sensores que o utilizam
        Wire.begin(I2C_SDA, I2C_SCL); 
        Wire.setClock(400000); // Fast Mode (400kHz) opcional, ajuda na latência do MPU
        
        currentSens.begin();
        rpmSens.begin(RPM_PIN);
        as5600Sens.begin();
        mpuSens.begin();
        tempManager.begin();
    }

    void update() {
        currentSens.update();
        rpmSens.update();
        as5600Sens.update(i2cMutex);
        mpuSens.update(i2cMutex, rpmSens.getRPM());
        tempManager.update(); 
    }

    // Métodos de acesso limpos
    float getCurrent() const { return currentSens.getCurrent(); }
    float getRPM() const { return rpmSens.getRPM(); }
    float getAngle() const { return as5600Sens.getAngle(); }
    float getAccelX() const { return mpuSens.getAccelX(); }
    float getVelKmh() const { return mpuSens.getVelKmh(); }
    float getMotorTemp() const { return tempManager.getTemp(0); } // Ex: Sensor 0 = Motor
};

class SteeringSystem {
private:
    int stepPin, dirPin, enPin;
    unsigned long lastStepMicros = 0;
    float currentSpeed = 200.0f;

    // --- VARIÁVEIS DE POSIÇÃO ---
    long currentPositionSteps = 0;
    
    // CONFIGURAÇÕES DO MOTOR DE PASSO (Ajuste conforme seu hardware)
    const long STEPS_PER_REV = 3200; // Ex: NEMA 17 com 1/16 microstepping
    const float MAX_STEERING_ANGLE = 45.0f; // Quantos graus a roda vira no máximo para cada lado

    // Função auxiliar: O módulo (%) do C++ falha com números negativos. 
    // Essa função garante que o motor entenda o círculo de 360 graus perfeitamente.
    long mathMod(long a, long b) {
        return (a % b + b) % b;
    }

public:
    SteeringSystem(int step, int dir, int en) {
    stepPin = step;
    dirPin = dir;
    enPin = en;
}
    
    void begin() {
        pinMode(stepPin, OUTPUT); 
        pinMode(dirPin, OUTPUT); 
        pinMode(enPin, OUTPUT);
        digitalWrite(enPin, LOW); 
        lastStepMicros = micros();
    }

    void stepUpdate(float steeringInput, float currentAngle) {
        // 1. Converter o input do rádio (-1.0 a 1.0) para graus alvo (-45 a +45, por exemplo)
        float targetAngle = steeringInput * MAX_STEERING_ANGLE;
        
        // 2. CONVERTER OS ÂNGULOS PARA PASSOS
        // Transforma a leitura real do sensor na posição atual
        long currentPositionSteps = (currentAngle / 360.0f) * STEPS_PER_REV;
        long targetPositionSteps = (targetAngle / 360.0f) * STEPS_PER_REV;

        // 3. Achar o erro REAL (A diferença entre onde o sensor diz que estou e o alvo)
        long error = targetPositionSteps - currentPositionSteps;
        
        // 4. A MÁGICA DO CAMINHO MAIS CURTO (350 + 10 = 0)
        long halfRev = STEPS_PER_REV / 2;
        error = mathMod(error + halfRev, STEPS_PER_REV) - halfRev;

        // 5. BANDA MORTA COM TOLERÂNCIA (CRÍTICO PARA SENSORES REAIS)
        // Defina uma tolerância de passos (ex: 2 a 5) para absorver o ruído do sensor
        long toleranceSteps = 2; 
        if (abs(error) <= toleranceSteps) {
            currentSpeed = 200.0f; // Reseta a memória de inércia da velocidade
            return; 
        }

        // 6. Define a direção com base no sinal do erro
        int dir = (error > 0) ? HIGH : LOW;
        digitalWrite(dirPin, dir);

        // 7. Controle Proporcional: Acelera se estiver longe, freia se estiver perto
        float targetSpeed = 200.0f + (abs(error) * 10.0f); 
        if (targetSpeed > 3000.0f) targetSpeed = 3000.0f; // Limite máximo
        
        currentSpeed = (0.2f * targetSpeed) + (0.8f * currentSpeed); // Rampa suave

        // 8. Gera o passo no tempo correto
        unsigned long interval = (unsigned long)(1000000.0f / currentSpeed);
        if (micros() - lastStepMicros >= interval) {
            digitalWrite(stepPin, HIGH); 
            delayMicroseconds(3); 
            digitalWrite(stepPin, LOW);
            lastStepMicros = micros();
            }
        }
};

class PropulsionSystem {
private:
    float currentPWM = 0.0f; 
    const float MIN_PWM = 45.0f;
    float maxCurrent = 28.0f; 
    bool enabled = false;

    int currentDir = 1;
    bool isReversing = false;
    uint32_t reverseStartTime = 0;
    const uint32_t REVERSE_DELAY_MS = 3000; // 3 segundos RÍGIDOS na inversão

    // Dead-time restaurado conforme solicitado
    bool bridgeActive = false;
    uint32_t lastBridgeOffTime = 0;
    const uint32_t DEAD_TIME_MS = 1000; // 1 segundo de proteção extra ao desarmar a ponte

public:
    void begin() {
        pinMode(REN_PIN, OUTPUT); pinMode(LEN_PIN, OUTPUT);
        ledcSetup(0, 16000, 8); ledcSetup(1, 16000, 8);
        ledcAttachPin(RPWM_PIN, 0); ledcAttachPin(LPWM_PIN, 1);
        disable();
    }

    void enable() { enabled = true; }
    
    void disable() { 
        enabled = false; 
        currentPWM = 0.0f;
        isReversing = false;
        
        if (bridgeActive) {
            bridgeActive = false;
            lastBridgeOffTime = millis();
        }
        
        ledcWrite(0, 0); ledcWrite(1, 0);
        digitalWrite(REN_PIN, LOW); digitalWrite(LEN_PIN, LOW);
    }

    float getCurrentPWM() const { return currentPWM; }

    void update(float inputThrottle, float measuredCurrent) {
        if (!enabled) { disable(); return; }

        float targetPWM = 0.0f;
        int requestedDir = currentDir;

        // =========================================================
        // 1. LEITURA DO MANCHE E DIREÇÃO ALVO
        // =========================================================
        if (abs(inputThrottle) > 0.02f) { 
            targetPWM = MIN_PWM + abs(inputThrottle) * (255.0f - MIN_PWM);
            requestedDir = (inputThrottle > 0.0f) ? 1 : -1;
        } else if (isReversing) {
            requestedDir = -currentDir;
        }

        // =========================================================
        // 2. LÓGICA DE INVERSÃO (TIMER DE 3s APÓS PARADA)
        // =========================================================
        if (requestedDir != currentDir) {
            targetPWM = 0.0f; // Força a parar primeiro

            if (!isReversing) {
                isReversing = true;
                reverseStartTime = 0; 
            }

            // O pulo do gato: Timer da ré só começa quando a rampa zerar
            if (currentPWM <= 0.1f) {
                if (reverseStartTime == 0) {
                    reverseStartTime = millis(); 
                } else if (millis() - reverseStartTime >= REVERSE_DELAY_MS) {
                    currentDir = requestedDir;
                    isReversing = false;
                    reverseStartTime = 0;
                }
            }
        } else {
            isReversing = false;
            reverseStartTime = 0;
        }

        // =========================================================
        // 3. DEAD-TIME DE SOFTWARE (Proteção Extra)
        // =========================================================
        // Se a ponte está desativada, impede a rampa de subir até o tempo passar
        if (!bridgeActive && (millis() - lastBridgeOffTime < DEAD_TIME_MS)) {
            targetPWM = 0.0f; // Segura a intenção de acelerar no zero
        }

        // =========================================================
        // 4. RAMPA DE ACELERAÇÃO E FRENAGEM
        // =========================================================
        float stepUp = 5.0f;   
        float stepDown = 8.0f;  

        if (targetPWM > currentPWM) {
            // Pula direto para a tensão útil, evitando o ruído de mosfet armando
            if (currentPWM < MIN_PWM && targetPWM >= MIN_PWM) {
                currentPWM = MIN_PWM; 
            } else {
                currentPWM = min(currentPWM + stepUp, targetPWM);
            }
        } else if (targetPWM < currentPWM) {
            currentPWM = max(currentPWM - stepDown, targetPWM);
        }

        // =========================================================
        // 5. SEGURANÇA CONTRA SOBRECORRENTE
        // =========================================================
        if (fabs(measuredCurrent) > maxCurrent) {
            currentPWM *= 0.5f; 
        }

        int finalPWM = constrain((int)currentPWM, 0, 255);
        
        // =========================================================
        // 6. ESCRITA NOS PINOS E CONTROLE DOS ENABLES
        // =========================================================
        if (finalPWM > 0) {
            if (!bridgeActive) {
                digitalWrite(REN_PIN, HIGH); 
                digitalWrite(LEN_PIN, HIGH);
                bridgeActive = true;
            }
            
            if (currentDir > 0) {
                ledcWrite(1, 0);         
                ledcWrite(0, finalPWM);  
            } else {
                ledcWrite(0, 0);         
                ledcWrite(1, finalPWM);  
            }
        } else {
            // Se o motor parar, desativa a ponte e inicia o cronômetro do Dead-Time
            if (bridgeActive) {
                bridgeActive = false;
                lastBridgeOffTime = millis();
            }
            ledcWrite(0, 0); 
            ledcWrite(1, 0);
            digitalWrite(REN_PIN, LOW); 
            digitalWrite(LEN_PIN, LOW);
        }
    }
   
    int getCurrentDir() const { return currentDir; }
};

// ======================================================================
// 4. MÁQUINA DE ESTADOS
// ======================================================================

// 4.1. Definimos os Estados da Máquina (O que o robô está fazendo)
enum class SysState { 
    INIT, 
    STANDBY, 
    ACTIVE, 
    FAULT 
};

enum class ErrorCode { 
    OK, 
    NO_LINK, 
    OVERCURRENT,
    STALL_FAULT   // Corrente alta + RPM baixo = motor travado/desacoplado
    OVERTEMP     // NOVO: temperatura acima do limite
};

class SystemSupervisor {
private:
    SysState state = SysState::INIT;
    ErrorCode lastError = ErrorCode::OK;
    unsigned long overcurrentStartTime = 0;

    const float MAX_CURRENT_AMPS = 30.0f; 
    const unsigned long OVERCURRENT_DELAY_MS = 500; 
    // --- NOVO: Fail-safe Corrente x RPM ---
    unsigned long stallStartTime = 0;        // tempo em que a divergência começou
    unsigned long stallFaultTriggerTime = 0; // tempo em que a falha foi disparada

    const float STALL_CURRENT_AMPS = 24.0f;
    const float STALL_RPM_THRESHOLD = 100.0f;
    const unsigned long STALL_DELAY_MS = 2000;      // 2s de divergência para disparar
    const unsigned long STALL_SHUTDOWN_MS = 10000;  // 10s de motor desligado
    const float MAX_TEMP_C = 85.0f; //temperatura limite

public:
    SysState getState() const { return state; }
    ErrorCode getError() const { return lastError; }
    // Retorna true enquanto o motor estiver no fail-safe de Corrente x RPM
    bool isStallFaultActive() const {
        return (state == SysState::FAULT && lastError == ErrorCode::STALL_FAULT);
    }

    String getStateString() const {
    switch(state) {
        case SysState::INIT: return "Inicializando";
        case SysState::STANDBY: return "Pronto (IDLE)";
        case SysState::ACTIVE: return "Operando";
        case SysState::FAULT: 
            if (lastError == ErrorCode::NO_LINK) return "FALHA: Sem Radio";
            if (lastError == ErrorCode::OVERCURRENT) return "FALHA: Sobrecorrente";
            if (lastError == ErrorCode::STALL_FAULT) return "FALHA: Motor Travado (I/RPM)";
            if (lastError == ErrorCode::OVERTEMP) return "FALHA: Sobretemperatura";
            return "FALHA: Desconhecida";
        default: return "Desconhecido";
    }
}

   //vai ler rpm tbm

   void update(bool hasRadio, float throttleRadio, float current, float rpm, float temperature) {
    
    // 1. GESTÃO DE FALHAS CRÍTICAS
    if (!hasRadio && state != SysState::INIT) {
        triggerFault(ErrorCode::NO_LINK);
        return;
    }

    // NOVO: Sobretemperatura - desliga imediatamente, sem debounce
    if (temperature >= MAX_TEMP_C) {
        triggerFault(ErrorCode::OVERTEMP);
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

    // Divergência Corrente x RPM (motor travado/desacoplado)
    if (current > STALL_CURRENT_AMPS && rpm < STALL_RPM_THRESHOLD) {
        if (stallStartTime == 0) stallStartTime = millis();
        else if (millis() - stallStartTime > STALL_DELAY_MS) {
            triggerStallFault();
            return;
        }
    } else {
        stallStartTime = 0;
    }

    // 2. MÁQUINA DE ESTADOS DA MALHA ABERTA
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

        case SysState::FAULT: {
            if (lastError == ErrorCode::STALL_FAULT) {
                if (millis() - stallFaultTriggerTime >= STALL_SHUTDOWN_MS) {
                    lastError = ErrorCode::OK;
                    state = SysState::STANDBY;
                    stallStartTime = 0;
                }
                break;
            }

            // NOVO: Overtemp só libera quando a temperatura já baixou do limite
            if (lastError == ErrorCode::OVERTEMP) {
                if (temperature < MAX_TEMP_C && abs(throttleRadio) <= 0.05f) {
                    lastError = ErrorCode::OK;
                    state = SysState::STANDBY;
                }
                break;
            }

            bool safeToRecover = (lastError == ErrorCode::NO_LINK && hasRadio) || 
                                 (lastError != ErrorCode::NO_LINK); 

            if (safeToRecover && abs(throttleRadio) <= 0.05f) {
                lastError = ErrorCode::OK;
                state = SysState::STANDBY;
                overcurrentStartTime = 0;
            }
            break;
        }
    }
}

private:
    void triggerFault(ErrorCode code) {
        state = SysState::FAULT;
        lastError = code;
    }

    void triggerStallFault() {
        state = SysState::FAULT;
        lastError = ErrorCode::STALL_FAULT;
        stallFaultTriggerTime = millis();
    }
};

// Instâncias Globais
RadioControl radio;
SensorSuite sensors;
SteeringSystem steering(STEP_PIN, DIR_PIN, EN_PIN);
PropulsionSystem propulsion;
SystemSupervisor supervisor;
SerialTelemetry telemetry; 

// ======================================================================
// TASKS LIVRES (FreeRTOS)
// ======================================================================
// ======================================================================
// TASKS LIVRES (FreeRTOS) - CORRIGIDAS COM DELAY ABSOLUTO
// ======================================================================
void commsTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1) {
        radio.update();
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10)); // 100 Hz é suficiente para o SBUS
    }
}

void controlTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20);

    while (1) {
        sensors.update();

        supervisor.update(
            radio.isConnected(), 
            radio.getThrottle(),
            sensors.getCurrent(),
            sensors.getRPM(),
            sensors.getMotorTemp()   // NOVO
        );

        if (supervisor.getState() == SysState::ACTIVE || supervisor.getState() == SysState::STANDBY) {
            propulsion.enable();
            propulsion.update(radio.getThrottle(), sensors.getCurrent());
        } else {
            propulsion.disable();
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}

void steeringTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(1); // 1000 Hz - Permite passos rápidos sem travar

    while (1) {
        // Removemos o "while" bloqueante daqui. 
        // A task acorda, atualiza 1 passo, e dorme entregando a CPU de volta.
        if (supervisor.getState() == SysState::ACTIVE || supervisor.getState() == SysState::STANDBY) {
            steering.stepUpdate(radio.getSteering(), sensors.getAngle());
        }
        vTaskDelayUntil(&xLastWakeTime, xFrequency); 
    }
}

void telemetryTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    while (1) {
        if (supervisor.isStallFaultActive()) {
            telemetry.sendAlert("Diferença de corrente e rpm detectada, motor desligado");
        }

        telemetry.sendData(
            sensors.getCurrent(), 
            sensors.getRPM(), 
            sensors.getAngle(), 
            (int)supervisor.getState(), 
            radio.getThrottle(),
            radio.getSteering(), 
            propulsion.getCurrentPWM(),
            propulsion.getCurrentDir(),
            sensors.getMotorTemp()   // NOVO
        );
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100)); 
    }
}

void setup() {
    Serial.begin(115200);
    TelemUART.begin(57600, SERIAL_8N1, -1, TELEM_TX_PIN);
    
    i2cMutex = xSemaphoreCreateMutex();
    
    radio.begin();
    sensors.begin();
    steering.begin();
    propulsion.begin();

    xTaskCreatePinnedToCore(commsTask, "Comms", 3072, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(controlTask, "Control", 4096, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(steeringTask, "Steer", 2048, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(telemetryTask, "Telem", 3072, NULL, 1, NULL, 0);
}

void loop() {
    vTaskDelete(NULL); 
}