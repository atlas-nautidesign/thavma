#include <Arduino.h>
#include <Wire.h>
#include <AS5600.h>
#include <sbus.h>
#include <PS4Controller.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ======================================================================
// CONFIGURAÇÕES GLOBAIS E PINOS
// ======================================================================
#define RX_PIN 16 //controle
#define TX_PIN 5 //telemetria
#define RPWM_PIN 26
#define LPWM_PIN 27
#define REN_PIN 14
#define LEN_PIN 12
#define ACS_PIN 32
#define RPM_PIN 13
#define I2C_SDA 22
#define I2C_SCL 23
#define STEP_PIN 18 
#define DIR_PIN 19 
#define EN_PIN 21
#define ENCODER_HOLES 28.0f
#define MAX_MOTOR_RPM 3000.0f // Ajuste para a velocidade máxima real do motor

SemaphoreHandle_t i2cMutex; // falg semaforo evitar conflito i2c
HardwareSerial RadioUART(2);
bfs::SbusRx sbus_rx(&RadioUART, RX_PIN, TX_PIN, true); 

HardwareSerial Telemetria(1); //define o pino da telemetria pra UART1

volatile unsigned long rpmPulses = 0;
volatile unsigned long lastPulseTime = 0;
void IRAM_ATTR rpmInterrupt() {
    unsigned long now = micros();
    if (now - lastPulseTime > 1000) { // Ignora pulsos com menos de 1ms de diferença (limita a 60.000 RPM max)
        rpmPulses++;
        lastPulseTime = now;
    }
}

// ======================================================================
// 1. CLASSES DE CONTROLE (SBUS e PS4)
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
        if (sbus_rx.Read()) {
            bfs::SbusData data = sbus_rx.data();
            failsafe = data.failsafe;
            connected = true;
            lastPacket = millis();
            steering = normalize(data.ch[0], 550, 1220, 1925, 40);
            throttle = normalize(data.ch[2], 320, 960, 1745, 120);
        }
        if (millis() - lastPacket > 100) {
            connected = false;
            failsafe = true;
        }
    }

    float getThrottle() const { return failsafe ? 0.0f : throttle; }
    float getSteering() const { return failsafe ? 0.0f : steering; }
    bool isConnected() const { return connected && !failsafe; }
};

class PS4DebugControl {
private:
    float throttle = 0.0f;
    float steering = 0.0f;

public:
    void begin(const char* macAddress) {
        PS4.begin(macAddress);
        Serial.println("[PS4] Aguardando conexão Bluetooth...");
    }

    void update() {
        if (PS4.isConnected()) {
            throttle = constrain(PS4.RStickY() / 127.0f, -1.0f, 1.0f);
            steering = constrain(PS4.LStickX() / 127.0f, -1.0f, 1.0f);
        }
    }

    float getThrottle() const { return throttle; }
    float getSteering() const { return steering; }
    bool isConnected() const { return PS4.isConnected(); }
};

// ======================================================================
// 2. CLASSE DASHBOARD WEB COM GRÁFICOS E JOYSTICK
// ======================================================================
class WebDashboard {
private:
    AsyncWebServer server;
    AsyncEventSource events;

    const char* htmlPage = R"rawliteral(
    <!DOCTYPE HTML><html>
    <head>
      <title>Telemetria - Casco 1m</title>
      <meta name="viewport" content="width=device-width, initial-scale=1">
      <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
      <style>
        body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; background-color: #121212; color: #e0e0e0; margin: 0; padding: 15px; }
        h2 { color: #00ffcc; text-align: center; margin-bottom: 5px; }
        .status-box { text-align: center; padding: 10px; background: #222; border-radius: 6px; font-weight: bold; font-size: 1.2em; margin-bottom: 15px; border: 1px solid #444; }
        .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(140px, 1fr)); gap: 10px; margin-bottom: 20px; }
        .card { background-color: #1e1e1e; padding: 15px; border-radius: 8px; border-left: 4px solid #00ffcc; text-align: center; }
        .val { font-size: 1.6em; font-weight: bold; color: #fff; display: block; margin-top: 5px; }
        .dashboard-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 15px; }
        .panel { background-color: #1e1e1e; padding: 15px; border-radius: 8px; border: 1px solid #333; display: flex; flex-direction: column; align-items: center; }
        canvas { max-width: 100%; }
        #joyCanvas { background: #111; border: 2px solid #333; border-radius: 50%; box-shadow: inset 0 0 10px #000; }
      </style>
    </head>
    <body>
      <h2>Painel de Engenharia - Propulsão & Telemetria</h2>
      <div id="sys-state" class="status-box" style="color: #ffaa00;">Estado: Conectando...</div>
      
      <div class="grid">
        <div class="card">Corrente <span id="current" class="val">0.0 A</span></div>
        <div class="card">Motor RPM <span id="rpm" class="val">0 RPM</span></div>
        <div class="card"> Ângulo Leme <span id="angle" class="val">0.0 &deg;</span></div>
      </div>

      <div class="dashboard-grid">
        <div class="panel">
          <h3 style="color: #00ffcc; margin-top:0;">Posição do Controle (Manche)</h3>
          <canvas id="joyCanvas" width="200" height="200"></canvas>
          <div style="margin-top: 10px; font-size: 0.9em; color: #aaa;">
            X (Leme): <span id="valX">0.00</span> | Y (Acelerador): <span id="valY">0.00</span>
          </div>
        </div>

        <div class="panel">
          <h3 style="color: #00ffcc; margin-top:0;">Motor: RPM & Corrente</h3>
          <canvas id="motorChart"></canvas>
        </div>

        <div class="panel">
          <h3 style="color: #00ffcc; margin-top:0;">Atuação do Leme (&deg;)</h3>
          <canvas id="rudderChart"></canvas>
        </div>
      </div>

      <script>
        // Lógica do Canvas do Joystick
        const jCanvas = document.getElementById("joyCanvas");
        const jCtx = jCanvas.getContext("2d");
        function drawJoystick(x, y) {
          jCtx.clearRect(0, 0, 200, 200);
          // Linhas de Crosshair
          jCtx.strokeStyle = "#333"; jCtx.lineWidth = 1;
          jCtx.beginPath(); jCtx.moveTo(100, 0); jCtx.lineTo(100, 200); jCtx.moveTo(0, 100); jCtx.lineTo(200, 100); jCtx.stroke();
          // Círculo de limites
          jCtx.strokeStyle = "#444"; jCtx.beginPath(); jCtx.arc(100, 100, 80, 0, 2*Math.PI); jCtx.stroke();
          // Posição calculada
          let posX = 100 + (x * 80);
          let posY = 100 - (y * 80); // Y invertido para tela
          // Ponto do Joystick
          jCtx.fillStyle = "#00ffcc"; jCtx.beginPath(); jCtx.arc(posX, posY, 10, 0, 2*Math.PI); jCtx.fill();
          jCtx.strokeStyle = "#fff"; jCtx.lineWidth = 2; jCtx.stroke();
        }
        drawJoystick(0, 0);

        // Configuração dos Gráficos Chart.js
        const maxPoints = 30;
        const labels = Array(maxPoints).fill("");

        const motorChart = new Chart(document.getElementById('motorChart'), {
          type: 'line',
          data: {
            labels: labels,
            datasets: [
              { label: 'RPM', data: Array(maxPoints).fill(0), borderColor: '#00ffcc', yAxisID: 'yRPM', tension: 0.3, pointRadius: 0 },
              { label: 'Corrente (A)', data: Array(maxPoints).fill(0), borderColor: '#ff4444', yAxisID: 'yCurr', tension: 0.3, pointRadius: 0 }
            ]
          },
          options: {
            responsive: true, animation: false,
            scales: {
              yRPM: { type: 'linear', position: 'left', min: 0, max: 3200, grid: { color: '#333' } },
              yCurr: { type: 'linear', position: 'right', min: 0, max: 30, grid: { drawOnChartArea: false } }
            }
          }
        });

        const rudderChart = new Chart(document.getElementById('rudderChart'), {
          type: 'line',
          data: {
            labels: labels,
            datasets: [{ label: 'Ângulo (&deg;)', data: Array(maxPoints).fill(0), borderColor: '#ffbb00', tension: 0.2, pointRadius: 0, fill: true, backgroundColor: 'rgba(255, 187, 0, 0.1)' }]
          },
          options: {
            responsive: true, animation: false,
            scales: { y: { min: -45, max: 45, grid: { color: '#333' } } }
          }
        });

        // Eventos via Server-Sent Events (SSE)
        if (!!window.EventSource) {
          var source = new EventSource('/events');
          source.addEventListener('telemetry', function(e) {
            var d = JSON.parse(e.data);
            
            // Atualiza numéricos
            document.getElementById("current").innerHTML = d.current.toFixed(2) + " A";
            document.getElementById("rpm").innerHTML = d.rpm.toFixed(0) + " RPM";
            document.getElementById("angle").innerHTML = d.angle.toFixed(1) + " &deg;";
            
            // Atualiza Estado e Cor
            const stateEl = document.getElementById("sys-state");
            stateEl.innerHTML = "Estado: " + d.state;
            if(d.state.includes("Operando")) stateEl.style.color = "#00ffcc";
            else if(d.state.includes("FALHA")) stateEl.style.color = "#ff4444";
            else stateEl.style.color = "#ffaa00";

            // Atualiza Joystick
            document.getElementById("valX").innerHTML = d.joyX.toFixed(2);
            document.getElementById("valY").innerHTML = d.joyY.toFixed(2);
            drawJoystick(d.joyX, d.joyY);

            // Atualiza Gráficos
            motorChart.data.datasets[0].data.shift(); motorChart.data.datasets[0].data.push(d.rpm);
            motorChart.data.datasets[1].data.shift(); motorChart.data.datasets[1].data.push(d.current);
            motorChart.update();

            rudderChart.data.datasets[0].data.shift(); rudderChart.data.datasets[0].data.push(d.angle);
            rudderChart.update();
          }, false);
        }
      </script>
    </body>
    </html>
    )rawliteral";

public:
    WebDashboard() : server(80), events("/events") {}

    void begin() {
        WiFi.softAP("Barco_Debug", "12345678");
        Serial.print("[WIFI] AP Iniciado. IP: ");
        Serial.println(WiFi.softAPIP());

        server.on("/", HTTP_GET, [this](AsyncWebServerRequest *request){
            request->send(200, "text/html", htmlPage);
        });

        server.addHandler(&events);
        server.begin();
        Serial.println("[WEB] Servidor HTTP Online");
    }

    void sendData(float current, float rpm, float angle, const String& stateStr, float joyX, float joyY) {
        String json = "{\"current\":"; json += String(current, 2);
        json += ",\"rpm\":"; json += String(rpm, 0);
        json += ",\"angle\":"; json += String(angle, 1);
        json += ",\"state\":\""; json += stateStr;
        json += "\",\"joyX\":"; json += String(joyX, 2);
        json += ",\"joyY\":"; json += String(joyY, 2);
        json += "}";
        events.send(json.c_str(), "telemetry", millis());
    }
};

// ======================================================================
// 3. ATUADORES E SENSORES
// ======================================================================
class SensorSuite {
private:
    float currentFiltered = 0.0f;
    float currentRPM = 0.0f;
    unsigned long lastRpmTime = 0;
    AS5600 as5600;

public:
    void begin() {
        pinMode(ACS_PIN, INPUT);
        pinMode(RPM_PIN, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(RPM_PIN), rpmInterrupt, FALLING);
        Wire.begin(I2C_SDA, I2C_SCL);
        lastRpmTime = millis();
    }

    void update() {
        // Corrente
        int adc = analogRead(ACS_PIN);
        float sumVoltage = 0.0f;
        for(int i = 0; i < 16; i++) {
            sumVoltage += analogRead(ACS_PIN) * (3.3f / 4095.0f);
        }
        float avgVoltage = sumVoltage / 16.0f;
        float instantCurrent = (avgVoltage - 1.75f) / 0.68f; // Ajuste o 1.75 (offset zero) na prática!

        // Aplica o filtro exponencial suave (Alpha 0.1)
        currentFiltered = (0.1f * instantCurrent) + (0.9f * currentFiltered);
        
        // RPM (100ms amostragem)
        unsigned long now = millis();
        unsigned long dt = now - lastRpmTime;
        if (dt >= 20) {
            noInterrupts();
            unsigned long pulses = rpmPulses;
            rpmPulses = 0;
            interrupts();

            currentRPM = (pulses * 60000.0f) / (ENCODER_HOLES * dt);
            lastRpmTime = now;
        }
    }
    float getAngle() {
    float angle = 0.0f;
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        angle = as5600.readAngle() * 0.087890625f;
        xSemaphoreGive(i2cMutex);
    }
    return angle; // 
}
    float getCurrent() const { return currentFiltered; }
    float getRPM() const { return currentRPM; }
    
};

// Classe básica de controle de Leme adicionada para compilar sem erros
class SteeringSystem {
private:
    static constexpr float STEPS_PER_REV = 200.0f;
    static constexpr float MICROSTEPS = 4.0f; // Sugestão: reduza para 4x para ter mais velocidade e torque no passo!
    static constexpr float GEAR_RATIO = 1.0f; // Ajuste se usar correia/engrenagem
    static constexpr float STEPS_PER_DEGREE = (STEPS_PER_REV * MICROSTEPS * GEAR_RATIO) / 360.0f;
    static constexpr float MAX_STEP_SPEED = 3000.0f;
    static constexpr float MIN_STEP_SPEED = 100.0f;
    static constexpr float STEERING_DEADZONE = 0.05f;

    int stepPin, dirPin, enPin;
    volatile float steeringRef = 0.0f;
    unsigned long lastStepMicros = 0;

    float currentRawAngle = 0.0f;
    float targetAngle = 0.0f;
    bool isMoving = false;

public:
    SteeringSystem(int step, int dir, int en) : stepPin(step), dirPin(dir), enPin(en) {}

    void begin() {
        pinMode(stepPin, OUTPUT);
        pinMode(dirPin, OUTPUT);
        pinMode(enPin, OUTPUT);
        digitalWrite(enPin, LOW); // Ativa o driver (trava o eixo)
        digitalWrite(stepPin, LOW);
        lastStepMicros = micros();
    }

    void calibrateCenter(float currentRawAngleDeg) {
        currentRawAngle = currentRawAngleDeg;
        targetAngle = currentRawAngleDeg; // Define o alvo inicial como a posição atual para não dar coice ao ligar
    }

    void setTarget(float steeringInput) {
        steeringRef = constrain(steeringInput, -1.0f, 1.0f);
    }

    // Atualiza apenas a leitura bruta atual (0 a 360 graus) vinda do AS5600
    void updateAngleFromEncoder(float rawAngleDeg) {
        currentRawAngle = rawAngleDeg;
    }

    void stepUpdate() {
        float input = steeringRef;

        // --- MODO 1: PILOTO ESTÁ MEXENDO NO MANCHE (Giro livre de 360°) ---
        if (fabs(input) >= STEERING_DEADZONE) {
            isMoving = true;
            digitalWrite(dirPin, (input > 0) ? HIGH : LOW);

            // Velocidade de giro proporcional a força no manche
            float speed = MIN_STEP_SPEED + fabs(input) * (MAX_STEP_SPEED - MIN_STEP_SPEED);
            unsigned long interval = (unsigned long)(1000000.0f / speed);

            unsigned long now = micros();
            if (now - lastStepMicros >= interval) {
                digitalWrite(stepPin, HIGH);
                delayMicroseconds(3);
                digitalWrite(stepPin, LOW);
                lastStepMicros = now;
            }
            // Enquanto gira no manche, atualizamos continuamente o alvo com a posição real
            targetAngle = currentRawAngle; 
            return;
        }

        // --- MODO 2: SOLTOU O MANCHE (Trava na posição onde parou usando o AS5600) ---
        if (isMoving) {
            // No momento exato que soltou o manche, fixa o alvo no ângulo atual do AS5600
            targetAngle = currentRawAngle;
            isMoving = false;
        }

        // CALCULO DO CAMINHO MAIS CURTO EM 360 GRAUS
        float diff = targetAngle - currentRawAngle;
        
        // Normaliza a diferença para o intervalo [-180, 180] (Caminho mais curto!)
        while (diff < -180.0f) diff += 360.0f;
        while (diff > 180.0f) diff -= 360.0f;

        // Zona morta de 0.8 graus para o motor não ficar chiando/vibrando no lugar
        if (fabs(diff) < 0.8f) return;

        // Se o leme foi arrastado pela água para longe do targetAngle, corrige pelo caminho mais curto!
        digitalWrite(dirPin, (diff > 0) ? HIGH : LOW);

        float speed = MIN_STEP_SPEED + (fabs(diff) / 30.0f) * (MAX_STEP_SPEED - MIN_STEP_SPEED);
        speed = constrain(speed, MIN_STEP_SPEED, MAX_STEP_SPEED);
        
        unsigned long interval = (unsigned long)(1000000.0f / speed);
        unsigned long now = micros();
        if (now - lastStepMicros >= interval) {
            digitalWrite(stepPin, HIGH);
            delayMicroseconds(3);
            digitalWrite(stepPin, LOW);
            lastStepMicros = now;
        }
    }

    float getAngle() const { return currentRawAngle; }
};

class PropulsionSystem {
private:
    float targetRPM = 0.0f;
    float maxCurrent = 28.0f; 
    bool enabled = false;

    // PID
    float kp = 0.1f, ki = 0.05f, kd = 0.01f;
    float integral = 0.0f, prevError = 0.0f;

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
        targetRPM = 0.0f;
        integral = 0.0f;
        ledcWrite(0, 0); ledcWrite(1, 0);
        digitalWrite(REN_PIN, LOW); digitalWrite(LEN_PIN, LOW);
    }

    float getTargetRPM() const { return targetRPM; }

    void update(float inputThrottle, float measuredCurrent, float measuredRPM) {
        // Se o piloto inverteu o sentido do manche:
        static int lastdirection=0;
        int direction = (inputThrottle >= 0) ? 1 : -1;
        if (direction != lastdirection) {
            targetRPM = 0.0f;
            integral = 0.0f; // Zera o acúmulo do PID para evitar coice
            // Só permite inverter a ponte H se o RPM real do motor caiu para um valor seguro (< 200 RPM)
            if (measuredRPM > 200.0f) {
                ledcWrite(0, 0); ledcWrite(1, 0); // Deixa em roda livre até desacelerar
                return; 
            }
            lastdirection = direction;
        }
        if (!enabled) { disable(); return; }

        float desiredRPM = abs(inputThrottle) * MAX_MOTOR_RPM;
        float step = 50.0f; 
        
        if (desiredRPM > targetRPM) targetRPM = min(targetRPM + step, desiredRPM);
        else if (desiredRPM < targetRPM) targetRPM = max(targetRPM - step, desiredRPM);

        float error = targetRPM - measuredRPM;
        integral = constrain(integral + error, -1000.0f, 1000.0f);
        float derivative = error - prevError;
        prevError = error;

        float pidOutput = (kp * error) + (ki * integral) + (kd * derivative);
        
        if (fabs(measuredCurrent) > maxCurrent) {
            pidOutput *= 0.5f; 
            integral *= 0.8f;  
        }

        int finalPWM = constrain((int)pidOutput, 0, 255);
        
        if (targetRPM > 100.0f && finalPWM > 5) {
            digitalWrite(REN_PIN, HIGH); digitalWrite(LEN_PIN, HIGH);
            if (direction > 0) {
                ledcWrite(0, finalPWM); ledcWrite(1, 0);
            } else {
                ledcWrite(0, 0); ledcWrite(1, finalPWM);
            }
        } else {
            ledcWrite(0, 0); ledcWrite(1, 0);
            digitalWrite(REN_PIN, LOW); digitalWrite(LEN_PIN, LOW);
        }
    }
};

// ======================================================================
// 4. CLASSE SUPERVISOR (Máquina de Estados)
// ======================================================================
enum SystemState { INIT, WAIT_CONN, IDLE, RUNNING_RADIO, RUNNING_PS4, FAULT };

class SystemSupervisor {
private:
    SystemState state = INIT;

public:
    SystemState getState() const { return state; }

    String getStateString() const {
        switch(state) {
            case INIT: return "Inicializando";
            case WAIT_CONN: return "Aguardando Controle";
            case IDLE: return "Pronto (IDLE)";
            case RUNNING_RADIO: return "Operando (SBUS)";
            case RUNNING_PS4: return "Operando (PS4 BT)";
            case FAULT: return "FALHA / Failsafe";
            default: return "Desconhecido";
        }
    }

    void update(RadioControl& radio, PS4DebugControl& ps4, PropulsionSystem& motor) {
        bool hasRadio = radio.isConnected();
        bool hasPS4 = ps4.isConnected();

        switch (state) {
            case INIT:
                motor.disable(); state = WAIT_CONN;
                break;
            case WAIT_CONN:
                if (hasPS4 || hasRadio) state = IDLE;
                break;
            case IDLE:
            if (!hasRadio && !hasPS4) state = FAULT;
            // Se mexer o acelerador OU o leme, entra em operação:
            else if (hasPS4 && (abs(ps4.getThrottle()) > 0.05f || abs(ps4.getSteering()) > 0.05f)) { 
                motor.enable(); state = RUNNING_PS4; 
            }
            else if (hasRadio && (abs(radio.getThrottle()) > 0.05f || abs(radio.getSteering()) > 0.05f)) { 
                motor.enable(); state = RUNNING_RADIO; 
            }
            break;
            case RUNNING_RADIO:
                if (!hasRadio) { motor.disable(); state = FAULT; }
                else if (abs(radio.getThrottle()) < 0.05f) { motor.disable(); state = IDLE; }
                break;
            case RUNNING_PS4:
                if (!hasPS4) { motor.disable(); state = FAULT; }
                else if (abs(ps4.getThrottle()) < 0.05f) { motor.disable(); state = IDLE; }
                break;
            case FAULT:
                motor.disable();
                if ((hasRadio && abs(radio.getThrottle()) < 0.05f) || (hasPS4 && abs(ps4.getThrottle()) < 0.05f)) {
                    state = IDLE;
                }
                break;
        }
    }
};

// ======================================================================
// INSTÂNCIAS GLOBAIS 
// ======================================================================
RadioControl radio;
PS4DebugControl ps4;
SensorSuite sensors;
SteeringSystem steering(STEP_PIN, DIR_PIN, EN_PIN);
PropulsionSystem propulsion;
SystemSupervisor supervisor;
WebDashboard dashboard;

// ======================================================================
// TASKS DO FREERTOS
// ======================================================================
void commsTask(void *pvParameters) {
    while (1) {
        radio.update();
        ps4.update();
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
}

void sensorTask(void *pvParameters) {
    while (1) {
        sensors.update();
        vTaskDelay(pdMS_TO_TICKS(20)); 
    }
}

void controlTask(void *pvParameters) {
    while (1) {
        supervisor.update(radio, ps4, propulsion);

        float activeThrottle = 0.0f;
        float activeSteering = 0.0f;

        if (supervisor.getState() == RUNNING_PS4) {
            activeThrottle = ps4.getThrottle();
            activeSteering = ps4.getSteering();
        } else if (supervisor.getState() == RUNNING_RADIO) {
            activeThrottle = radio.getThrottle();
            activeSteering = radio.getSteering();
        }

        propulsion.update(activeThrottle, sensors.getCurrent(), sensors.getRPM());
        steering.setTarget(activeSteering);

        vTaskDelay(pdMS_TO_TICKS(20)); // 50Hz
    }
}

void steeringTask(void *pvParameters) {
    while (1) {
        // 1. Atualiza a leitura contínua do encoder magnético
        steering.updateAngleFromEncoder(sensors.getAngle());
        
        // 2. Executa o movimento de passos (sem argumentos!)
        steering.stepUpdate(); 
        
        vTaskDelay(pdMS_TO_TICKS(1)); // ~1000Hz
    }
}

void telemetryTask(void *pvParameters) {
    while (1) {
        float activeX = 0.0f;
        float activeY = 0.0f;

        // Captura o manche ativo para enviar à tela
        if (supervisor.getState() == RUNNING_PS4 || ps4.isConnected()) {
            activeX = ps4.getSteering();
            activeY = ps4.getThrottle();
        } else if (supervisor.getState() == RUNNING_RADIO || radio.isConnected()) {
            activeX = radio.getSteering();
            activeY = radio.getThrottle();
        }

        dashboard.sendData(
            sensors.getCurrent(), 
            sensors.getRPM(), 
            sensors.getAngle(), 
            supervisor.getStateString(),
            activeX,
            activeY
        );
        
        vTaskDelay(pdMS_TO_TICKS(200)); // 5Hz (ótimo para não congestionar o ESP32)
    }
}

// ======================================================================
// SETUP E LOOP
// ======================================================================
void setup() {
    Serial.begin(115200);
    Serial.println("Inicializando Sistema Embarcado...");

    Telemetria.begin(57600, SERIAL_8N1, -1, TX_PIN); //inicializa fisicamente o pino na UART

    i2cMutex = xSemaphoreCreateMutex();
    radio.begin();
    ps4.begin("1A:2B:3C:4D:5E:6F"); // COLOQUE SEU MAC ADDRESS REAL AQUI
    sensors.begin();
    steering.begin();
    propulsion.begin();
    dashboard.begin();

    steering.calibrateCenter(sensors.getAngle()); // com leme fisicamente centralizado antes de ligar
    xTaskCreatePinnedToCore(steeringTask, "Leme", 2048, NULL, 3, NULL, 1);

    xTaskCreatePinnedToCore(commsTask, "Comms", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(sensorTask, "Sensores", 2048, NULL, 2, NULL, 0);
    
    xTaskCreatePinnedToCore(controlTask, "Controle", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(telemetryTask, "Telemetria", 4096, NULL, 1, NULL, 1);
}

void loop() {
    vTaskDelete(NULL); // Libera o loop() para o FreeRTOS
}