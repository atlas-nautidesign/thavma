#include <Arduino.h>
#include <OneWire.h>
#include <Wire.h>
#include <AS5600.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "BluetoothSerial.h"

// para adicionar gpu6050 i2c //velocidade escalar e  vibração
// adicionar sensor de tensao //carregmento bateria

// =========================================================================
// 1. CONFIGURAÇÕES DE COMUNICAÇÃO E PINOS
// =========================================================================
BluetoothSerial SerialBT;        // Instancia o Bluetooth (Escuta Comandos)

// Definição da UART2 para Telemetria Externa (Fly to Ground)
#define RX_PIN 16
#define TX_PIN 17
HardwareSerial TelemetryUART(2); 

// CONTADOR RPM (Globais Corrigidas)
volatile unsigned long pulsos = 0; 
float rpm = 0;                     

// Motor DC (Driver BTS7960)
const int RPWM_PIN = 26;   
const int LPWM_PIN = 27;   
const int REN_PIN = 14;    
const int LEN_PIN = 12;    

const int RPWM_CHANNEL = 0;
const int LPWM_CHANNEL = 1;

// Sensores e Periféricos
const int ACS_PIN = 32;        
const int ONE_WIRE_BUS = 4;   
const int RPM_PIN = 13; 

// Motor de Passo (NEMA)
const int STEP_PIN = 18;
const int DIR_PIN = 19;
const int EN_PIN = 21;

// Sensor angular as5600
const int I2C_SDA = 22; 
const int I2C_SCL = 23;
const int AS5600_ADDRESS = 0x36;

// =========================================================================
// 2. PARÂMETROS GLOBAIS DOS MOTORES
// =========================================================================
const int PASSOS_POR_VOLTA = 200; 
int posicaoAtualPassos = 0; 

const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 8;

OneWire ds(ONE_WIRE_BUS);
float currentTemperature = 0.0;
String inputString = ""; 

// Variáveis Multi-Core Motor DC
volatile int velocidadeAlvo = 0;   
volatile int velocidadeAtual = 0;  
volatile int direcaoAlvo = 0;      
volatile int direcaoAtual = 0;     

// Variável Multi-Core Motor de Passo
volatile int anguloAlvoPasso = 0;  // Compartilhado entre Loop e Passo Task

// =========================================================================
// 3. PROTÓTIPOS DAS FUNÇÕES
// =========================================================================
void telemetry_task(void *pvParameters);
void motor_dc_ramp_task(void *pvParameters);
void rpm_calc_task(void *pvParameters);
void motor_passo_as5600_task(void *pvParameters);
int lerACS712Media();
int lerPosicaoAS5600_Raw();
float lerAnguloAS5600_Graus();
void IRAM_ATTR contador();

// =========================================================================
// 4. SETUP
// =========================================================================
void setup() {
    Serial.begin(115200); 
    inputString.reserve(50);
    Wire.begin(I2C_SDA, I2C_SCL);
    
    pinMode(RPM_PIN, INPUT);
    pinMode(ACS_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(RPM_PIN), contador, FALLING);
    
    // MOTOR DE PASSO
    pinMode(STEP_PIN, OUTPUT);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(EN_PIN, OUTPUT);
    digitalWrite(EN_PIN, LOW); // Habilita o driver de passo
    
    // Inicia o Bluetooth
    SerialBT.begin("ESP32_Bancada"); 
    Serial.println("[SISTEMA] Bluetooth Iniciado!");

    // Inicia a UART2 para a Telemetria
    TelemetryUART.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
    TelemetryUART.println("TELEMETRIA UART2 INICIALIZADA");

    // Inicialização Física: Motor DC
    ledcSetup(RPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION); 
    ledcAttachPin(RPWM_PIN, RPWM_CHANNEL);
    
    ledcSetup(LPWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(LPWM_PIN, LPWM_CHANNEL);

    ledcWrite(RPWM_CHANNEL, 0); 
    ledcWrite(LPWM_CHANNEL, 0); 
    
    // Ler o ângulo inicial do sensor para alinhar a variável teórica de passos
    float anguloInicial = lerAnguloAS5600_Graus();
    if(anguloInicial != -1.0) {
        posicaoAtualPassos = map(anguloInicial, 0, 360, 0, PASSOS_POR_VOLTA);
        anguloAlvoPasso = anguloInicial;
    }

    // --- TAREFAS FREERTOS ---
    // Core 0 gerencia Telemetria (Devido aos atrasos do sensor de temperatura)
    xTaskCreatePinnedToCore(telemetry_task, "telemetry_task", 4096, NULL, 1, NULL, 0);    
    
    // Core 1 focado no controle dinâmico dos motores e cálculos de velocidade rápidos
    xTaskCreatePinnedToCore(motor_dc_ramp_task, "motor_dc_ramp", 2048, NULL, 3, NULL, 1); 
    xTaskCreatePinnedToCore(rpm_calc_task, "rpm_task", 2048, NULL, 4, NULL, 1); 
    xTaskCreatePinnedToCore(motor_passo_as5600_task, "motor_passo", 3072, NULL, 3, NULL, 1);
}

// =========================================================================
// 5. LOOP PRINCIPAL (ESCUTA COMANDOS DO BLUETOOTH - CORE 1)
// =========================================================================
void loop() {
    while (SerialBT.available()) {
        char inChar = (char)SerialBT.read();
        
        if (inChar == '\n' || inChar == '\r') {
            inputString.trim(); 
            if (inputString.length() > 0) {
                
                if (inputString.startsWith("pos")) {
                    int angulo = inputString.substring(3).toInt();
                    // Limita o alvo entre valores aceitáveis de segurança (0 a 360)
                    if (angulo < 0) angulo = 0;
                    if (angulo > 360) angulo = 360;
                    
                    anguloAlvoPasso = angulo; // Atualiza a variável atômica
                    SerialBT.printf(">> Passo Alvo Definido: %d graus\n", anguloAlvoPasso);
                }
                else if (inputString == "f" || inputString == "F") { 
                    direcaoAlvo = 1; 
                    if (velocidadeAlvo == 0) velocidadeAlvo = 150; 
                    SerialBT.println(">> DC: FRENTE");
                }
                else if (inputString == "b" || inputString == "B") { 
                    direcaoAlvo = -1; 
                    if (velocidadeAlvo == 0) velocidadeAlvo = 150;
                    SerialBT.println(">> DC: TRÁS");
                }
                else if (inputString == "s" || inputString == "S") { 
                    velocidadeAlvo = 0; 
                    SerialBT.println(">> DC: PARANDO");
                }
                else if (inputString.length() == 1 && inputString[0] >= '0' && inputString[0] <= '9') {
                    int nivel = inputString[0] - '0';
                    velocidadeAlvo = map(nivel, 0, 9, 0, 255);
                    if (direcaoAlvo == 0) direcaoAlvo = 1; 
                    SerialBT.printf(">> DC PWM Alvo: %d%%\n", map(velocidadeAlvo, 0, 255, 0, 100));
                }
                inputString = ""; 
            }
        } else {
            inputString += inChar; 
        }
    }
    vTaskDelay(pdMS_TO_TICKS(10)); // Delay FreeRTOS correto no loop para liberar o IDLE
}

// =========================================================================
// 6. TASK ASSÍNCRONA DO MOTOR DE PASSO COM FEEDBACK DO AS5600 (CORE 1)
// =========================================================================
void motor_passo_as5600_task(void *pvParameters) {
    (void)pvParameters;
    
    while(1) {
        float anguloAtual = lerAnguloAS5600_Graus();
        
        if (anguloAtual != -1.0) {
            int alvoLocal = anguloAlvoPasso; // Cópia local segura
            float erroAngulo = alvoLocal - anguloAtual;
            
            // Zona morta de segurança (Evita oscilação do motor tentando buscar frações de grau)
            if (abs(erroAngulo) >= 2.0) {
                
                // Define Direção
                if (erroAngulo > 0) {
                    digitalWrite(DIR_PIN, HIGH);
                } else { 
                    digitalWrite(DIR_PIN, LOW); 
                    erroAngulo = -erroAngulo; // Trabalha com o módulo do erro
                }

                // Converte a fração de erro real lida no sensor em pulsos necessários
                int passosParaDar = map(erroAngulo, 0, 360, 0, PASSOS_POR_VOLTA);
                if(passosParaDar < 1) passosParaDar = 1; // Garante o movimento mínimo

                // Executa um pequeno lote de passos para ir se aproximando do alvo de forma fluida
                // Sem bloquear o processador por muito tempo
                int lotePassos = min(passosParaDar, 5); 
                
                for (int i = 0; i < lotePassos; i++) {
                    digitalWrite(STEP_PIN, HIGH);
                    delayMicroseconds(700); // Velocidade do pulso ajustada
                    digitalWrite(STEP_PIN, LOW);
                    delayMicroseconds(700);
                }
                
                // Sincroniza posição teórica atualizada para a telemetria
                posicaoAtualPassos = map(anguloAtual, 0, 360, 0, PASSOS_POR_VOLTA);
            }
        }
        
        // Período de atualização do controle de malha fechada do passo
        vTaskDelay(pdMS_TO_TICKS(20)); 
    }
}

// =========================================================================
// 7. RAMPA MOTOR DC (CORE 1)
// =========================================================================
void motor_dc_ramp_task(void *pvParameters) {
    (void)pvParameters;
    const int PASSO_INCREMENTO = 5; 
    const int TEMPO_CICLO_MS = 15;   

    while (1) {
        if (direcaoAlvo != direcaoAtual && velocidadeAtual > 0) {
            velocidadeAtual -= PASSO_INCREMENTO;
            if (velocidadeAtual < 0) velocidadeAtual = 0;
        } else {
            direcaoAtual = direcaoAlvo; 
            
            if (velocidadeAtual < velocidadeAlvo) {
                int ganhoCurva = ((velocidadeAlvo - velocidadeAtual) / 30) + 1;
                velocidadeAtual += (PASSO_INCREMENTO * ganhoCurva);
                if (velocidadeAtual > velocidadeAlvo) velocidadeAtual = velocidadeAlvo;
            } else if (velocidadeAtual > velocidadeAlvo) {
                velocidadeAtual -= PASSO_INCREMENTO;
                if (velocidadeAtual < velocidadeAlvo) velocidadeAtual = velocidadeAlvo;
            }
        }

        if (velocidadeAtual == 0) {
            digitalWrite(REN_PIN, LOW);   digitalWrite(LEN_PIN, LOW);
            ledcWrite(RPWM_CHANNEL, 0);   ledcWrite(LPWM_CHANNEL, 0);
            direcaoAtual = 0; 
        } else {
            digitalWrite(REN_PIN, HIGH);  digitalWrite(LEN_PIN, HIGH);
            if (direcaoAtual == 1) { 
                ledcWrite(RPWM_CHANNEL, velocidadeAtual); 
                ledcWrite(LPWM_CHANNEL, 0); 
            } else if (direcaoAtual == -1) { 
                ledcWrite(RPWM_CHANNEL, 0); 
                ledcWrite(LPWM_CHANNEL, velocidadeAtual); 
            }
        }
        vTaskDelay(pdMS_TO_TICKS(TEMPO_CICLO_MS));
    }
}

// =========================================================================
// 8. TELEMETRIA VIA UART2 E BLUETOOTH (CORE 0)
// =========================================================================
void telemetry_task(void *pvParameters) {
    (void)pvParameters;
    const float FATOR_DIVISOR = 3.0; 

    while (1) {
        // 1. Leitura de Corrente (ACS712)
        int adc = lerACS712Media();
        float tensao_pino = adc * (3.3 / 4095.0);
        float tensao_real_sensor = tensao_pino * FATOR_DIVISOR; 
        float corrente = 9.84 * tensao_real_sensor - 24.39;

        // 2. Leitura de Temperatura (DS18B20)
        byte data[2];
        ds.reset(); ds.skip(); ds.write(0x44, 0);  
        vTaskDelay(pdMS_TO_TICKS(750)); // Aguarda a lenta conversão do DS18B20
        ds.reset(); ds.skip(); ds.write(0xBE);     
        data[0] = ds.read(); data[1] = ds.read();
        int16_t raw = (data[1] << 8) | data[0];
        currentTemperature = (float)raw / 16.0;

        // Captura o ângulo real lido diretamente pelo sensor para a telemetria
        float anguloRealImpressao = lerAnguloAS5600_Graus();

        // 3. Transmissão pela UART2 (Fly to Ground via Radiolink)
        TelemetryUART.println("--- TELEMETRIA INÍCIO ---");
        TelemetryUART.printf("DC_Dir: %d | DC_PWM: %d | Corrente: %.2f A\r\n", direcaoAtual, velocidadeAtual, corrente);
        TelemetryUART.printf("Passo_Angulo: %.1f Real | Alvo: %d\r\n", anguloRealImpressao, anguloAlvoPasso);
        TelemetryUART.printf("Temp: %.2f C\r\n", currentTemperature);
        TelemetryUART.println("--- TELEMETRIA FIM ---\r\n");

        // 4. Transmissão pelo Bluetooth (Debug na Bancada)
        if (SerialBT.hasClient()) {
            SerialBT.printf("DC_Dir: %d | DC_PWM: %d | Corrente: %.2f A | RPM: %.1f\r\n", direcaoAtual, velocidadeAtual, corrente, rpm);
            SerialBT.printf("Passo_Angulo: %.1f Real | Temp: %.2f C\r\n", anguloRealImpressao, currentTemperature);
        }
        vTaskDelay(pdMS_TO_TICKS(1500)); // Envia a cada 1.5s
    }
}

// =========================================================================
// 9. FUNÇÕES DE SUPORTE (AS5600 & RPM)
// =========================================================================
int lerPosicaoAS5600_Raw() {
    Wire.beginTransmission(AS5600_ADDRESS);
    Wire.write(0x0C);
    if (Wire.endTransmission(false) != 0) return -1; 
    
    Wire.requestFrom(AS5600_ADDRESS, 2);
    if (Wire.available() == 2) {
        int highByte = Wire.read();
        int lowByte = Wire.read();
        return (highByte << 8) | lowByte; 
    }
    return -1; 
}

float lerAnguloAS5600_Graus() {
    int raw = lerPosicaoAS5600_Raw();
    if (raw == -1) return -1.0; 
    return (raw * 360.0) / 4096.0;
}

void IRAM_ATTR contador() {
    pulsos++;
}

void rpm_calc_task(void *pvParameters) {
    (void)pvParameters;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000)); // Amostragem precisa a cada 1 segundo
        
        noInterrupts();
        unsigned long copiaPulsos = pulsos;
        pulsos = 0; 
        interrupts();

        rpm = (copiaPulsos / 4.0) * 60.0; // Cálculo baseado em 4 furos
    }
}

int lerACS712Media() {
    const int N = 100;
    long soma = 0;
    for (int i = 0; i < N; i++) {
        soma += analogRead(ACS_PIN);
        delayMicroseconds(50);
    }
    soma= soma / N;
    return soma;
}
