
#include <Arduino.h>
#include "driver/uart.h"

// ---------- Configurações ----------
#define SBUS_UART_NUM      UART_NUM_2
#define SBUS_RX_PIN        16
#define SBUS_TX_PIN        17   // não usado, mas precisa ser definido para o driver
#define SBUS_BAUD          100000

#define SBUS_FRAME_LEN     25
#define SBUS_START_BYTE    0x0F
#define SBUS_NUM_CHANNELS  16

// Faixa bruta típica do S.BUS (pode variar um pouco por fabricante)
#define SBUS_MIN_RAW       172
#define SBUS_MID_RAW       992
#define SBUS_MAX_RAW       1811

// ---------- Variáveis compartilhadas entre tasks ----------
static uint16_t g_channels[SBUS_NUM_CHANNELS] = {0};
static SemaphoreHandle_t g_channelsMutex;

// ---------- Função utilitária: mapeia valor bruto S.BUS para -100..100 ----------
int sbusToPercent(uint16_t raw, bool invert = false) {
  long val;
  if (raw <= SBUS_MID_RAW) {
    val = map(raw, SBUS_MIN_RAW, SBUS_MID_RAW, -100, 0);
  } else {
    val = map(raw, SBUS_MID_RAW, SBUS_MAX_RAW, 0, 100);
  }
  if (val < -100) val = -100;
  if (val > 100) val = 100;
  if (invert) val = -val;
  return (int)val;
}

// ---------- Decodifica um frame S.BUS de 25 bytes em 16 canais de 11 bits ----------
void decodeSbusFrame(const uint8_t *frame, uint16_t *channels) {
  channels[0]  = ((frame[1]       | frame[2] << 8))                     & 0x07FF;
  channels[1]  = ((frame[2] >> 3  | frame[3] << 5))                     & 0x07FF;
  channels[2]  = ((frame[3] >> 6  | frame[4] << 2  | frame[5] << 10))   & 0x07FF;
  channels[3]  = ((frame[5] >> 1  | frame[6] << 7))                     & 0x07FF;
  channels[4]  = ((frame[6] >> 4  | frame[7] << 4))                     & 0x07FF;
  channels[5]  = ((frame[7] >> 7  | frame[8] << 1  | frame[9] << 9))    & 0x07FF;
  channels[6]  = ((frame[9] >> 2  | frame[10] << 6))                    & 0x07FF;
  channels[7]  = ((frame[10] >> 5 | frame[11] << 3))                    & 0x07FF;
  channels[8]  = ((frame[12]      | frame[13] << 8))                    & 0x07FF;
  channels[9]  = ((frame[13] >> 3 | frame[14] << 5))                    & 0x07FF;
  channels[10] = ((frame[14] >> 6 | frame[15] << 2  | frame[16] << 10)) & 0x07FF;
  channels[11] = ((frame[16] >> 1 | frame[17] << 7))                    & 0x07FF;
  channels[12] = ((frame[17] >> 4 | frame[18] << 4))                    & 0x07FF;
  channels[13] = ((frame[18] >> 7 | frame[19] << 1  | frame[20] << 9))  & 0x07FF;
  channels[14] = ((frame[20] >> 2 | frame[21] << 6))                    & 0x07FF;
  channels[15] = ((frame[21] >> 5 | frame[22] << 3))                    & 0x07FF;
}

// ---------- Task: leitura contínua do S.BUS ----------
void sbusReaderTask(void *pvParameters) {
  uint8_t buf[SBUS_FRAME_LEN];
  uint8_t byteIn;
  int idx = 0;
  TickType_t lastByteTime = xTaskGetTickCount();

  for (;;) {
    int len = uart_read_bytes(SBUS_UART_NUM, &byteIn, 1, pdMS_TO_TICKS(5));

    if (len > 0) {
      TickType_t now = xTaskGetTickCount();

      // Gap de silêncio > 2ms indica início de um novo frame S.BUS
      if ((now - lastByteTime) > pdMS_TO_TICKS(2)) {
        idx = 0;
      }
      lastByteTime = now;

      if (idx == 0 && byteIn != SBUS_START_BYTE) {
        // ainda não sincronizou no início do frame, ignora byte
        continue;
      }

      buf[idx++] = byteIn;

      if (idx >= SBUS_FRAME_LEN) {
        // Frame completo: valida byte final (0x00 na maioria dos casos)
        if (buf[0] == SBUS_START_BYTE) {
          uint16_t localChannels[SBUS_NUM_CHANNELS];
          decodeSbusFrame(buf, localChannels);

          if (xSemaphoreTake(g_channelsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            memcpy(g_channels, localChannels, sizeof(localChannels));
            xSemaphoreGive(g_channelsMutex);
          }
        }
        idx = 0;
      }
    }
  }
}

// ---------- Task: impressão periódica dos canais 1-4 ----------
void printTask(void *pvParameters) {
  uint16_t localChannels[SBUS_NUM_CHANNELS];

  for (;;) {
    if (xSemaphoreTake(g_channelsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      memcpy(localChannels, g_channels, sizeof(localChannels));
      xSemaphoreGive(g_channelsMutex);
    }

    int ch1 = sbusToPercent(localChannels[0]);
    int ch2 = sbusToPercent(localChannels[1]);
    int ch3 = sbusToPercent(localChannels[2]);
    int ch4 = sbusToPercent(localChannels[3]);

    Serial.printf("RAW -> CH1: %4u  CH2: %4u  CH3: %4u  CH4: %4u   |   PCT -> CH1: %4d  CH2: %4d  CH3: %4d  CH4: %4d\n",
                  localChannels[0], localChannels[1], localChannels[2], localChannels[3],
                  ch1, ch2, ch3, ch4);

    vTaskDelay(pdMS_TO_TICKS(100)); // imprime a cada 100ms
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("Iniciando leitura S.BUS (R12DS)...");

  g_channelsMutex = xSemaphoreCreateMutex();

  // ---------- Configuração da UART para S.BUS ----------
  uart_config_t uart_config = {
    .baud_rate = SBUS_BAUD,
    .data_bits = UART_DATA_8_BITS,
    .parity    = UART_PARITY_EVEN,
    .stop_bits = UART_STOP_BITS_2,
    .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    .source_clk = UART_SCLK_APB,
  };

  uart_driver_install(SBUS_UART_NUM, 256, 0, 0, NULL, 0);
  uart_param_config(SBUS_UART_NUM, &uart_config);
  uart_set_pin(SBUS_UART_NUM, SBUS_TX_PIN, SBUS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

  // Inverte o sinal de RX por hardware/software interno do ESP32
  // (S.BUS é um sinal invertido: idle = LOW)
  uart_set_line_inverse(SBUS_UART_NUM, UART_SIGNAL_RXD_INV);

  // ---------- Criação das tasks no FreeRTOS ----------
  xTaskCreate(
    sbusReaderTask,
    "SBUS_Reader",
    4096,
    NULL,
    3,          // prioridade alta: leitura é sensível ao tempo
    NULL
  );

  xTaskCreate(
    printTask,
    "Print_Task",
    2048,
    NULL,
    1,          // prioridade mais baixa
    NULL
  );
}

void loop() {
  // Não usado: tudo roda nas tasks do FreeRTOS
  vTaskDelay(pdMS_TO_TICKS(1000));
}