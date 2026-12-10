// PDS Pipoca — ESP32 + INMP441 (I2S) + buzzer + botão + 2 LEDs
// Cadeia: filtro IIR passa-alta 3 kHz -> potência em blocos de 10 ms -> detector de estouros
//         -> taxa de eventos (5 s) -> máquina de estados -> LED "fim" + buzzer.

#include <Arduino.h>
#include <driver/i2s.h>
#include "pds_core.h"

// ===================== PINAGEM — CONFERIR COM O PROTÓTIPO =====================
constexpr int PIN_I2S_SCK    = 26;   // INMP441 SCK (BCLK)
constexpr int PIN_I2S_WS     = 25;   // INMP441 WS  (LRCLK)
constexpr int PIN_I2S_SD     = 33;   // INMP441 SD  (dados)  — L/R do INMP441 em GND (canal esquerdo)
constexpr int PIN_BUZZER     = 27;   // módulo de buzzer ativo
constexpr bool BUZZER_ACTIVE_LOW = true;  // true = módulo "low level trigger" (soa com LOW); false = soa com HIGH
constexpr int PIN_LED_ANALISE = 2;   // LED da placa: aceso enquanto a análise está acontecendo
constexpr int PIN_LED_FIM    = 16;   // LED externo (resistor ~330 R para GND): pipoca terminou
constexpr int PIN_BUTTON     = 4;    // botão de início/reinício, para GND (INPUT_PULLUP)
// ==============================================================================

// Escala: a amostra bruta de 32 bits (24 úteis, alinhadas à esquerda) vira float em [-1, 1).
constexpr float INPUT_GAIN = 1.0f;

constexpr bool DEBUG_LOG = true;
constexpr bool START_ON_BOOT = false;   // true = já começa analisando ao ligar (sem apertar o botão)

static pds::Pipeline pipeline;
static int32_t raw[pds::kBlock];

static uint32_t maxProcUs = 0, lateBlocks = 0, blockCount = 0;
static uint32_t lastBtnMs = 0;
static bool btnWasDown = false;

static bool analyzing = false;   // análise em andamento  -> LED da placa
static bool finished  = false;   // pipoca terminou       -> LED "fim" + buzzer

void setBuzzer(bool on) {
  digitalWrite(PIN_BUZZER, (on != BUZZER_ACTIVE_LOW) ? HIGH : LOW);
}

void startAnalysis() {
  pipeline.reset();              // filtro, detector e máquina de estados do zero
  maxProcUs = 0; lateBlocks = 0; blockCount = 0;
  analyzing = true;
  finished = false;
  if (DEBUG_LOG) Serial.println("analise iniciada");
}

void setupI2S() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = pds::kFs;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;               // 8 x 10 ms = 80 ms de folga
  cfg.dma_buf_len = pds::kBlock;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = false;
  cfg.fixed_mclk = 0;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_I2S_SCK;
  pins.ws_io_num = PIN_I2S_WS;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = PIN_I2S_SD;

  i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr);
  i2s_set_pin(I2S_NUM_0, &pins);
  i2s_zero_dma_buffer(I2S_NUM_0);
}

void setup() {
  Serial.begin(115200);
  setBuzzer(false);                    // define o nível "mudo" antes de virar saída
  pinMode(PIN_BUZZER, OUTPUT);
  setBuzzer(false);
  pinMode(PIN_LED_ANALISE, OUTPUT);
  pinMode(PIN_LED_FIM, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  digitalWrite(PIN_LED_ANALISE, LOW);
  digitalWrite(PIN_LED_FIM, LOW);
  setupI2S();
  if (START_ON_BOOT) startAnalysis();
  Serial.println("PDS Pipoca: iniciado (aperte o botao para analisar)");
}

void loop() {
  // Lê sempre (mesmo parado) para o DMA não encher; o loop roda a cada bloco de 10 ms.
  size_t bytes = 0;
  i2s_read(I2S_NUM_0, raw, sizeof(raw), &bytes, portMAX_DELAY);
  const int n = bytes / sizeof(int32_t);

  if (analyzing) {
    uint32_t t0 = micros();
    bool blockDone = false;
    for (int i = 0; i < n; ++i) {
      float x = (float)raw[i] * (INPUT_GAIN / 2147483648.0f);
      blockDone = pipeline.pushSample(x) || blockDone;
    }
    uint32_t dt = micros() - t0;

    if (blockDone) {
      ++blockCount;
      if (dt > maxProcUs) maxProcUs = dt;
      if (dt > 10000) ++lateBlocks;     // processamento mais lento que o bloco (10 ms)

      const auto& mon = pipeline.monitor();

      if (DEBUG_LOG) {
        if (pipeline.event())
          Serial.printf("evento t=%.2fs P=%.5f larg=%.1fms\n", millis() / 1000.0f,
                        pipeline.power(), pipeline.detector().lastWidthMs());
        if (blockCount % 100 == 0)
          Serial.printf("t=%lus estado=%d taxa=%.2f/s proc_max=%luus atrasos=%lu\n",
                        millis() / 1000, (int)mon.state(), mon.rate(),
                        (unsigned long)maxProcUs, (unsigned long)lateBlocks);
      }

      if (mon.alarm()) {                // pipoca terminou de estourar
        analyzing = false;
        finished = true;
        if (DEBUG_LOG) Serial.println("pipoca pronta");
      }
    }
  }

  // Saídas
  digitalWrite(PIN_LED_ANALISE, analyzing);                              // aceso durante a análise
  digitalWrite(PIN_LED_FIM, finished);                                   // aceso fixo ao terminar
  setBuzzer(finished && ((millis() / 300) % 2 == 0));                    // bipa (300 ms) ao terminar

  // Botão: inicia/reinicia a análise 
  const bool btnDown = (digitalRead(PIN_BUTTON) == LOW);
  if (btnDown && !btnWasDown && millis() - lastBtnMs > 300) {
    lastBtnMs = millis();
    startAnalysis();
  }
  btnWasDown = btnDown;
}