// Núcleo de processamento do projeto "PDS Pipoca" — independente de plataforma
//
// Cadeia: amostra -> passa-alta IIR (SOS, 3 kHz) -> potência média em blocos de 160
//         amostras (10 ms) -> detector causal de picos -> taxa de eventos (5 s)
//         -> máquina de estados (0 aguarda, 1 confirma, 2 monitora, 3 finalizado).

#pragma once
#include <stdint.h>
#include "coef_sos.h"

namespace pds {

// ---- Parâmetros (seção 7 do relatório) ----
constexpr int   kFs            = 16000;
constexpr int   kBlock         = 160;      // 10 ms
constexpr float kBlockMs       = 10.0f;
constexpr float kPowerThresh   = 0.0005f;  // limiar de potência
constexpr int   kMinDistBlocks = 5;        // 50 ms entre picos
constexpr float kMaxWidthMs    = 20.0f;    // largura máxima a meia altura
constexpr int   kRateWinBlocks = 500;      // 5 s
constexpr float kEnableRate    = 1.2f;     // eventos/s
constexpr int   kConfirmBlocks = 100;      // 1 s
constexpr int   kSilenceBlocks = 300;      // 3 s sem evento

// ---- Filtro: cascata de biquads, forma direta II transposta (estado persistente) ----
struct SosFilter {
  float z1[kNumSections] = {0}, z2[kNumSections] = {0};
  inline float process(float x) {
    for (int s = 0; s < kNumSections; ++s) {
      const float* c = kSos[s];
      float y = c[0] * x + z1[s];
      z1[s] = c[1] * x - c[3] * y + z2[s];
      z2[s] = c[2] * x - c[4] * y;
      x = y;
    }
    return x;
  }
  void reset() { for (int s = 0; s < kNumSections; ++s) z1[s] = z2[s] = 0; }
};

// ---- Detector causal de estouros sobre a sequência de potências por bloco ----
// Um pico em p[n-1] é detectado quando p[n] < p[n-1] (e p[n-1] >= p[n-2], > limiar).
// A largura a meia altura usa interpolação linear nos dois cruzamentos; o evento só é
// aceito quando o cruzamento à direita ocorre (atraso de confirmação <= ~20 ms).
// Rejeita: largura > 20 ms, ou pico a menos de 50 ms do último evento aceito.
// OBS.: reconstruído a partir da descrição do relatório (as seções 53/54 não estavam no
// script disponível). Validar contra o MATLAB antes de confiar nos números.
class EventDetector {
 public:
  // Alimenta a potência de um bloco; true se um evento foi confirmado neste bloco.
  bool push(float p) {
    bool accepted = false;

    if (pending_) {
      ++j_;                                   // blocos após o pico
      if (p < half_) {
        float xr = (j_ - 1) + (prev_ - half_) / (prev_ - p);
        float width = (xr + leftOff_) * kBlockMs;
        if (width <= kMaxWidthMs && (peakIdx_ - lastEventIdx_) >= kMinDistBlocks) {
          lastEventIdx_ = peakIdx_;
          lastWidthMs_ = width;
          ++events_;
          accepted = true;
        } else {
          ++rejected_;
        }
        pending_ = false;
      } else if ((j_ + leftOff_) * kBlockMs > kMaxWidthMs) {
        ++rejected_;                          // ainda acima da meia altura além de 20 ms
        pending_ = false;
      } else {
        prev_ = p;
      }
    } else if (n_ >= 4 && h_[3] > kPowerThresh && h_[3] >= h_[2] && h_[3] > p) {
      // Pico no bloco anterior (h_[3]); h_[2], h_[1], h_[0] são os blocos à esquerda.
      float pk = h_[3];
      half_ = 0.5f * pk;
      float off = -1;
      float right = pk;                        // valor acima da meia altura mais próximo
      for (int i = 2; i >= 0; --i) {
        if (h_[i] < half_) { off = (2 - i) + (right - half_) / (right - h_[i]); break; }
        right = h_[i];
      }
      if (off < 0 || off * kBlockMs > kMaxWidthMs) {
        ++rejected_;                           // largura à esquerda já excede o limite
      } else {
        leftOff_ = off;
        peakIdx_ = n_ - 1;
        j_ = 0;
        prev_ = pk;
        pending_ = true;
        // O bloco atual p é o primeiro após o pico: avalia-o já.
        ++j_;
        if (p < half_) {
          float xr = (pk - half_) / (pk - p);
          float width = (xr + leftOff_) * kBlockMs;
          if (width <= kMaxWidthMs && (peakIdx_ - lastEventIdx_) >= kMinDistBlocks) {
            lastEventIdx_ = peakIdx_;
            lastWidthMs_ = width;
            ++events_;
            accepted = true;
          } else {
            ++rejected_;
          }
          pending_ = false;
        } else if ((j_ + leftOff_) * kBlockMs > kMaxWidthMs) {
          ++rejected_;
          pending_ = false;
        } else {
          prev_ = p;
        }
      }
    }

    h_[0] = h_[1]; h_[1] = h_[2]; h_[2] = h_[3]; h_[3] = p;
    ++n_;
    return accepted;
  }

  uint32_t events() const { return events_; }
  uint32_t rejected() const { return rejected_; }
  float lastWidthMs() const { return lastWidthMs_; }

 private:
  float h_[4] = {0, 0, 0, 0};                // h_[3] = bloco anterior ao atual
  int32_t n_ = 0;                            // blocos já processados
  bool pending_ = false;
  float half_ = 0, prev_ = 0, leftOff_ = 0, lastWidthMs_ = 0;
  int j_ = 0;
  int32_t peakIdx_ = 0, lastEventIdx_ = -1000000;
  uint32_t events_ = 0, rejected_ = 0;
};

// ---- Taxa de eventos (janela de 5 s) + máquina de estados ----
class Monitor {
 public:
  enum State : uint8_t { kWaiting = 0, kConfirming = 1, kMonitoring = 2, kDone = 3 };

  // Chamar uma vez por bloco (10 ms). Retorna o estado atual.
  State update(bool event) {
    uint8_t e = event ? 1 : 0;
    sum_ += e - ring_[idx_];
    ring_[idx_] = e;
    idx_ = (idx_ + 1) % kRateWinBlocks;
    rate_ = sum_ / (kRateWinBlocks * kBlockMs / 1000.0f);   // eventos/s

    switch (state_) {
      case kWaiting:
        if (rate_ >= kEnableRate) { state_ = kConfirming; confirm_ = 1; }
        break;
      case kConfirming:
        if (rate_ >= kEnableRate) {
          if (++confirm_ >= kConfirmBlocks) { state_ = kMonitoring; silence_ = 0; }
        } else {
          state_ = kWaiting;
        }
        break;
      case kMonitoring:
        if (event) silence_ = 0;
        else if (++silence_ >= kSilenceBlocks) state_ = kDone;
        break;
      case kDone:
        break;                               // mantém a saída até reset()
    }
    return state_;
  }

  void reset() { *this = Monitor(); }
  State state() const { return state_; }
  float rate() const { return rate_; }
  bool alarm() const { return state_ == kDone; }

 private:
  uint8_t ring_[kRateWinBlocks] = {0};
  int idx_ = 0, sum_ = 0, confirm_ = 0, silence_ = 0;
  float rate_ = 0;
  State state_ = kWaiting;
};

// ---- Pipeline completo: amostra a amostra ----
class Pipeline {
 public:
  // Retorna true quando fecha um bloco de 160 amostras (potência/estado atualizados).
  bool pushSample(float x) {
    float y = filt_.process(x);
    acc_ += y * y;
    if (++k_ < kBlock) return false;
    lastPower_ = acc_ / kBlock;
    acc_ = 0; k_ = 0;
    lastEvent_ = det_.push(lastPower_);
    mon_.update(lastEvent_);
    return true;
  }
  void reset() { filt_.reset(); det_ = EventDetector(); mon_.reset(); acc_ = 0; k_ = 0; }
  void restartMonitor() { mon_ = Monitor(); }   // botão: reinicia só a decisão

  float power() const { return lastPower_; }
  bool event() const { return lastEvent_; }
  const EventDetector& detector() const { return det_; }
  const Monitor& monitor() const { return mon_; }

 private:
  SosFilter filt_;
  EventDetector det_;
  Monitor mon_;
  float acc_ = 0, lastPower_ = 0;
  int k_ = 0;
  bool lastEvent_ = false;
};

}  // namespace pds
