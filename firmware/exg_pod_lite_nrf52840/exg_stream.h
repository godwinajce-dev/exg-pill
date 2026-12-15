// exg_stream.h - sample pipeline and Bluetooth packet format for the ExG Pod Lite.
// Header only and free of Arduino code, so the PC tests use exactly the same code as the pod.
//
// Signal path on the board: Pill OUT (0-5 V, resting at 2.5 V) -> R2 12k / R3 15k divider -> XIAO A0.
// The ADC therefore sees 15/27 of the Pill output; we undo that, remove the 2.5 V mid-level and filter.
//
// Packet (one BLE notification, 20 bytes, little-endian, fits the default 23-byte ATT MTU):
//   [0..1] seq    uint16  packet counter (wraps); a gap means packets were lost
//   [2]    flags  bits 0-1 mode (0 EEG, 1 ECG, 2 EMG, 3 RAW), bit 2 notch on, bit 3 clipping in this packet
//   [3]    count  number of samples (always 8)
//   [4..19] 8 x int16 samples, Pill-output millivolts x 10 (0.1 mV units), oldest first
#pragma once
#include <stdint.h>
#include <string.h>
#include "exg_filters.h"

namespace exg {

const double DIVIDER = 27.0 / 15.0;   // Pill volts per ADC volt (R2 12k + R3 15k)
const double PILL_MID = 2500.0;       // Pill output at rest (mV)
const double CLIP_LO = 100.0;         // Pill output this close to a rail (mV) = saturated, usually an electrode off
const double CLIP_HI = 4900.0;

const int SAMPLES_PER_PACKET = 8;
const int PACKET_BYTES = 4 + 2 * SAMPLES_PER_PACKET;

// one processed sample, passed from the ADC task to the Bluetooth side
struct Sample {
  int16_t v;     // 0.1 mV units
  uint8_t clip;  // 1 = Pill output saturated
  uint8_t cfg;   // mode | notch << 2, so the sender knows which settings produced it
};

inline uint8_t makeCfg(Mode m, bool notch) { return (uint8_t)((m & 3) | (notch ? 4 : 0)); }

inline int16_t toUnits(double mv) {
  double u = mv * 10.0;
  if (u > 32767.0) return 32767;
  if (u < -32768.0) return -32768;
  return (int16_t)(u >= 0 ? u + 0.5 : u - 0.5);
}

class Pipeline {
 public:
  Mode mode = MODE_EEG;
  bool notch = true;

  void configure(Mode m, bool n) {
    mode = m;
    notch = n;
    chain_.build(m, n);
    primed_ = false;
  }
  uint8_t cfg() const { return makeCfg(mode, notch); }
  int fs() const { return MODES[mode].fs; }

  // adc_mv: calibrated, oversampled ADC reading in millivolts. Returns filtered Pill-output millivolts.
  double process(double adc_mv, bool &clip) {
    const double pill = adc_mv * DIVIDER;
    clip = pill < CLIP_LO || pill > CLIP_HI;
    const double x = pill - PILL_MID;
    if (!primed_) {  // start the filters as if this level had always been there: no start-up transient
      chain_.settle(x);
      primed_ = true;
    }
    return chain_.step(x);
  }
  Sample sample(double adc_mv) {
    bool clip;
    const double y = process(adc_mv, clip);
    Sample s;
    s.v = toUnits(y);
    s.clip = clip ? 1 : 0;
    s.cfg = cfg();
    return s;
  }

 private:
  Chain chain_;
  bool primed_ = false;
};

// collects samples into 20-byte packets
class Packer {
 public:
  // start a new packet for samples made with these settings (drops a half-filled one)
  void begin(uint8_t cfg) {
    cfg_ = cfg;
    n_ = 0;
    clip_ = false;
  }
  uint8_t cfg() const { return cfg_; }

  // add a sample; returns true when the packet is full and data() is ready to send
  bool push(const Sample &s) {
    if (s.cfg != cfg_) begin(s.cfg);
    buf_[4 + 2 * n_] = (uint8_t)(s.v & 0xFF);
    buf_[5 + 2 * n_] = (uint8_t)((uint16_t)s.v >> 8);
    if (s.clip) clip_ = true;
    if (++n_ < SAMPLES_PER_PACKET) return false;
    buf_[0] = (uint8_t)(seq_ & 0xFF);
    buf_[1] = (uint8_t)(seq_ >> 8);
    buf_[2] = (uint8_t)(cfg_ | (clip_ ? 8 : 0));
    buf_[3] = (uint8_t)SAMPLES_PER_PACKET;
    seq_++;
    n_ = 0;
    clip_ = false;
    return true;
  }
  const uint8_t *data() const { return buf_; }
  uint16_t seq() const { return seq_; }

 private:
  uint8_t buf_[PACKET_BYTES] = {0};
  uint8_t cfg_ = 0xFF;
  int n_ = 0;
  bool clip_ = false;
  uint16_t seq_ = 0;
};

}  // namespace exg
