// exg_filters.h - digital filters for the ExG Pod Lite (header only, no Arduino dependencies,
// so the same code can be tested on a PC).
//
// Each application mode is a chain of second-order sections (biquads, RBJ cookbook designs):
//   high-pass (removes the Pill's DC level and electrode drift)
//   -> 50 Hz mains notch and its harmonics (100 Hz, and 150 Hz for EMG)
//   -> 4th-order Butterworth low-pass (two sections)
// Biquads run in double precision: the 0.5 Hz high-pass at 500 Hz puts its poles very close to the unit
// circle, and the ESP32-S3 has more than enough time for ~7 double biquads per sample at 1 kHz.
#pragma once
#include <math.h>

namespace exg {

struct Biquad {
  double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;  // normalised (a0 = 1)
  double z1 = 0, z2 = 0;                          // transposed direct form II state

  inline double step(double x) {
    double y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
  double dcGain() const { return (b0 + b1 + b2) / (1.0 + a1 + a2); }
  // put the filter in its steady state for a constant input c (no start-up transient)
  void settle(double c) {
    double y = dcGain() * c;
    z2 = b2 * c - a2 * y;
    z1 = b1 * c - a1 * y + z2;
  }
};

enum Kind { LOWPASS, HIGHPASS, NOTCH };

inline Biquad design(Kind kind, double fs, double f0, double Q) {
  const double w0 = 2.0 * M_PI * f0 / fs;
  const double c = cos(w0), s = sin(w0), alpha = s / (2.0 * Q);
  double b0, b1, b2, a0 = 1.0 + alpha, a1 = -2.0 * c, a2 = 1.0 - alpha;
  switch (kind) {
    case LOWPASS:  b0 = (1.0 - c) / 2.0; b1 = 1.0 - c;    b2 = (1.0 - c) / 2.0; break;
    case HIGHPASS: b0 = (1.0 + c) / 2.0; b1 = -(1.0 + c); b2 = (1.0 + c) / 2.0; break;
    default:       b0 = 1.0;             b1 = -2.0 * c;   b2 = 1.0;             break;  // NOTCH
  }
  Biquad q;
  q.b0 = b0 / a0; q.b1 = b1 / a0; q.b2 = b2 / a0; q.a1 = a1 / a0; q.a2 = a2 / a0;
  return q;
}

// ---------------------------------------------------------------- application modes
enum Mode { MODE_EEG = 0, MODE_ECG = 1, MODE_EMG = 2, MODE_RAW = 3, MODE_COUNT = 4 };

struct ModeSpec {
  const char *name;
  int fs;        // output sample rate (Hz)
  double hp;     // high-pass corner (Hz), 0 = none
  double lp;     // low-pass corner (Hz), 0 = none
  int harmonics; // mains notches: 50, 100, 150 Hz ... (count)
  double notchQ; // notch sharpness: Q 10 = 5 Hz wide at 50 Hz, tolerant of the grid drifting off 50.0 Hz
};

// EEG (YogaMind):   0.5-45 Hz at 500 SPS, notches at 50 and 100 Hz
// ECG (CardioBand): 0.5-40 Hz at 500 SPS, notches at 50 and 100 Hz
// EMG (MyoGuard):   20-400 Hz at 1000 SPS, notches at 50, 100 and 150 Hz
// RAW:              no filtering (only the Pill's 2.5 V mid-level removed), 500 SPS
static const ModeSpec MODES[MODE_COUNT] = {
  {"EEG", 500, 0.5, 45.0, 2, 10.0},
  {"ECG", 500, 0.5, 40.0, 2, 10.0},
  {"EMG", 1000, 20.0, 400.0, 3, 20.0},   // narrower notches keep more EMG power near 50 Hz
  {"RAW", 500, 0.0, 0.0, 0, 10.0},
};

const double MAINS_HZ = 50.0;   // India; use 60.0 where the mains is 60 Hz

class Chain {
 public:
  static const int MAX = 8;
  Biquad s[MAX];
  int n = 0;

  void build(Mode m, bool notch) {
    const ModeSpec &sp = MODES[m];
    n = 0;
    if (sp.hp > 0) s[n++] = design(HIGHPASS, sp.fs, sp.hp, M_SQRT1_2);
    if (notch)
      for (int h = 1; h <= sp.harmonics; h++)
        if (h * MAINS_HZ < 0.45 * sp.fs) s[n++] = design(NOTCH, sp.fs, h * MAINS_HZ, sp.notchQ);
    if (sp.lp > 0) {  // 4th-order Butterworth = two sections with these Q values
      s[n++] = design(LOWPASS, sp.fs, sp.lp, 0.54119610);
      s[n++] = design(LOWPASS, sp.fs, sp.lp, 1.30656296);
    }
  }
  // start every section in its steady state for a constant input x (avoids the long high-pass settling)
  void settle(double x) {
    for (int i = 0; i < n; i++) { s[i].settle(x); x *= s[i].dcGain(); }
  }
  inline double step(double x) {
    for (int i = 0; i < n; i++) x = s[i].step(x);
    return x;
  }
};

}  // namespace exg
