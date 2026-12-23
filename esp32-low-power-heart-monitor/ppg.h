// PPG signal processing and decision logic.
// Plain C++ (no Arduino dependency) so it can be tested on a PC: see test/test_ppg.cpp
#pragma once
#include <math.h>
#include <stdint.h>

namespace ppg {

constexpr int   FS = 100;                  // sampling rate (Hz)
constexpr int   WINDOW = 5 * FS;           // 5 s analysis window
constexpr int   MIN_SAMPLES = 4 * FS;      // first estimate after 4 s of signal
constexpr int   SETTLE = FS / 2;           // samples dropped after the finger is placed
constexpr int   MA_LEN = 5;                // moving-average (low-pass) length
constexpr float DC_ALPHA = 0.03f;          // DC tracking, about 0.5 Hz high-pass
constexpr float PEAK_RATIO = 0.55f;        // adaptive threshold: 55 % of the amplitude
constexpr int   REFRACTORY = 30;           // 300 ms between two peaks
constexpr float RR_TOLERANCE = 0.30f;      // reject the window if an interval is off by > 30 %
constexpr float BPM_MIN = 40, BPM_MAX = 150;        // plausibility range
constexpr uint32_t FINGER_ON = 30000, FINGER_OFF = 25000;  // IR hysteresis

// Finger presence with hysteresis.
class FingerDetector {
  bool on_ = false;
public:
  bool update(uint32_t ir) {
    if (on_ ? ir < FINGER_OFF : ir > FINGER_ON) on_ = !on_;
    return on_;
  }
};

// Sample-by-sample filtering, then peak detection over the sliding window.
class HeartRate {
  float buf_[WINDOW], ma_[MA_LEN];
  float dc_, sum_;
  int head_, count_, seen_;
public:
  HeartRate() { reset(); }

  void reset() {
    dc_ = sum_ = 0;
    head_ = count_ = seen_ = 0;
    for (float &v : ma_) v = 0;
  }

  void feedSample(uint32_t ir) {
    if (seen_ == 0) dc_ = ir;
    dc_ += DC_ALPHA * (ir - dc_);                 // high-pass: remove the DC level
    float x = dc_ - ir;                           // inverted: IR drops at each heartbeat
    int i = seen_ % MA_LEN;                       // low-pass: 5-point moving average
    sum_ += x - ma_[i];
    ma_[i] = x;
    // Bounded counter, still congruent modulo MA_LEN after the wrap.
    if (++seen_ >= SETTLE + 10 * MA_LEN) seen_ = SETTLE + 5 * MA_LEN;
    if (seen_ <= SETTLE) return;
    buf_[head_] = sum_ / MA_LEN;
    head_ = (head_ + 1) % WINDOW;
    if (count_ < WINDOW) count_++;
  }

  // Returns the heart rate in BPM, or 0 if the window is not usable.
  float detectBPM() const {
    if (count_ < MIN_SAMPLES) return 0;
    const int start = (head_ - count_ + WINDOW) % WINDOW;
    auto at = [&](int i) { return buf_[(start + i) % WINDOW]; };

    float lo = at(0), hi = at(0);
    for (int i = 1; i < count_; i++) {
      lo = fminf(lo, at(i));
      hi = fmaxf(hi, at(i));
    }
    if (hi - lo < 20) return 0;                   // flat signal: no pulse
    const float threshold = lo + PEAK_RATIO * (hi - lo);

    int peaks[WINDOW / REFRACTORY + 2], n = 0;
    for (int i = 1; i < count_ - 1; i++) {
      if (at(i) < threshold || at(i) < at(i - 1) || at(i) <= at(i + 1)) continue;
      if (n && i - peaks[n - 1] < REFRACTORY) {
        if (at(i) > at(peaks[n - 1])) peaks[n - 1] = i;   // keep the highest one
      } else {
        peaks[n++] = i;
      }
    }
    if (n < 3) return 0;

    const float rr = float(peaks[n - 1] - peaks[0]) / (n - 1);
    for (int i = 1; i < n; i++)                   // irregular intervals: motion artefact
      if (fabsf(peaks[i] - peaks[i - 1] - rr) > RR_TOLERANCE * rr) return 0;

    const float bpm = 60.0f * FS / rr;
    return (bpm >= BPM_MIN && bpm <= BPM_MAX) ? bpm : 0;
  }
};

// Median of the last 5 valid values + outlier rejection + exponential smoothing.
class Stabilizer {
  static constexpr int N = 5, MAX_REJECTS = 5;
  static constexpr float MAX_JUMP = 25, ALPHA = 0.3f;
  float hist_[N], out_;
  int n_, pos_, rejects_;
public:
  Stabilizer() { reset(); }
  void reset() { out_ = 0; n_ = pos_ = rejects_ = 0; }
  float value() const { return out_; }

  float update(float v) {
    if (out_ > 0 && fabsf(v - out_) > MAX_JUMP) {
      if (++rejects_ < MAX_REJECTS) return out_;
      reset();                                    // the change is real: start again from it
    }
    rejects_ = 0;
    hist_[pos_] = v;
    pos_ = (pos_ + 1) % N;
    if (n_ < N) n_++;
    float s[N];
    for (int i = 0; i < n_; i++) {                // insertion sort
      int j = i;
      for (; j > 0 && s[j - 1] > hist_[i]; j--) s[j] = s[j - 1];
      s[j] = hist_[i];
    }
    const float median = s[n_ / 2];
    out_ = out_ > 0 ? out_ + ALPHA * (median - out_) : median;
    return out_;
  }
};

// Alarm after 3 consecutive abnormal measurements. Clears on the first normal one.
class Alarm {
  int abnormal_ = 0;
public:
  static constexpr float LOW_BPM = 50, HIGH_BPM = 120, LOW_SPO2 = 90;
  void reset() { abnormal_ = 0; }
  bool active() const { return abnormal_ >= 3; }
  // A value of 0 means "not available" and is ignored.
  bool evaluate(float bpm, float spo2) {
    if (bpm <= 0 && spo2 <= 0) return active();
    const bool bad = (bpm > 0 && (bpm < LOW_BPM || bpm > HIGH_BPM)) ||
                     (spo2 > 0 && spo2 < LOW_SPO2);
    if (!bad) abnormal_ = 0;
    else if (abnormal_ < 3) abnormal_++;
    return active();
  }
};

}  // namespace ppg
