// PC test on a synthetic PPG signal: g++ -std=c++17 -Wall -o test_ppg test/test_ppg.cpp && ./test_ppg
#include <cstdio>
#include <random>
#include "../esp32-low-power-heart-monitor/ppg.h"

static int failures = 0;
static void check(bool ok, const char *name) {
  printf("%s  %s\n", ok ? "OK  " : "FAIL", name);
  failures += !ok;
}

// IR level seen with a finger, breathing drift, systolic + dicrotic waves, noise
static float estimate(float bpm, float noise, unsigned seed, float seconds = 6) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> gauss(0, noise);
  ppg::HeartRate hr;
  float phase = (seed % 10) / 10.0f;
  for (int i = 0; i < seconds * ppg::FS; i++) {
    phase += bpm / 60 / ppg::FS;
    phase -= floorf(phase);
    float pulse = expf(-powf((phase - 0.25f) / 0.09f, 2)) + 0.35f * expf(-powf((phase - 0.55f) / 0.10f, 2));
    float breathing = 300 * sinf(6.2832f * 0.25f * i / ppg::FS);
    hr.feedSample(uint32_t(127000 + breathing - 1000 * pulse + gauss(rng)));
  }
  return hr.detectBPM();
}

int main() {
  float worst = 0; int missed = 0, runs = 0;
  for (int bpm = 45; bpm <= 145; bpm += 5)
    for (unsigned seed = 0; seed < 20; seed++, runs++) {
      float e = estimate(bpm, 40, seed);
      if (e == 0) missed++; else worst = fmaxf(worst, fabsf(e - bpm));
    }
  printf("45-145 BPM: %d runs, %d without a result, worst error %.2f BPM\n", runs, missed, worst);
  check(worst <= 3, "error within 3 BPM");
  check(missed <= runs / 50, "at most 2 % of windows without a result");
  check(estimate(75, 40, 1, 3) == 0, "no result before the window is filled");
  check(estimate(180, 40, 1) == 0, "180 BPM rejected (outside the 40-150 range)");

  ppg::HeartRate flat;
  for (int i = 0; i < 1000; i++) flat.feedSample(127000);
  check(flat.detectBPM() == 0, "no pulse on a flat signal");

  ppg::FingerDetector f;
  check(!f.update(1122), "no finger at 1122");
  check(f.update(127202), "finger at 127202");
  check(f.update(28000), "hysteresis keeps the finger at 28000");
  check(!f.update(20000), "finger removed at 20000");

  ppg::Stabilizer s;
  for (int i = 0; i < 5; i++) s.update(75);
  check(s.update(130) == 75, "single outlier ignored");
  for (int i = 0; i < 5; i++) s.update(130);
  check(fabsf(s.value() - 130) < 1, "lasting change accepted");

  ppg::Alarm a;
  a.evaluate(130, 98); a.evaluate(130, 98);
  check(!a.active(), "no alarm after 2 abnormal values");
  check(a.evaluate(130, 98), "alarm after 3 abnormal values");
  check(!a.evaluate(80, 98), "alarm stops when back to normal");
  a.evaluate(80, 85); a.evaluate(80, 85);
  check(a.evaluate(80, 85), "alarm on SpO2 below 90 %");
  printf("%d failure(s)\n", failures);
  return failures != 0;
}
