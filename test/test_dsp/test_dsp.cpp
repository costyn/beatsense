// SPDX-License-Identifier: EUPL-1.2
#include <unity.h>
#include <math.h>
#include <stdio.h>
#include <algorithm>
#include <vector>
#include <beatsense/analyzer.h>
#include "../support/synth.h"

using namespace beatsense;

void setUp() {}
void tearDown() {}

static std::vector<float> sine(double hz, double amp, double seconds, double dc = 0) {
  std::vector<float> x((size_t)(seconds * synth::kFs));
  for (size_t i = 0; i < x.size(); i++) x[i] = (float)(dc + amp * sin(2.0 * M_PI * hz * i / synth::kFs));
  return x;
}

static size_t argmaxBand(const Analyzer &a) {
  const float *l = a.debugBandLog();
  size_t best = 0;
  for (size_t b = 1; b < Config::kBands; b++) {
    if (l[b] > l[best]) best = b;
  }
  return best;
}

// 65 Hz = band 0 (bins 1-2), 300 Hz = band 2 (5-7), 1 kHz = band 4 (14-24), 3 kHz = band 6 (50-99), 8 kHz = band 7 (100-255)
void test_band_mapping() {
  const double hz[] = {65, 150, 300, 450, 800, 1500, 3000, 8000};
  const size_t expect[] = {0, 1, 2, 3, 4, 5, 6, 7};
  for (int i = 0; i < 8; i++) {
    Analyzer a;
    synth::feed(a, sine(hz[i], 0.3, 0.5));
    char msg[40];
    snprintf(msg, sizeof msg, "band for %.0f Hz", hz[i]);
    TEST_ASSERT_EQUAL_UINT_MESSAGE(expect[i], argmaxBand(a), msg);
  }
}

void test_groups_levels_follow_frequency() {
  const double hz[] = {80, 700, 6000};
  for (int g = 0; g < 3; g++) {
    Analyzer a;
    synth::feed(a, sine(hz[g], 0.3, 2.0));
    const Features &f = a.features();
    for (int k = 0; k < 3; k++) {
      if (k == g) TEST_ASSERT_TRUE(f.levels[k] > 200);
      else TEST_ASSERT_TRUE_MESSAGE(f.levels[k] < 60, "other groups should stay low (Hann sidelobes only)");
    }
  }
}

// The DC blocker: a large DC offset must not change what the analysis sees, and DC alone is "no signal"
void test_dc_blocker() {
  Analyzer plain, offset, dcOnly;
  synth::feed(plain, sine(700, 0.1, 3.0));
  synth::feed(offset, sine(700, 0.1, 3.0, 0.4));
  for (int g = 0; g < 3; g++) TEST_ASSERT_INT_WITHIN(3, plain.features().levels[g], offset.features().levels[g]);
  synth::feed(dcOnly, std::vector<float>((size_t)(3 * synth::kFs), 0.5f));
  TEST_ASSERT_EQUAL_UINT8(0, dcOnly.features().status & proto::kStatusSignal);
}

static double meanLevel(const synth::Spec &sp, int group, double fromS, uint8_t agcMode = proto::kAgcNormal, uint8_t *peak = nullptr) {
  Analyzer a;
  a.setAgcMode(agcMode);
  double sum = 0;
  int n = 0;
  uint8_t pk = 0;
  synth::run(a, synth::render(sp), [&](double t, Analyzer &an) {
    if (t >= fromS) {
      sum += an.features().levels[group];
      n++;
      if (an.features().levels[group] > pk) pk = an.features().levels[group];
    }
  });
  if (peak) *peak = pk;
  return sum / n;
}

// Same music at -30 dB and -6 dB input ends up in the same level range
void test_agc_converges_across_input_gain() {
  // Low group at -30 dB vs -6 dB; mid/high carry less energy, so they get a smaller gap to stay above the AGC's -54 dBFS gain clamp
  for (int g = 0; g < 3; g++) {
    synth::Spec quiet, loud;
    quiet.seconds = loud.seconds = 25;
    quiet.gainDb = g == 0 ? -30 : -18;
    loud.gainDb = -6;
    uint8_t pkQ, pkL;
    const double q = meanLevel(quiet, g, 15, proto::kAgcNormal, &pkQ);
    const double l = meanLevel(loud, g, 15, proto::kAgcNormal, &pkL);
    TEST_ASSERT_TRUE_MESSAGE(q > 15 && l > 15, "levels should not be near zero");
    TEST_ASSERT_TRUE_MESSAGE(fabs(q - l) < 0.12 * fmax(q, l), "mean level differs between -30 dB and -6 dB input");
    TEST_ASSERT_TRUE(pkQ > 200 && pkL > 200);
  }
}

// Headroom: the levels are divided by 1.15 x the follower peak, so typical peaks land near 222 and almost no frame is pinned at 255
void test_levels_keep_headroom() {
  synth::Spec sp;
  sp.seconds = 45;
  sp.snareAmp = 0.25;
  for (int g = 0; g < 3; g++) {
    Analyzer a;
    std::vector<int> v;
    size_t at255 = 0;
    synth::run(a, synth::render(sp), [&](double t, Analyzer &an) {
      if (t < 15.0) return;
      v.push_back(an.features().levels[g]);
      if (an.features().levels[g] == 255) at255++;
    });
    std::sort(v.begin(), v.end());
    const int p99 = v[v.size() * 99 / 100], mx = v.back();
    char msg[80];
    snprintf(msg, sizeof msg, "group %d: p99 %d, max %d, %.2f%% at 255", g, p99, mx, 100.0 * at255 / v.size());
    printf("    %s\n", msg);
    TEST_ASSERT_TRUE_MESSAGE(p99 >= 190 && p99 <= 245, msg);
    TEST_ASSERT_TRUE_MESSAGE(at255 * 200 < v.size(), msg); // under 0.5% of the frames
  }
}

void test_agc_off_is_not_normalised() {
  synth::Spec quiet, loud;
  quiet.seconds = loud.seconds = 15;
  quiet.gainDb = -30;
  loud.gainDb = -6;
  const double q = meanLevel(quiet, 0, 8, proto::kAgcOff);
  const double l = meanLevel(loud, 0, 8, proto::kAgcOff);
  TEST_ASSERT_TRUE(l > 4 * fmax(q, 1.0));
}

void test_noise_gate_in_silence() {
  synth::Spec sp;
  sp.kickAmp = 0;
  sp.hatAmp = 0;
  sp.noiseRms = 6e-5; // -84 dBFS: roughly the INMP441 noise floor
  sp.seconds = 6;
  Analyzer a;
  synth::feed(a, synth::render(sp));
  const Features &f = a.features();
  TEST_ASSERT_EQUAL_UINT8(0, f.status & proto::kStatusSignal);
  for (int g = 0; g < 3; g++) {
    TEST_ASSERT_EQUAL_UINT8(0, f.levels[g]);
    TEST_ASSERT_EQUAL_UINT8(0, f.onsets[g]);
  }
  TEST_ASSERT_EQUAL_UINT8(0, f.confidence);
}

void test_gate_threshold_is_adjustable() {
  Analyzer a;
  a.setGateDb(-20.0f);
  synth::feed(a, sine(700, 0.05, 2.0)); // -29 dBFS peak
  TEST_ASSERT_EQUAL_UINT8(0, a.features().status & proto::kStatusSignal);
  Analyzer b;
  synth::feed(b, sine(700, 0.05, 2.0));
  TEST_ASSERT_EQUAL_UINT8(proto::kStatusSignal, b.features().status & proto::kStatusSignal);
}

// Kicks produce low-band onsets; a steady tone doesn't (after its own first attack)
void test_onsets_fire_on_kicks_not_on_steady_tone() {
  synth::Spec sp;
  sp.hats = false;
  sp.seconds = 8;
  Analyzer a;
  const double beat = 0.5;
  std::vector<double> peakAfterKick(16, 0);
  double idleMax = 0;
  synth::run(a, synth::render(sp), [&](double t, Analyzer &an) {
    if (t < 2.0) return;
    const double rel = t - sp.startS;
    const int n = (int)floor(rel / beat);
    const double since = rel - n * beat;
    if (since < 0.04) peakAfterKick[n] = fmax(peakAfterKick[n], an.features().onsets[0]); // within 40 ms of the kick
    if (since > 0.3) idleMax = fmax(idleMax, an.features().onsets[0]);
  });
  int kicks = 0, seen = 0;
  for (int n = 4; n < 15; n++) {
    kicks++;
    if (peakAfterKick[n] > 150) seen++;
  }
  TEST_ASSERT_EQUAL_INT_MESSAGE(kicks, seen, "kick missed by the low onset");
  TEST_ASSERT_TRUE_MESSAGE(idleMax < 40, "low onset fires between kicks");

  Analyzer tone;
  double toneMax = 0;
  synth::run(tone, sine(440, 0.2, 8.0), [&](double t, Analyzer &an) {
    if (t > 2.0) {
      for (int g = 0; g < 3; g++) toneMax = fmax(toneMax, an.features().onsets[g]);
    }
  });
  TEST_ASSERT_TRUE_MESSAGE(toneMax < 10, "steady tone produced onsets");
}

// Host-side hat gate as in Lumifera: fires at >= 160, re-arms below 80
struct Hysteresis {
  bool armed = true;
  int fires = 0;
  void feed(int v) {
    if (armed && v >= 160) {
      fires++;
      armed = false;
    } else if (!armed && v < 80) {
      armed = true;
    }
  }
};

// A room microphone sees the music 25-35 dB below line level; the high band's log flux is then only a few hundredths of a neper. The
// u8 onsets must still span the range (typical hit near 255) so a 160 / 80 gate fires once per hat.
void test_quiet_mic_onsets_span_the_range() {
  for (double gainDb : {-25.0, -30.0, -35.0}) {
    // Hats only, 138 BPM: one hat per beat, at the off-beat
    synth::Spec hats;
    hats.bpm = 138;
    hats.seconds = 30;
    hats.kickAmp = 0;
    hats.gainDb = gainDb; // the 0.002 background noise comes along: -84 .. -90 dBFS, the INMP441 floor
    Analyzer a;
    Hysteresis gate;
    synth::run(a, synth::render(hats), [&](double t, Analyzer &an) {
      if (t > 8.0)
        gate.feed(an.features().onsets[2]);
    });
    const double beatS = 60.0 / hats.bpm;
    const int expected = (int)((hats.seconds - 8.0) / beatS);
    char msg[96];
    snprintf(msg, sizeof msg, "hat gate fires %d times for ~%d hats at %.0f dB", gate.fires, expected, gainDb);
    // Not every hat reaches 160: an attack that straddles two hops splits its flux between them (peaks 125-255 across the hats, the
    // same on line-level audio), so a fraction of the hats stays under the trigger. Fewer than 80% would mean the scaling is off.
    TEST_ASSERT_TRUE_MESSAGE(gate.fires >= expected * 4 / 5 && gate.fires <= expected + 2, msg);

    // Full groove: every band reaches the top of the range
    synth::Spec groove;
    groove.bpm = 138;
    groove.seconds = 30;
    groove.snareAmp = 0.3;
    groove.gainDb = gainDb;
    Analyzer b;
    int mx[3] = {0, 0, 0};
    synth::run(b, synth::render(groove), [&](double t, Analyzer &an) {
      if (t < 8.0)
        return;
      for (int g = 0; g < 3; g++)
        mx[g] = std::max(mx[g], (int)an.features().onsets[g]);
    });
    for (int g = 0; g < 3; g++) {
      snprintf(msg, sizeof msg, "onset %d peaks at %d only (%.0f dB)", g, mx[g], gainDb);
      TEST_ASSERT_TRUE_MESSAGE(mx[g] >= 240, msg);
    }
  }
}

// Noise that is loud enough to open the gate (-64 .. -60 dBFS white hiss) has no hits in it: the onsets must stay below the gate's
// trigger, even though a quiet mic signal now gets a low normalisation floor
void test_noise_above_gate_does_not_fill_the_range() {
  for (double rms : {6.3e-4, 1e-3}) { // -64, -60 dBFS
    synth::Spec sp;
    sp.kickAmp = 0;
    sp.hatAmp = 0;
    sp.noiseRms = rms;
    sp.seconds = 40;
    Analyzer a;
    Hysteresis gate[3];
    int mx[3] = {0, 0, 0};
    bool signalSeen = false;
    synth::run(a, synth::render(sp), [&](double t, Analyzer &an) {
      signalSeen = signalSeen || (an.features().status & proto::kStatusSignal);
      if (t < 5.0)
        return;
      for (int g = 0; g < 3; g++) {
        gate[g].feed(an.features().onsets[g]);
        mx[g] = std::max(mx[g], (int)an.features().onsets[g]);
      }
    });
    TEST_ASSERT_TRUE_MESSAGE(signalSeen, "the noise should be above the gate (else this test proves nothing)");
    for (int g = 0; g < 3; g++) {
      char msg[96];
      snprintf(msg, sizeof msg, "noise %.0e rms: onset %d peaks at %d", rms, g, mx[g]);
      TEST_ASSERT_TRUE_MESSAGE(mx[g] < 160, msg);
      TEST_ASSERT_EQUAL_INT(0, gate[g].fires);
    }
  }
}

void test_clipping_flag() {
  synth::Spec loud;
  loud.kickAmp = 1.6; // clipped by the slot conversion
  loud.seconds = 3;
  Analyzer a;
  bool seen = false;
  synth::run(a, synth::render(loud), [&](double, Analyzer &an) { seen |= (an.features().status & proto::kStatusClipping) != 0; });
  TEST_ASSERT_TRUE(seen);
  Analyzer b;
  synth::Spec normal;
  normal.seconds = 3;
  bool bad = false;
  synth::run(b, synth::render(normal), [&](double, Analyzer &an) { bad |= (an.features().status & proto::kStatusClipping) != 0; });
  TEST_ASSERT_FALSE(bad);
}

// Feeding in odd-sized chunks must give exactly the same result as hop-sized blocks
void test_chunking_does_not_matter() {
  synth::Spec sp;
  sp.seconds = 8;
  const auto slots = synth::toSlots(synth::render(sp));
  Analyzer a, b;
  for (size_t i = 0; i + 256 <= slots.size(); i += 256) a.process(&slots[i], 256);
  size_t i = 0, chunk = 1;
  const size_t usable = slots.size() / 256 * 256;
  while (i < usable) {
    const size_t n = chunk < usable - i ? chunk : usable - i;
    b.process(&slots[i], n);
    i += n;
    chunk = chunk % 333 + 7;
  }
  TEST_ASSERT_EQUAL_UINT32(a.frameCount(), b.frameCount());
  TEST_ASSERT_EQUAL_FLOAT(a.features().bpm, b.features().bpm);
  TEST_ASSERT_EQUAL_UINT16(a.features().beatPhase, b.features().beatPhase);
  TEST_ASSERT_EQUAL_UINT8(a.features().levels[0], b.features().levels[0]);
}

void test_energy_tracks_loudness_changes() {
  // 40 s at one level, then 25 s at -12 dB: energy drops below average; steady music sits near 128
  synth::Spec a1;
  a1.seconds = 40;
  synth::Spec a2;
  a2.seconds = 25;
  a2.gainDb = -12;
  auto x = synth::render(a1);
  auto y = synth::render(a2);
  x.insert(x.end(), y.begin(), y.end());
  Analyzer an;
  int atSteady = 0, atEnd = 0;
  synth::run(an, x, [&](double t, Analyzer &a) {
    if (t > 39.9 && t < 40.0) atSteady = a.features().energy;
    atEnd = a.features().energy;
  });
  TEST_ASSERT_INT_WITHIN(15, 128, atSteady);
  TEST_ASSERT_TRUE_MESSAGE(atEnd < atSteady - 25, "energy should fall after the music gets quieter");
}

// Saw at 110 Hz through a resonant peak that sweeps 300 Hz -> 3 kHz -> 300 Hz once a second (an acid line or a filter sweep in a build)
// over a steady kick. The peak slides by a fraction of a bin per hop, which band-RMS flux reads as energy arriving in the next band.
static std::vector<float> kickWithSweep() {
  synth::Spec sp;
  sp.seconds = 30;
  sp.hats = false;
  std::vector<float> x = synth::render(sp);
  double ph = 0;
  for (size_t i = 0; i < x.size(); i++) {
    const double t = i / synth::kFs;
    double u = fmod(t, 2.0);
    u = u > 1 ? 2 - u : u; // up and down, no jump (a jump would be a real new sound)
    const double fc = 300 * pow(10.0, u);
    ph += 2 * M_PI * 110 / synth::kFs;
    double v = 0;
    for (int k = 1; k * 110 < 5000; k++) {
      const double d = log2(k * 110 / fc);
      v += sin(k * ph) / k * (0.2 + 8.0 * exp(-d * d / 0.02));
    }
    x[i] += (float)(0.06 * v);
  }
  return x;
}

// Max mid onset away from the kicks (more than 60 ms after one; kicks every 0.5 s from 0.2 s)
static int midOnsetOffKick(const std::vector<float> &x, uint8_t maxFilterBins) {
  Config c;
  c.fluxMaxFilterBins = maxFilterBins;
  Analyzer a(c);
  int mx = 0;
  synth::run(a, x, [&](double t, Analyzer &an) {
    if (t < 8.0)
      return;
    const double rel = t - 0.2;
    if (rel - floor(rel / 0.5) * 0.5 > 0.06)
      mx = std::max(mx, (int)an.features().onsets[1]);
  });
  return mx;
}

// SuperFlux vibrato suppression (Config::fluxMaxFilterBins): a sliding resonance is not an onset. Measured: 83 with plain band flux,
// 26 with the default radius of 1 bin.
void test_filter_sweep_is_not_an_onset() {
  const std::vector<float> x = kickWithSweep();
  const int plain = midOnsetOffKick(x, 0);
  const int filtered = midOnsetOffKick(x, Config().fluxMaxFilterBins);
  char msg[96];
  snprintf(msg, sizeof msg, "sweep mid onset: plain %d, max-filtered %d", plain, filtered);
  TEST_ASSERT_TRUE_MESSAGE(Config().fluxMaxFilterBins > 0, "vibrato suppression is off by default");
  TEST_ASSERT_TRUE_MESSAGE(filtered < 40, msg);
  TEST_ASSERT_TRUE_MESSAGE(plain > 2 * filtered, msg); // the test signal does provoke plain flux
}

// ...while real hits in the mid group still fire: every snare of a groove with snares on 2 and 4, and the sweep on top
void test_snares_fire_with_vibrato_suppression() {
  synth::Spec sp;
  sp.seconds = 30;
  sp.hats = false;
  sp.snareAmp = 0.3;
  Analyzer a;
  Hysteresis gate;
  int snaresHit = 0, lastSnare = -1;
  synth::run(a, synth::render(sp), [&](double t, Analyzer &an) {
    if (t < 8.0)
      return;
    const double rel = t - sp.startS;
    const int n = (int)floor(rel / 0.5);
    const int before = gate.fires;
    gate.feed(an.features().onsets[1]);
    if (gate.fires > before && (n & 1) && rel - n * 0.5 < 0.06 && n != lastSnare) {
      snaresHit++;
      lastSnare = n;
    }
  });
  TEST_ASSERT_EQUAL_INT(22, snaresHit); // snares at odd beats from 8 s to 30 s
}

// The centroid of a sine is its frequency (the brightness byte is that in octaves against its long-term average, 64 per octave)
void test_brightness_of_a_sine() {
  for (double hz : {400.0, 800.0, 1600.0, 3200.0}) {
    Analyzer a;
    synth::feed(a, sine(hz, 0.2, 2.0));
    char msg[64];
    snprintf(msg, sizeof msg, "%.0f Hz: centroid %.0f Hz", hz, a.features().centroidHz);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(hz * 0.03, hz, a.features().centroidHz, msg);
  }
}

// One octave up reads ~64 above the average, one octave below the average ~64 under it; the average follows slowly (180 s window)
void test_brightness_is_relative_to_the_average() {
  Analyzer a;
  synth::feed(a, sine(400.0, 0.2, 20.0));
  TEST_ASSERT_INT_WITHIN(2, 128, a.features().brightness);
  synth::feed(a, sine(800.0, 0.2, 2.0)); // the average has moved 2/22 octave by now: 128 + 64 * (1 - 2/22) = 186
  TEST_ASSERT_INT_WITHIN(4, 186, a.features().brightness);
  synth::feed(a, sine(200.0, 0.2, 2.0)); // 2 s an octave up and 2 s an octave down: the average is back at ~400 Hz, 128 - 64 = 64
  TEST_ASSERT_INT_WITHIN(4, 64, a.features().brightness);
}

// The centroid is a ratio, so the input level does not matter (down to the noise floor); without signal the byte is neutral (128), the
// centroid 0, and the average is kept for when the music returns
void test_brightness_ignores_level_and_needs_signal() {
  float hz[2];
  for (int k = 0; k < 2; k++) {
    synth::Spec sp;
    sp.seconds = 8;
    sp.gainDb = k == 0 ? 0.0 : -40.0;
    Analyzer a;
    synth::feed(a, synth::render(sp));
    hz[k] = a.features().centroidHz;
  }
  TEST_ASSERT_TRUE(hz[0] > 0);
  TEST_ASSERT_FLOAT_WITHIN(0.1, 0.0, log2f(hz[1] / hz[0])); // within a tenth of an octave
  Analyzer a;
  synth::feed(a, sine(400.0, 0.2, 10.0));
  synth::feed(a, std::vector<float>((size_t)(5 * synth::kFs), 0.0f));
  TEST_ASSERT_EQUAL_UINT8(128, a.features().brightness);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, a.features().centroidHz);
  synth::feed(a, sine(800.0, 0.2, 2.0)); // the average is still 400 Hz, not reset by the silence: 128 + 64 * (1 - 2/12) = 181
  TEST_ASSERT_INT_WITHIN(4, 181, a.features().brightness);
}

// A brighter mix reads brighter, and the reading is steady through the kicks: it is the centroid of the spectrum averaged over half a
// second. The synthetic groove is the hard case (only -54 dBFS white noise between the kicks, so single hops alternate between ~100 Hz and
// ~5 kHz, and the off-beat hats add an 8th-note swing): mean deviation 0.11 / 0.20 octave here, 1.1-1.2 for the centroid of single hops.
// On the real tracks the mean deviation from a 4 s average is 0.07-0.19 octave (Config::brightnessS, docs/design.md).
void test_brightness_follows_the_mix_not_the_kicks() {
  synth::Spec sp;
  sp.seconds = 10;
  sp.hats = false;
  std::vector<float> x = synth::render(sp);
  sp.hats = true;
  const std::vector<float> hats = synth::render(sp);
  x.insert(x.end(), hats.begin(), hats.end());
  Analyzer a;
  std::vector<double> oct[2], byte[2];
  synth::run(a, x, [&](double t, Analyzer &an) {
    const int k = t >= 10.0 ? 1 : 0;
    if (t - 10.0 * k >= 4.0) {
      oct[k].push_back(log2(an.features().centroidHz));
      byte[k].push_back(an.features().brightness);
    }
  });
  double mean[2], dev[2], meanByte[2];
  for (int k = 0; k < 2; k++) {
    double m = 0, d = 0, mb = 0;
    for (size_t i = 0; i < oct[k].size(); i++) {
      m += oct[k][i];
      mb += byte[k][i];
    }
    m /= (double)oct[k].size();
    for (double v : oct[k])
      d += fabs(v - m);
    mean[k] = m;
    dev[k] = d / (double)oct[k].size();
    meanByte[k] = mb / (double)byte[k].size();
  }
  char msg[160];
  snprintf(msg, sizeof msg, "kicks %.2f oct (dev %.2f, byte %.0f), kicks + hats %.2f oct (dev %.2f, byte %.0f)", mean[0], dev[0],
           meanByte[0], mean[1], dev[1], meanByte[1]);
  TEST_ASSERT_TRUE_MESSAGE(mean[1] > mean[0] + 0.47, msg);       // 20 on the old 42.5-per-octave scale
  TEST_ASSERT_TRUE_MESSAGE(meanByte[1] > meanByte[0] + 20, msg); // and the byte follows
  TEST_ASSERT_TRUE_MESSAGE(dev[0] < 0.35 && dev[1] < 0.35, msg); // 15 on the old scale
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_band_mapping);
  RUN_TEST(test_groups_levels_follow_frequency);
  RUN_TEST(test_dc_blocker);
  RUN_TEST(test_agc_converges_across_input_gain);
  RUN_TEST(test_levels_keep_headroom);
  RUN_TEST(test_agc_off_is_not_normalised);
  RUN_TEST(test_noise_gate_in_silence);
  RUN_TEST(test_gate_threshold_is_adjustable);
  RUN_TEST(test_onsets_fire_on_kicks_not_on_steady_tone);
  RUN_TEST(test_quiet_mic_onsets_span_the_range);
  RUN_TEST(test_noise_above_gate_does_not_fill_the_range);
  RUN_TEST(test_clipping_flag);
  RUN_TEST(test_chunking_does_not_matter);
  RUN_TEST(test_energy_tracks_loudness_changes);
  RUN_TEST(test_filter_sweep_is_not_an_onset);
  RUN_TEST(test_snares_fire_with_vibrato_suppression);
  RUN_TEST(test_brightness_of_a_sine);
  RUN_TEST(test_brightness_is_relative_to_the_average);
  RUN_TEST(test_brightness_ignores_level_and_needs_signal);
  RUN_TEST(test_brightness_follows_the_mix_not_the_kicks);
  return UNITY_END();
}
