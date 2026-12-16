// SPDX-License-Identifier: EUPL-1.2
// Run a WAV file through the Analyzer exactly as the firmware would and print one CSV row per hop (11.6 ms).
//
// Build (from the repo root):
//   g++ -std=c++14 -O2 -Iinclude -Ilib/beatsense/src -Itest/support tools/analyze_wav/main.cpp lib/beatsense/src/beatsense/analyzer.cpp -o
//   analyze_wav
// Run:
//   ./analyze_wav song.wav > song.csv        (22050 or 44100 Hz, 16/24/32-bit PCM or float, mono or stereo)
//   ./analyze_wav song.wav --gain-db -20     (simulate a quieter room)
//   ./analyze_wav song.wav --summary         (short text report instead of the CSV)
//   ./analyze_wav song.wav --clicks out.wav  (the song with a click on every predicted beat, to check sync by ear; lower pitch in a
//   breakdown)
//   ./analyze_wav song.wav --summary --csv song.csv   (both)
//   ./analyze_wav song.wav --max-filter 1    (Config::fluxMaxFilterBins, to compare vibrato suppression settings)
//   python3 tools/plot.py song.csv
#include <algorithm>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <utility>
#include <vector>
#include <beatsense/analyzer.h>
#include "wav.h"

namespace {

struct Row {
  double t;
  beatsense::Features f;
};

// Percentile (0-100) of a sample set, nearest rank
double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  size_t i = (size_t)(p / 100.0 * (double)(v.size() - 1) + 0.5);
  return v[i];
}

struct Segment {
  double start, end;
  std::vector<double> bpm;
  double median() const { return pct(bpm, 50); }
};

// Tempo segments: runs of frames within 3% of the segment's running mean; runs shorter than 2 s are absorbed (wobbles, and the
// transitions of a tempo change), then neighbours with a similar median are merged. A real excursion of a few seconds stays visible.
std::vector<Segment> tempoSegments(const std::vector<Row> &rows) {
  std::vector<Segment> segs;
  double mean = 0;
  for (const Row &r : rows) {
    if (r.f.bpm <= 0) continue;
    if (segs.empty() || fabs(r.f.bpm - mean) > 0.03 * mean) {
      segs.push_back(Segment{r.t, r.t, {}});
      mean = r.f.bpm;
    }
    Segment &s = segs.back();
    s.end = r.t;
    s.bpm.push_back(r.f.bpm);
    mean += (r.f.bpm - mean) / (double)s.bpm.size();
  }
  std::vector<Segment> kept;
  for (const Segment &s : segs) {
    if (s.end - s.start >= 2.0) kept.push_back(s);
  }
  std::vector<Segment> out;
  for (const Segment &s : kept) {
    if (!out.empty() && fabs(s.median() - out.back().median()) < 0.03 * out.back().median()) {
      out.back().end = s.end;
      out.back().bpm.insert(out.back().bpm.end(), s.bpm.begin(), s.bpm.end());
    } else {
      out.push_back(s);
    }
  }
  return out;
}

void summary(const std::vector<Row> &rows, const std::vector<double> &beatTimes, const std::vector<double> &realignTimes) {
  using namespace beatsense;
  if (rows.empty()) {
    printf("no audio\n");
    return;
  }
  const double dur = rows.back().t;
  double firstLock = -1;
  size_t locked = 0, withSignal = 0;
  for (const Row &r : rows) {
    if (firstLock < 0 && (r.f.status & proto::kStatusLocked)) firstLock = r.t;
    if (r.f.status & proto::kStatusLocked) locked++;
    if (r.f.status & proto::kStatusSignal) withSignal++;
  }
  printf("duration %.1f s, %zu frames, signal present %.0f%% of the time\n", dur, rows.size(), 100.0 * withSignal / rows.size());
  if (firstLock >= 0) printf("first lock at %.1f s\n", firstLock);
  else printf("never locked\n");
  printf("locked %.0f%% of the time\n", 100.0 * locked / rows.size());
  printf("tempo segments (start-end s, median BPM):\n");
  const std::vector<Segment> segs = tempoSegments(rows);
  if (segs.empty()) printf("  none\n");
  for (const Segment &s : segs) printf("  %6.1f - %6.1f  %6.2f\n", s.start, s.end, s.median());
  // Bar grid: re-alignments after the first choice, and how regular the beat clock is (std dev of the beat period after the first lock)
  printf("bar re-alignments: %zu", realignTimes.size());
  if (!realignTimes.empty()) {
    printf(" (at");
    for (size_t i = 0; i < realignTimes.size() && i < 10; i++) printf(" %.1f", realignTimes[i]);
    printf(realignTimes.size() > 10 ? " ... s)" : " s)");
  }
  printf("\n");
  {
    std::vector<double> per;
    for (size_t i = 1; i < beatTimes.size(); i++) {
      if (firstLock >= 0 && beatTimes[i - 1] >= firstLock) per.push_back((beatTimes[i] - beatTimes[i - 1]) * 1000.0);
    }
    if (per.size() >= 2) {
      double mean = 0, var = 0;
      for (double p : per) mean += p;
      mean /= (double)per.size();
      for (double p : per) var += (p - mean) * (p - mean);
      printf("beat period after first lock: mean %.1f ms, std dev %.2f ms (%zu beats)\n", mean, sqrt(var / (double)(per.size() - 1)),
             per.size() + 1);
    } else {
      printf("beat period after first lock: too few beats\n");
    }
  }
  // Breakdown segments: runs of frames with the status bit set
  {
    std::vector<std::pair<double, double>> bd;
    bool in = false;
    for (const Row &r : rows) {
      const bool b = (r.f.status & proto::kStatusBreakdown) != 0;
      if (b && !in) bd.push_back({r.t, r.t});
      if (b) bd.back().second = r.t;
      in = b;
    }
    printf("breakdowns: %zu\n", bd.size());
    for (const auto &s : bd) printf("  %6.1f - %6.1f  (%.1f s)\n", s.first, s.second, s.second - s.first);
  }
  std::vector<double> conf;
  for (const Row &r : rows) {
    if (firstLock >= 0 && r.t >= firstLock) conf.push_back(r.f.confidence);
  }
  if (!conf.empty()) printf("confidence after first lock (0-255): min %.0f, median %.0f\n", pct(conf, 0), pct(conf, 50));

  // Output ranges over the frames with signal present (silence is all zeros and would hide the real distribution)
  printf("u8 outputs over frames with signal: %% at 255, p50, p95\n");
  const char *names[] = {"onset_low", "onset_mid", "onset_high", "level_low", "level_mid", "level_high"};
  for (int k = 0; k < 6; k++) {
    std::vector<double> v;
    size_t at255 = 0;
    for (const Row &r : rows) {
      if (!(r.f.status & proto::kStatusSignal)) continue;
      const uint8_t x = k < 3 ? r.f.onsets[k] : r.f.levels[k - 3];
      v.push_back(x);
      if (x == 255) at255++;
    }
    printf("  %-10s %5.1f%%  p50 %3.0f  p95 %3.0f\n", names[k], v.empty() ? 0.0 : 100.0 * at255 / v.size(), pct(v, 50), pct(v, 95));
  }
  // Groove level over the locked frames: the percentiles say how much of the track is "full groove" (p50) and how often it dips (p10);
  // the fraction below 0.3 (77/255) is the time the host would run its beat effects at 30% or less
  {
    std::vector<double> gr;
    size_t low = 0;
    for (const Row &r : rows) {
      if (!(r.f.status & proto::kStatusLocked)) continue;
      gr.push_back(r.f.groove);
      if (r.f.groove < 77) low++;
    }
    if (gr.empty()) printf("groove: never locked\n");
    else
      printf("groove over locked frames (0-255): p10 %.0f, p50 %.0f, below 0.3: %.1f%% of the time\n", pct(gr, 10), pct(gr, 50),
             100.0 * low / gr.size());
  }
  std::vector<double> en, br, hz;
  for (const Row &r : rows) {
    if (r.f.status & proto::kStatusSignal) {
      en.push_back(r.f.energy);
      br.push_back(r.f.brightness);
      hz.push_back(r.f.centroidHz);
    }
  }
  printf("energy: min %.0f, median %.0f, max %.0f\n", pct(en, 0), pct(en, 50), pct(en, 100));
  printf("brightness: p5 %.0f, p50 %.0f, p95 %.0f (centroid p5 %.0f Hz, p50 %.0f Hz, p95 %.0f Hz)\n", pct(br, 5), pct(br, 50), pct(br, 95),
         pct(hz, 5), pct(hz, 50), pct(hz, 95));
  // Onset triggers as a host would count them (>= 160 fires, < 80 re-arms), and how many of them land on the 8th-note grid of the beat
  // clock (within 1/16 beat; random onsets would score 25%). Extra triggers off the grid are what vibrato suppression should remove.
  printf("onset triggers while locked: per minute, %% on the 8th grid\n");
  for (int g = 0; g < 3; g++) {
    size_t n = 0, onGrid = 0, locked = 0;
    bool armed = true;
    for (const Row &r : rows) {
      const uint8_t x = r.f.onsets[g];
      if (armed && x >= 160) {
        armed = false;
        if (r.f.status & proto::kStatusLocked) {
          n++;
          const double ph = r.f.beatPhase / 65536.0 * 2.0; // in 8ths
          const double d = fabs(ph - floor(ph + 0.5));
          if (d <= 0.125)
            onGrid++;
        }
      } else if (x < 80) {
        armed = true;
      }
      if (r.f.status & proto::kStatusLocked)
        locked++;
    }
    const double minutes = locked * (double)beatsense::Config::kHop / 22050.0 / 60.0;
    printf("  %-10s %6.1f  %5.1f%%\n", names[g], minutes > 0 ? n / minutes : 0.0, n ? 100.0 * onGrid / n : 0.0);
  }
}

// Click track: a short decaying sine on every predicted beat, louder with a higher pitch on beatInBar 0
// During a breakdown the clicks are an octave-and-a-bit lower (550 / 880 Hz) so the held clock is audible as such.
void addClick(std::vector<float> &x, double fs, double timeS, bool accent, bool breakdown) {
  const double hz = breakdown ? (accent ? 880.0 : 550.0) : (accent ? 1760.0 : 1100.0), amp = accent ? 0.7 : 0.35;
  const long start = (long)(timeS * fs + 0.5);
  const long len = (long)(0.03 * fs);
  for (long i = 0; i < len; i++) {
    const long idx = start + i;
    if (idx < 0 || idx >= (long)x.size()) continue;
    const double t = (double)i / fs;
    x[idx] += (float)(amp * exp(-t / 0.008) * sin(2.0 * M_PI * hz * t));
  }
}

} // namespace

int main(int argc, char **argv) {
  const char *in = nullptr, *clicksPath = nullptr, *csvPath = nullptr;
  float gainDb = 0;
  bool wantSummary = false;
  int maxFilter = -1;
  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--gain-db") && i + 1 < argc) gainDb = (float)atof(argv[++i]);
    else if (!strcmp(argv[i], "--clicks") && i + 1 < argc) clicksPath = argv[++i];
    else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csvPath = argv[++i];
    else if (!strcmp(argv[i], "--summary")) wantSummary = true;
    else if (!strcmp(argv[i], "--max-filter") && i + 1 < argc)
      maxFilter = atoi(argv[++i]);
    else if (argv[i][0] != '-' && !in) in = argv[i];
    else {
      fprintf(stderr, "unknown argument %s\n", argv[i]);
      in = nullptr;
      break;
    }
  }
  if (!in) {
    fprintf(stderr, "usage: %s file.wav [--gain-db dB] [--summary] [--csv out.csv|-] [--clicks out.wav] [--max-filter bins]\n", argv[0]);
    return 2;
  }
  wav::Audio audio;
  const std::string err = wav::read(in, audio);
  if (!err.empty()) {
    fprintf(stderr, "%s: %s\n", in, err.c_str());
    return 1;
  }
  const float g = powf(10.0f, gainDb / 20.0f);
  std::vector<int32_t> slots(audio.mono.size());
  for (size_t i = 0; i < slots.size(); i++) {
    float v = audio.mono[i] * g;
    v = v > 0.999999f ? 0.999999f : (v < -1.0f ? -1.0f : v);
    slots[i] = (int32_t)lrintf(v * 8388607.0f) * 256; // 24-bit data left-justified in a 32-bit slot, like the INMP441
  }

  // CSV goes to stdout unless a summary was asked for (then only if --csv says where)
  FILE *csv = nullptr;
  if (csvPath) csv = !strcmp(csvPath, "-") ? stdout : fopen(csvPath, "w");
  else if (!wantSummary) csv = stdout;
  if (csvPath && !csv) {
    fprintf(stderr, "cannot write %s\n", csvPath);
    return 1;
  }

  beatsense::Config cfg;
  if (maxFilter >= 0)
    cfg.fluxMaxFilterBins = (uint8_t)maxFilter;
  beatsense::Analyzer a(cfg);
  const size_t hop = beatsense::Config::kHop;
  const double fs = a.config().sampleRate;
  std::vector<float> clicks = audio.original;
  std::vector<Row> rows;
  std::vector<double> beatTimes, realignTimes;
  unsigned prevRealigns = 0;
  uint8_t prevCount = 0;
  bool havePrev = false;
  if (csv) {
    fprintf(csv, "time_s,onset_low,onset_mid,onset_high,bpm,beat_phase,beat_count,beat_in_bar,confidence,level_low,level_mid,level_high,"
                 "energy,status,breakdown,bd_ratio,groove,brightness,centroid_hz\n");
  }
  for (size_t i = 0; i + hop <= slots.size(); i += hop) {
    a.process(&slots[i], hop);
    const beatsense::Features &f = a.features();
    const double t = (double)(i + hop) / fs;
    if (csv) {
      fprintf(csv, "%.4f,%u,%u,%u,%.2f,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%.3f,%u,%u,%.0f\n", t, f.onsets[0], f.onsets[1], f.onsets[2], f.bpm,
              f.beatPhase, f.beatCount, f.beatInBar, f.confidence, f.levels[0], f.levels[1], f.levels[2], f.energy, f.status,
              (f.status & beatsense::proto::kStatusBreakdown) ? 1u : 0u, f.breakdownRatio, f.groove, f.brightness, f.centroidHz);
    }
    if (wantSummary) rows.push_back(Row{t, f});
    if (a.barRealignments() != prevRealigns) {
      realignTimes.push_back(t);
      prevRealigns = a.barRealignments();
    }
    // A beat the host would see: beatCount advanced, so the beat happened phase * period ago (phase is at the last sample)
    if (f.bpm > 0 && havePrev && (uint8_t)(f.beatCount - prevCount) == 1) {
      const double ago = f.beatPhase / 65536.0 * 60.0 / f.bpm;
      beatTimes.push_back(t - ago);
      if (clicksPath) addClick(clicks, audio.sourceRate, t - ago, f.beatInBar == 0, (f.status & beatsense::proto::kStatusBreakdown) != 0);
    }
    prevCount = f.beatCount;
    havePrev = true;
  }
  if (csv && csv != stdout) fclose(csv);
  if (wantSummary) summary(rows, beatTimes, realignTimes);
  if (clicksPath) {
    for (float &v : clicks) v = v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
    if (!wav::write16(clicksPath, clicks, audio.sourceRate)) {
      fprintf(stderr, "cannot write %s\n", clicksPath);
      return 1;
    }
  }
  return 0;
}
