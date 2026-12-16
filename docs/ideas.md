# Ideas

Ideas for where beatsense could go next. Nothing here is planned or decided; it is a place to collect thoughts and the reasoning behind
them, so they don't have to be rediscovered. Move an idea to an issue or a plan once it is decided.

## Open question: what do the lights need?

Getting the data across is the easy part. The hard part, in Lumifera, has been effects that both look good and are clearly noticeable.
Before adding signals, it is worth finding out which few already make a visible difference (beat phase, groove, the drop / bass-gone bit,
onsets, levels) and which are noise to the eye. Uzumaru has no audio reactivity yet, so it is a clean place to experiment without
Lumifera's existing patterns in the way.

## Standalone, networked module

Today beatsense is an I2C slave for one directly connected host. Idea: make it a standalone module that broadcasts its frames to several
hosts (Lumifera, Uzumaru, ...), and keep I2C for a wired, fully standalone setup.

**Latency is less of a problem than it looks**, because the frame carries state, not events: "the beat is at phase X as of time T". The
receiver extrapolates the phase to "now" (as `onRequest()` already does for I2C), so a constant delay cancels out. Only jitter becomes
phase error, and the receiver can filter it: a sender timestamp and sequence number in each packet, a minimum-delay (NTP-style) offset
estimate, and the host's own beat clock, disciplined by the packets. Per-hit data (onsets, levels) do carry the network's latency and jitter.

**Transport options**

| | Latency | Tail / loss | Needs an AP |
|---|---|---|---|
| ESP-NOW broadcast | ~1-3 ms | no ACK; at 86 packets/s a lost one doesn't matter | no |
| UDP unicast per host, via the AP | ~3-10 ms | retried, bursts of 20-50+ ms | yes |
| UDP broadcast / multicast, via the AP | bad | buffered by the AP to the next DTIM beacon (100-300 ms) if any client power-saves; sent at a low basic rate, no ACK | yes |

ESP-NOW is the preferred option. It keeps Lumifera's "no Wi-Fi required" goal (the reason WLED-MM audio sync was dropped, Lumifera
`audio-processing-plan.md` 2b). Wi-Fi (IP) and ESP-NOW can run at the same time: they share the radio, so ESP-NOW uses the channel of the
current Wi-Fi connection. All devices on one AP share its channel. In a mesh / multi-AP network the APs are usually on different
channels (1/6/11) and roaming moves a device between them; if that ever matters, beatsense can send on each channel in turn, or the hosts
can be pinned to one AP. Receivers need `WiFi.setSleep(false)`.

**What would change**

- Packet: the 18-byte frame plus a header (magic, version, sequence, sender timestamp in us), in `beatsense_protocol.h` (MIT) so any
  host can include it. Keep the packet transport-agnostic (the same over I2C, ESP-NOW, UDP).
- Onsets: "peak since the previous read, cleared on read" only works with one reader. With broadcast: peak since the previous packet;
  receivers detect lost packets by the sequence number.
- Write registers: the latency trim becomes a receiver-side setting. Tap, AGC mode and noise gate need a return path (ESP-NOW unicast or a
  small web page on the board) and a rule for which host may set them.
- Firmware: audio task pinned to core 1 (Wi-Fi runs on core 0). Current draw rises from ~40-60 mA (radio off) by about 80-100 mA; check
  whether the transmit bursts ripple into the mic supply.
- Portable: a receiver-side clock-sync helper (offset estimate + beat clock) would be a small portable header with a native test.

## Line-in (WM8782)

An I2S ADC (stereo, 24-bit) for line-level input instead of the room mic. It didn't work with WLED-MM. The usual cause is MCLK: the
WM8782 needs a master clock (256 x fs, from the MCU or an oscillator on the module), and the classic ESP32 that WLED-MM mostly targets
can only output MCLK on GPIO0/1/3. The ESP32-S3 can route MCLK to any GPIO.

- Code: a second audio-input source in `src/` behind one small input interface; the DSP core doesn't change.
- Tuning: no acoustic delay and no room noise, so the noise gate (`gateDb`), the AGC defaults and `onsetLatencySamples` need their own
  values. The onset output floors (`onsetOutFloor`) were tuned for the quiet mic and should be checked on line level (the original 1.0
  nepers floor was tuned on line-level WAVs).

## Ethernet / PoE

Appealing: one cable, no Wi-Fi configuration. The ESP32-S3 has no Ethernet MAC, so either an SPI Ethernet chip (W5500) or a classic
ESP32 PoE board (Olimex ESP32-POE, WT32-ETH01; RMII). The classic ESP32 has an FPU, so the DSP core runs there too.

If the receivers are on Wi-Fi, frames sent from Ethernet into the LAN reach them through the AP, which brings back the multicast
problem above (unicast per host is needed). Combination: Ethernet for IP (config, web UI, OTA), the radio on only for ESP-NOW frames on a
fixed channel.

## From esphome-audio-reactive

[absent42/esphome-audio-reactive](https://github.com/absent42/esphome-audio-reactive) (MIT, looked at 2026-12-13, last commit
2026-07-02). An ESPHome component that publishes Home Assistant sensors (levels every ~50 ms, BPM every ~1 s) for Aqara lights, on
ESP32 / ESP32-S3 boards with PDM or codec mics. Its "pro" tier (S3 with PSRAM): 44.1 kHz, 2048-point FFT, 32 mel bands, SuperFlux
onsets, a BTrack-style beat tracker, 7 output bands, spectral centroid / rolloff.

Its timing goals are much looser than ours (Home Assistant sensor updates, not a frame-accurate beat clock), and on tempo and phase
beatsense is further along (0.25 BPM grid with cubic interpolation and a PLL vs a 1 BPM grid; breakdown hold, groove, bar position).
Its own notes call 85-160 BPM the reliable range. Worth considering:

**Licensing.** The repo is MIT, which can be used in EUPL-1.2 code (keep the notice). Except `btrack.h`: it calls itself a clean
re-implementation of BTrack (Adam Stark), which is GPL-3.0, written "against the reference". Take nothing from that file; if we want the
algorithm, work from the papers (Ellis 2007, Stark et al. 2009).

**Taken** (2026-12-13; measurements in `design.md`)

1. **Spectral centroid ("brightness")**, frame byte 17, protocol v3. A colour input: the "looks good" side rather than more beat
   refinement. Rolloff mostly duplicates it and was left out. First test on the board (2026-12-16): the absolute value depends on the
   speakers (~199 from MacBook speakers, ~148 from studio monitors, same kind of music) and used only 123-188 of the range. So the byte
   became relative to its own ~3 min average (128 = average, 64 per octave, like `energy`); the absolute centroid stays in the debug
   CSV as `centroid_hz`.
2. **SuperFlux vibrato suppression** in the mid and high groups (`Config::fluxMaxFilterBins` = 1). Off-grid mid triggers fell 13-28% on
   six tracks, tempo unchanged.
3. **Hop timing on the firmware**: `hop_us_mean` / `hop_us_max` in the debug CSV. Read on the StampS3 (2026-12-16): ~1 ms per hop,
   8.9 ms for the tempo re-estimate every 22nd hop (budget 11.6 ms).

**Later**

- **Tempo hold on a groove collapse**, only if the lamp visibly drifts in breaks. Seen once live (2026-12-16): the kick stopped, a
  bassline kept the low band at ~50% (the breakdown bit needs < 40%), so no tempo hold and the lock dropped after ~6 s. The groove byte
  did go to 0 and the BPM held. The user is happy with how breaks look, so leave it alone.

- **Browser flashing** (ESP Web Tools, a manifest per board on GitHub Pages). Only relevant if beatsense becomes something other people
  build, but it makes "flash it" a one-click step.

**Probably not**

- *Adaptive spectral whitening* (each bin divided by its own decaying peak). With our log-domain flux this is close to a no-op: dividing
  by a slowly moving peak only subtracts a slowly moving offset from `ln(x)`, which the difference removes.
- *BTrack's dynamic-programming beat tracker.* A different approach to what our phase correlation + PLL already does (within +-6 ms on
  synthetic audio, holds through breakdowns). Only worth a look if real syncopated music shows phase problems.
- *Mass-fraction tempo confidence* (share of the smoothed score near the peak). Scale-free, but our comb-score confidence plus lock
  hysteresis works; no known problem to solve.
- *Quiet-room / music-level calibration stored in flash.* They need it because their thresholds are absolute. We moved to relative floors
  for the same reason (the groove floor, the onset output floors). Could return for line-in if one gate can't serve both inputs.
- *Rate limiter on the outputs, 7 bands, Home Assistant sensors.* Host-side easing is Lumifera's job; more bands cost frame bytes without a
  known consumer; Home Assistant is a different product direction (possible later as a side channel on the networked module).
