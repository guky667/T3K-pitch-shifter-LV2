# Copyright (c) 2026 guky667, Gemini & Claude
# Pitch-shifter engine ported from the TONE3000 plugin (https://github.com/tone-3000/tone3000-plugin):
# Copyright (c) 2026 TONE3000. Used under the MIT License.
# SPDX-License-Identifier: MIT
# RICOCHET3K -- native mono TD-PSOLA pitch shifter LV2 plugin for MOD Dwarf.

RICOCHET3K_VERSION = 61d38eb638449647fb8395a35c5b8dab7e981ba7
RICOCHET3K_SITE = https://github.com/DISTRHO/DPF.git
RICOCHET3K_SITE_METHOD = git
RICOCHET3K_BUNDLES = ricochet3k.lv2

define RICOCHET3K_CPP
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__has_include) && __has_include(<lv2/core/lv2.h>)
#include <lv2/core/lv2.h>
#elif defined(__has_include) && __has_include(<lv2/lv2plug.in/ns/lv2core/lv2.h>)
#include <lv2/lv2plug.in/ns/lv2core/lv2.h>
#else
extern "C" {
typedef void* LV2_Handle;
typedef struct LV2_Feature { const char* URI; void* data; } LV2_Feature;
typedef struct LV2_Descriptor {
  const char* URI;
  LV2_Handle (*instantiate)(const struct LV2_Descriptor*, double, const char*, const LV2_Feature* const*);
  void (*connect_port)(LV2_Handle, uint32_t, void*);
  void (*activate)(LV2_Handle);
  void (*run)(LV2_Handle, uint32_t);
  void (*deactivate)(LV2_Handle);
  void (*cleanup)(LV2_Handle);
  const void* (*extension_data)(const char*);
} LV2_Descriptor;
}
#endif
#ifndef LV2_SYMBOL_EXPORT
#define LV2_SYMBOL_EXPORT __attribute__((visibility("default")))
#endif

namespace {
constexpr const char* kUri = "urn:guky667:ricochet3k";
constexpr double kPi = 3.14159265358979323846, kLn2Over12 = 0.05776226504666210912;
constexpr double kMinDelayMs = 2.0, kBlendSec = 0.015;
constexpr double kFadeMs = 30.0, kFadeMaxMs = 120.0, kFadeMinMs = 6.0, kOnsetFadeMs = 2.0;
constexpr double kFadeNccHi = 0.95, kFadeNccLo = 0.6, kMaxCorrMs = 25.0, kOnsetSpanMs = 4.0;
constexpr double kRefractoryMs = 40.0, kDetHpfHz = 600.0, kDetSmoothMs = 2.0;
constexpr double kOnsetMin = 7.94, kOnsetMax = 3.98, kCoarseRate = 12000.0;
constexpr double kSearchLeadMs = 4.0, kSearchLeadLongMs = 16.0;
constexpr double kUpshiftShare = 0.5, kSearchKeep = 0.1, kSearchKeepSamples = 20.0;
constexpr float kToneMinHz = 1000.0f, kToneMaxHz = 20000.0f, kToneOffHz = 19950.0f;
constexpr int kMaxSt = 24, kHistCells = 50, kHistSkip = 5, kSubBlock = 16, kDefWin = 2;
constexpr std::array<int, 11> kWinMs = {{20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60}};

template <typename T> inline T clampV(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
enum class Glide { None = 0, Up = 1, Down = -1 };

struct Smoother {
  float cur = 0, tgt = 0, step = 0; int left = 0, steps = 1;
  void reset(double sr, double sec) { steps = std::max(1, int(std::lround(sr * sec))); cur = tgt; left = 0; }
  void setNow(float v) { cur = tgt = v; left = 0; }
  void set(float v) { if (v == tgt) return; tgt = v; left = steps; step = (tgt - cur) / float(steps); }
  float next() { if (left <= 0) return tgt; cur += step; if (--left == 0) cur = tgt; return cur; }
  bool active() const { return left > 0; }
};

struct LR4 {
  enum class Type { LP, HP, AP };
  struct Bq {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    float run(float x) {
      float y = b0 * x + z1;
      z1 = b1 * x - a1 * y + z2 + 1e-18f;
      z2 = b2 * x - a2 * y;
      return y;
    }
    void reset() { z1 = z2 = 0; }
  };
  Type type = Type::LP; double sr = 48000; float hz = 1000; Bq s1, s2;
  void prepare(double r, Type t) { sr = r; type = t; reset(); set(hz); }
  void reset() { s1.reset(); s2.reset(); }
  void set(float f) {
    hz = f;
    double w = 2.0 * kPi * f / sr, c = std::cos(w), a = std::sin(w) / std::sqrt(2.0), a0 = 1.0 + a;
    double b0 = type == Type::LP ? (1 - c) * 0.5 : type == Type::HP ? (1 + c) * 0.5 : 1 - a;
    double b1 = type == Type::LP ? (1 - c) : type == Type::HP ? -(1 + c) : -2 * c;
    double b2 = type == Type::AP ? 1 + a : b0;
    s1.b0 = s2.b0 = float(b0 / a0); s1.b1 = s2.b1 = float(b1 / a0); s1.b2 = s2.b2 = float(b2 / a0);
    s1.a1 = s2.a1 = float((-2 * c) / a0); s1.a2 = s2.a2 = float((1 - a) / a0);
  }
  float run(float x) { return type == Type::AP ? s1.run(x) : s2.run(s1.run(x)); }
};

struct Ring {
  std::vector<float> buf; uint32_t mask = 0;
  void init(int m) { int n = 1; while (n < m) n <<= 1; buf.assign(size_t(n), 0); mask = uint32_t(n - 1); }
  void clear() { std::fill(buf.begin(), buf.end(), 0.0f); }
  void write(int64_t i, float x) { buf[uint32_t(i) & mask] = x; }
  float at(int64_t i) const { return buf[uint32_t(i) & mask]; }
};

struct MirroredRing {
  std::vector<float> buf; uint32_t mask = 0; int sz = 0;
  void init(int m) { sz = 1; while (sz < m) sz <<= 1; buf.assign(size_t(sz) * 2, 0); mask = uint32_t(sz - 1); }
  void clear() { std::fill(buf.begin(), buf.end(), 0.0f); }
  void write(int64_t i, float x) { uint32_t k = uint32_t(i) & mask; buf[k] = buf[k + uint32_t(sz)] = x; }
  float at(int64_t i) const { return buf[uint32_t(i) & mask]; }
  float read(double pos) const {
    int64_t i = int64_t(std::floor(pos)); float t = float(pos - double(i));
    float xm1 = at(i - 1), x0 = at(i), x1 = at(i + 1), x2 = at(i + 2);
    float c = 0.5f * (x1 - xm1), v = x0 - x1, w = c + v, a = w + v + 0.5f * (x2 - x0), b = w + a;
    return ((a * t - b) * t + c) * t + x0;
  }
  const float* winEnd(int64_t i, int n) const { return buf.data() + (int(uint32_t(i) & mask) + sz - n); }
};

// Cross-correlation only. The candidate window's energy comes from WinEnergy below,
// which slides along with the search instead of being recomputed for every candidate.
static inline double dotXY(const float* __restrict__ x, const float* __restrict__ y, int len) {
  float xy[8] = {};
  int i = 0;
  for (; i + 8 <= len; i += 8)
    for (int k = 0; k < 8; ++k) xy[k] += x[i + k] * y[i + k];
  for (; i < len; ++i) xy[0] += x[i] * y[i];
  double sxy = 0.0;
  for (int k = 0; k < 8; ++k) sxy += xy[k];
  return sxy;
}

// Energy of the n samples ending before index i, updated in O(1) when the search moves
// one sample (decimated: one coarse step) forward or back, recomputed exactly every
// kResync steps or after any jump. Accumulated in double.
struct WinEnergy {
  static constexpr int kResync = 64;
  int64_t idx = 0; double e = 0.0; int n = 0, steps = 0; bool valid = false;
  void invalidate() { valid = false; }
  double at(const MirroredRing& r, int64_t i, int len) {
    if (valid && len == n && steps < kResync && (i == idx + 1 || i == idx - 1)) {
      double in, out;
      if (i == idx + 1) { in = r.at(idx); out = r.at(idx - len); }
      else              { in = r.at(i - len); out = r.at(i); }
      e += in * in - out * out;
      if (e < 0.0) e = 0.0;
      ++steps;
    } else {
      const float* y = r.winEnd(i, len);
      double s = 0.0;
      for (int k = 0; k < len; ++k) s += double(y[k]) * y[k];
      e = s; n = len; steps = 0; valid = true;
    }
    idx = i;
    return e;
  }
};

struct PitchShift {
  struct Params {
    float st = 0, rise = 150, fall = 150, tone = 0, mix = 1, curve = 0;
    bool step = true, glideMode = false; Glide glide = Glide::None; int win = kDefWin;
  };
  struct Search {
    static constexpr int kTop = 3;
    static constexpr int kMaxRefine = kTop * 31;
    bool active = false, ready = false, refining = false;
    int lo = 0, hi = 0, next = 0, lead = 0, nTop = kTop;
    int rateNum = 1, rateDen = 1, accNum = 0, credit = 0, maxCredit = 16;
    int refineD[kMaxRefine] = {};
    int nRefine = 0, nextRefine = 0, bestD = 0;
    double bestS = -1e9, bestN = 0, ratio0 = 1.0;
    double topS[kTop] = {-1e9, -1e9, -1e9};
    int topD[kTop] = {0, 0, 0};
    int64_t now0 = 0, a0 = 0, jump = 0;
  };

  double sr = 48000, ratio = 1, rA = 0, rB = 0, fadeNcc = 1;
  double fadeC = 1, fadeS = 0, fadeDC = 1, fadeDS = 0;
  float fadeNccF = 1.0f; bool normFade = false;
  int fadeLeft = 0;
  Params p; float curSt = 0, envSt = 0, gF = 0; int gSign = 1, gDir = 0; double gTau = 0.0;
  bool gliding = false, enabled = false, running = false, fading = false, toneWasOff = true;
  Smoother wetSm, mixSm, toneSm;
  MirroredRing ring, ringDec; Ring dryRing;
  int64_t written = 0, decWritten = 0, lastOnset = 0;
  float decAcc = 0, invCoarse = 1;
  int decPhase = 0;
  int dMin = 0, dMax = 0, corrLen = 0, corrLenDec = 0;
  int fLen = 0, fMax = 0, fMin = 0, fLo = 0, fHi = 0;
  int oFade = 0, oSpan = 0, refrac = 0, cellLen = 1, coarse = 1;
  int sLead = 1, sLeadLong = 1, leadNow = 1;
  Search sc; std::vector<float> ref, refDec;
  double refXX = 0, refDecXX = 0;
  WinEnergy enFine, enDec;
  double hpA = 0, hpZ1 = 0, hpZ2 = 0, smA = 0, eHf = 0, minAcc = 1e9, maxAcc = 0;
  double cachedMin = 1e9, cachedMax = 0;
  int cellPos = 0, cellIdx = 0; bool cachedDirty = true;
  std::array<float, kHistCells> minH{}, maxH{};
  LR4 wetLP, dryHP, dryAP;

  int winSamp(int i) const { return int(sr * kWinMs[size_t(i)] * 0.001); }
  int minDel() const { return int(sr * kMinDelayMs * 0.001); }

  void prepare(double r) {
    sr = r;
    fLen = std::max(8, int(sr * kFadeMs * 0.001));
    fMax = std::max(fLen, int(sr * kFadeMaxMs * 0.001));
    fMin = std::max(8, int(sr * kFadeMinMs * 0.001));
    oFade = std::max(8, int(sr * kOnsetFadeMs * 0.001));
    oSpan = int(sr * kOnsetSpanMs * 0.001);
    refrac = int(sr * kRefractoryMs * 0.001);
    sLead = std::max(1, int(sr * kSearchLeadMs * 0.001));
    sLeadLong = std::max(sLead, int(sr * kSearchLeadLongMs * 0.001));
    cellLen = std::max(1, int(sr * 0.001));
    coarse = std::min(16, std::max(1, int(std::lround(sr / kCoarseRate))));
    invCoarse = 1.0f / float(coarse);
    hpA = std::exp(-2.0 * kPi * kDetHpfHz / sr);
    smA = std::exp(-1.0 / (sr * kDetSmoothMs * 0.001));

    int maxCorr = int(sr * kMaxCorrMs * 0.001);
    int reach = winSamp(int(kWinMs.size()) - 1) + maxCorr + fMax + 2 * sLead + 3 * (sLeadLong + 4) + 64;
    ring.init(reach);
    ringDec.init(reach / coarse + 8);
    ref.assign(size_t(maxCorr), 0);
    refDec.assign(size_t(maxCorr / coarse + 1), 0);
    dryRing.init(minDel() + 8);
    wetLP.prepare(sr, LR4::Type::LP); dryHP.prepare(sr, LR4::Type::HP); dryAP.prepare(sr, LR4::Type::AP);
    toneSm.reset(sr, kBlendSec); toneWasOff = true; setTone(p.tone);
    wetSm.reset(sr, kBlendSec); mixSm.reset(sr, kBlendSec); mixSm.setNow(clampV(p.mix, 0.0f, 1.0f));
    applyWin(); hardReset();
  }

  void applyWin() {
    dMin = minDel(); dMax = winSamp(p.win);
    corrLen = std::min(dMax, int(sr * kMaxCorrMs * 0.001));
    corrLenDec = corrLen / coarse;
    updateFade();
  }

  void updateFade() {
    double d = std::abs(1.0 - ratio), hi = fMax, lead = sLead; int fl = fMin;
    if (ratio > 1.0) {
      hi = std::max<double>(fMin, std::min(hi, double(dMax - dMin) / (6.0 * d)));
      double cost = d * (2.0 * hi + lead + 4.0) + 6.0, bud = dMax * (1.0 - kUpshiftShare);
      if (cost > bud) { double k = bud / cost; hi *= k; lead *= k; fl = 8; }
    }
    fHi = std::max(fl, int(hi)); fLo = std::min(fLen, fHi); leadNow = std::max(1, int(lead));
  }

  void setTone(float hz) {
    bool on = hz > 0.0f;
    if (on) {
      float c = clampV(hz, kToneMinHz, kToneMaxHz);
      wetLP.set(c); dryHP.set(c); dryAP.set(c);
      if (toneWasOff && !toneSm.active() && toneSm.cur <= 0.0f) {
        wetLP.reset(); dryHP.reset(); dryAP.reset(); dryRing.clear();
      }
      toneWasOff = false;
    } else {
      toneWasOff = true;
    }
    toneSm.set(on ? 1.0f : 0.0f);
  }

  void setParams(const Params& np) {
    int w = clampV(np.win, 0, int(kWinMs.size()) - 1);
    if (w != p.win) { p.win = w; applyWin(); sc = Search{}; }
    p.st = clampV(np.st, -float(kMaxSt), float(kMaxSt));
    p.step = np.step; p.glideMode = np.glideMode; p.glide = np.glide;
    p.rise = std::max(0.0f, np.rise); p.fall = std::max(0.0f, np.fall);
    p.curve = clampV(np.curve, -1.0f, 1.0f);
    if (np.tone != p.tone) { p.tone = np.tone; setTone(p.tone); }
    if (np.mix != p.mix) { p.mix = np.mix; mixSm.set(clampV(p.mix, 0.0f, 1.0f)); }
  }

  void hardReset() {
    ring.clear(); ringDec.clear(); dryRing.clear(); wetLP.reset(); dryHP.reset(); dryAP.reset();
    written = 0; decWritten = 0; decAcc = 0; decPhase = 0;
    curSt = 0; envSt = 0; gF = 0; gSign = 1; gDir = 0; gTau = 0.0; ratio = 1; gliding = enabled = running = fading = false; fadeLeft = 0;
    wetSm.setNow(0); rA = rB = double(written - dMin); sc = Search{};
    hpZ1 = hpZ2 = eHf = 0; minH.fill(1e9f); maxH.fill(0); minAcc = 1e9; maxAcc = 0;
    cellPos = 0; cellIdx = 0; cachedMin = 1e9; cachedMax = 0; cachedDirty = true;
    lastOnset = -(1 << 30);
  }

  void wakeReset(bool up) {
    rA = rB = double(written - (up ? dMax : dMin)); fading = false; fadeLeft = 0; sc = Search{};
    wetLP.reset(); dryAP.reset(); lastOnset = written;
  }

  void setEnabled(bool on) {
    if (on == enabled) return;
    enabled = on;
    if (!on) wetSm.set(0);
    else if (running) wetSm.set(1);
    else {
      float activeSt = p.step ? std::round(p.st) : p.st;
      bool up = !p.glideMode ? (activeSt > 0.0f) : (p.glide == Glide::Up);
      wakeReset(up); running = true; wetSm.set(1);
    }
  }

  void applySt(float st) {
    if (st == curSt) return;
    curSt = st;
    double nr = std::pow(2.0, double(st) / 12.0);
    auto dir = [](double x) { return x > 1 ? 1 : x < 1 ? -1 : 0; };
    if (sc.active || sc.ready) {
      bool cancel = (dir(nr) != dir(ratio)) || (std::abs(nr - ratio) > kSearchKeep) ||
                    (std::abs(nr - sc.ratio0) * double(sc.lead + 4) > kSearchKeepSamples);
      if (cancel) sc = Search{};
    }
    ratio = nr; updateFade();
  }

  // Glide curve. c in [-1,1]: 0 = linear (constant st/ms); c > 0 = fast start,
  // soft landing; c < 0 = slow start, snappy finish. k = 1..4 is the exponent.
  static constexpr float kGZero = 1e-4f;
  static float curveK(float c) { return 1.0f + 3.0f * std::min(1.0f, std::abs(c)); }
  static float curveFwd(float t, float c) {
    t = clampV(t, 0.0f, 1.0f);
    if (c > 0.0f) return 1.0f - std::pow(1.0f - t, curveK(c));
    if (c < 0.0f) return std::pow(t, curveK(c));
    return t;
  }
  static float curveInv(float f, float c) {
    f = clampV(f, 0.0f, 1.0f);
    if (c > 0.0f) return 1.0f - std::pow(1.0f - f, 1.0f / curveK(c));
    if (c < 0.0f) return std::pow(f, 1.0f / curveK(c));
    return f;
  }
  // Glide fraction target: 1 while a glide button is held, else 0. A direct
  // Up<->Down switch first returns through 0 so the pitch never jumps.
  float glideTarget() const {
    if (p.glide == Glide::None) return 0.0f;
    int want = p.glide == Glide::Down ? -1 : 1;
    return (gF > kGZero && gSign != want) ? 0.0f : 1.0f;
  }

  void updateEnv(int n) {
    float activeSt = p.step ? std::round(p.st) : p.st;
    if (!p.glideMode) {
      gliding = false;
      gF = 1.0f; gSign = activeSt < 0.0f ? -1 : 1; gDir = 0;
      envSt = activeSt;
      applySt(activeSt);
      return;
    }
    float mag = std::abs(activeSt);
    if (p.glide != Glide::None && gF <= kGZero) gSign = (p.glide == Glide::Down) ? -1 : 1;
    float tgt = glideTarget();
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (gF == tgt) {
      gliding = false; gDir = 0;
    } else if (tMs <= 0.0f || mag <= 0.0f) {
      gliding = false; gF = tgt; gDir = 0;
    } else {
      // Progress is tracked as linear time (gTau, double) so the glide can never stall
      // short of its target; it is only re-derived from the position when direction changes.
      int dir = tgt > gF ? 1 : -1;
      if (dir != gDir) { gDir = dir; gTau = double(dir > 0 ? curveInv(gF, p.curve) : curveInv(1.0f - gF, p.curve)); }
      gTau += double(n) * 1000.0 / (sr * double(tMs));
      if (gTau >= 1.0) { gliding = false; gF = tgt; gDir = 0; }
      else { gliding = true; float f = curveFwd(float(gTau), p.curve); gF = dir > 0 ? f : 1.0f - f; }
    }
    envSt = float(gSign) * mag * gF;
    applySt(p.step ? std::round(envSt) : envSt);
  }

  int maxLeadNow() const {
    if (!gliding) return sLeadLong;
    float activeSt = p.step ? std::round(p.st) : p.st;
    float mag = std::abs(activeSt);
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (tMs <= 0.0f || mag <= 0.0f) return leadNow;
    double stPerSamp = (double(mag) / (double(tMs) * 0.001)) / sr * double(curveK(p.curve));  // peak speed of the curve
    double dRatioPerSamp = ratio * kLn2Over12 * stPerSamp;
    if (dRatioPerSamp <= 1e-12) return sLeadLong;
    int safeLead = int(std::sqrt(kSearchKeepSamples / dRatioPerSamp));
    return clampV(safeLead, leadNow, sLeadLong);
  }

  int lowGuard() const { return std::max(dMin, int(std::max(0.0, ratio - 1.0) * fHi) + 4); }
  int fadeFor(double ncc, double room) const {
    double t = clampV((kFadeNccHi - ncc) / (kFadeNccHi - kFadeNccLo), 0.0, 1.0);
    return std::max(8, int(std::min(fLo + t * (fHi - fLo), room)));
  }

  inline void writeSample(int64_t now, float x) {
    ring.write(now, x);
    if (coarse > 1) {
      decAcc += x;
      if (++decPhase == coarse) {
        ringDec.write(decWritten++, decAcc * invCoarse);
        decAcc = 0.0f;
        decPhase = 0;
      }
    }
  }

  double nccAt(int64_t b) {
    double yy = enFine.at(ring, b, corrLen);
    return dotXY(ref.data(), ring.winEnd(b, corrLen), corrLen) / (std::sqrt(refXX * yy) + 1e-9);
  }
  double nccDecAt(int64_t b) {
    int64_t i = b / coarse;
    double yy = enDec.at(ringDec, i, corrLenDec);
    return dotXY(refDec.data(), ringDec.winEnd(i, corrLenDec), corrLenDec) / (std::sqrt(refDecXX * yy) + 1e-9);
  }
  bool available(int d) const { return sc.now0 - d <= written; }

  void beginSearch(int lo, int hi, int lead) {
    sc.active = true; sc.ready = false; sc.refining = false;
    enFine.invalidate(); enDec.invalidate();
    sc.now0 = written - 1; sc.a0 = int64_t(std::floor(rA));
    sc.lo = lo; sc.hi = std::max(lo, hi); sc.lead = lead; sc.ratio0 = ratio;
    sc.next = sc.hi;
    if (coarse > 1) {
      // Largest d <= hi such that (now0 - d) is an exact multiple of coarse
      int64_t r = ((sc.now0 - sc.hi) % coarse + coarse) % coarse;
      int k = (r == 0) ? 0 : (coarse - int(r));
      sc.next = sc.hi - k;
    }
    sc.bestS = -1e9; sc.bestD = sc.lo; sc.bestN = 0.0;
    for (int k = 0; k < Search::kTop; ++k) { sc.topS[k] = -1e9; sc.topD[k] = sc.lo; }

    const float* x = ring.winEnd(sc.a0, corrLen);
    std::copy(x, x + corrLen, ref.begin());
    refXX = 0.0;
    for (int i = 0; i < corrLen; ++i) refXX += double(x[i]) * x[i];
    if (coarse > 1) {
      int off = corrLen - corrLenDec * coarse;
      refDecXX = 0.0;
      for (int j = 0; j < corrLenDec; ++j) {
        float acc = 0.0f;
        for (int k = 0; k < coarse; ++k) acc += x[off + j * coarse + k];
        float v = acc * invCoarse;
        refDec[size_t(j)] = v;
        refDecXX += double(v) * v;
      }
    }

    sc.nTop = (lead > 0 && !gliding) ? Search::kTop : 1;
    sc.nRefine = sc.nextRefine = 0;
    int cand = (sc.next >= sc.lo) ? ((sc.next - sc.lo) / coarse + 1) : 0;
    int refineUnits = (coarse > 1) ? sc.nTop * (2 * coarse - 1) * coarse : 0;
    int totalUnits = std::max(1, cand + refineUnits);
    sc.rateNum = totalUnits;
    sc.rateDen = lead > 0 ? lead : 1;
    sc.accNum = 0;
    sc.credit = 0;
    int perSamp = (totalUnits + sc.rateDen - 1) / sc.rateDen;
    sc.maxCredit = std::max(4 * coarse, 4 * perSamp);
  }

  void consider(int d, bool isCoarse) {
    double jump = std::max(1.0, std::abs(double(sc.now0 - sc.a0) - double(d)));
    double ncc = isCoarse ? nccDecAt(sc.now0 - d) : nccAt(sc.now0 - d);
    double s = -(1.0 - ncc) / jump;
    if (isCoarse) {
      for (int k = 0; k < Search::kTop; ++k) {
        if (s > sc.topS[k]) {
          for (int m = Search::kTop - 1; m > k; --m) { sc.topS[m] = sc.topS[m - 1]; sc.topD[m] = sc.topD[m - 1]; }
          sc.topS[k] = s; sc.topD[k] = d;
          break;
        }
      }
    }
    if (s > sc.bestS) { sc.bestS = s; sc.bestD = d; sc.bestN = ncc; }
  }

  void buildRefineList(int maxTops) {
    sc.refining = true;
    sc.nRefine = sc.nextRefine = 0;
    if (coarse <= 1) return;
    int tops = std::min(sc.nTop, maxTops);
    bool any = false;
    for (int k = 0; k < tops; ++k) {
      if (sc.topS[k] < -1e8) continue;
      any = true;
      int c = sc.topD[k];
      bool dup = false;
      for (int m = 0; m < k; ++m) dup = dup || (sc.topD[m] == c);
      if (dup) continue;
      for (int d = std::max(sc.lo, c - coarse + 1); d <= std::min(sc.hi, c + coarse - 1); ++d) {
        bool seen = false;
        for (int m = 0; m < sc.nRefine; ++m) seen = seen || (sc.refineD[m] == d);
        if (!seen && sc.nRefine < Search::kMaxRefine) sc.refineD[sc.nRefine++] = d;
      }
    }
    if (!any) {
      int mid = (sc.lo + sc.hi) / 2;
      for (int d = std::max(sc.lo, mid - coarse + 1); d <= std::min(sc.hi, mid + coarse - 1); ++d)
        if (sc.nRefine < Search::kMaxRefine) sc.refineD[sc.nRefine++] = d;
    }
    sc.bestS = -1e9;
  }

  void stepSearchSample() {
    if (sc.rateDen == 1) {
      sc.credit = sc.rateNum + sc.maxCredit;
    } else {
      sc.accNum += sc.rateNum;
      int add = 0;
      while (sc.accNum >= sc.rateDen) { sc.accNum -= sc.rateDen; ++add; }
      sc.credit = std::min(sc.credit + add, sc.maxCredit);
    }

    while (!sc.refining && sc.credit > 0 && sc.next >= sc.lo) {
      if (!available(sc.next)) return;
      consider(sc.next, coarse > 1);
      sc.next -= coarse;
      --sc.credit;
    }
    if (!sc.refining && sc.next < sc.lo) buildRefineList(sc.nTop);

    if (sc.refining) {
      while (sc.credit > 0 && sc.nextRefine < sc.nRefine) {
        if (!available(sc.refineD[sc.nextRefine])) return;
        consider(sc.refineD[sc.nextRefine++], false);
        sc.credit -= coarse;
      }
      if (sc.nextRefine >= sc.nRefine) {
        sc.jump = (sc.now0 - sc.bestD) - sc.a0;
        sc.active = false; sc.ready = true; sc.credit = 0;
      }
    }
  }

  void finishSearchBounded() {
    if (!sc.active) return;
    if (!sc.refining) {
      // Finish remaining coarse candidates with a bounded budget (<= 16 evals)
      if (sc.next >= sc.lo) {
        int rem = (sc.next - sc.lo) / coarse + 1;
        int mult = (rem > 16) ? ((rem + 15) / 16) : 1;
        int stride = mult * coarse;
        while (sc.next >= sc.lo && available(sc.next)) {
          consider(sc.next, coarse > 1);
          sc.next -= stride;
        }
      }
      buildRefineList(1);
    }
    int lim = std::min(sc.nRefine, sc.nextRefine + 2 * coarse);
    while (sc.nextRefine < lim && available(sc.refineD[sc.nextRefine]))
      consider(sc.refineD[sc.nextRefine++], false);
    if (sc.bestS < -1e8) sc.bestD = sc.topD[0];
    sc.jump = (sc.now0 - sc.bestD) - sc.a0;
    sc.active = false; sc.ready = true; sc.credit = 0;
  }

  void startFade(int64_t jump, int len) {
    sc.ready = false;
    double dest = double(written - 1) - (rA + double(jump));
    if (dest < 2.0 || dest > double(ring.sz) - 8.0) return;
    rB = rA + double(jump); fading = true;
    fadeLeft = std::max(1, len);
    double step = kPi / double(fadeLeft);
    fadeC = 1.0; fadeS = 0.0;
    fadeDC = std::cos(step); fadeDS = std::sin(step);
    fadeNcc = clampV(sc.bestN, 0.0, 1.0); fadeNccF = float(fadeNcc); normFade = (fadeNcc < 0.999);
  }

  bool detectOnset(double x) {
    double hp = x - hpZ1 + hpA * hpZ2; hpZ1 = x; hpZ2 = hp;
    eHf = smA * eHf + (1.0 - smA) * hp * hp;
    if (cellPos == cellLen) {
      minH[size_t(cellIdx)] = float(minAcc);
      maxH[size_t(cellIdx)] = float(maxAcc);
      minAcc = 1e9; maxAcc = 0.0;
      if (++cellIdx >= kHistCells) cellIdx = 0;
      cellPos = 0;
      cachedDirty = true;
    }
    minAcc = std::min(minAcc, eHf);
    maxAcc = std::max(maxAcc, eHf);
    ++cellPos;
    if (cachedDirty) {
      cachedDirty = false;
      double rMin = 1e9, rMax = 0.0;
      for (int b = kHistSkip; b < kHistCells; ++b) {
        int c = cellIdx - b;
        if (c < 0) c += kHistCells;
        rMin = std::min(rMin, double(minH[size_t(c)]));
        rMax = std::max(rMax, double(maxH[size_t(c)]));
      }
      cachedMin = rMin; cachedMax = rMax;
    }
    return eHf > 1e-7 && eHf > cachedMin * kOnsetMin && eHf > cachedMax * kOnsetMax;
  }

  void subBlock(float* buf, int n) {
    float activeSt = p.step ? std::round(p.st) : p.st;
    float mag = std::abs(activeSt);
    bool want = !p.glideMode ? (mag > 1e-3f) : ((p.glide != Glide::None && mag > 1e-3f) || std::abs(envSt) > 1e-3f);
    setEnabled(want);
    if (!running) {
      bool hp = (p.tone > 0.0f) || toneSm.active();
      for (int i = 0; i < n; ++i) {
        int64_t now = written++; float dry = buf[i];
        writeSample(now, dry);
        if (hp) dryRing.write(now, dryHP.run(dry));
        detectOnset(dry);
      }
      return;
    }
    updateEnv(n);
    const double r = ratio, drift = std::abs(1.0 - r), ld = drift * (leadNow + 4);
    const int ldI = int(std::ceil(ld)), fd = int(std::ceil(drift * (r > 1 ? fHi : fMin)));
    const int guard = lowGuard();
    const int lLo = r > 1 ? std::min(guard + fd + ldI + 2, dMax) : dMin;
    const int lHi = r < 1 ? std::max(dMin, dMax - fd - ldI - 2) : dMax;
    const int longCap = maxLeadNow();
    const double longTrig = drift * (longCap + 4);
    const bool toneActive = (toneSm.tgt > 0.0f) || toneSm.active();

    auto earlyLead = [this, longCap](double samplesLeft) {
      int left = int(std::floor(samplesLeft)) - 4;
      return std::max(leadNow, std::min(longCap, left));
    };

    for (int i = 0; i < n; ++i) {
      int64_t now = written++; float dry = buf[i];
      writeSample(now, dry);
      double del = double(now) - rA;
      bool onset = detectOnset(dry);

      if (!fading) {
        if (!gliding && onset && now - lastOnset > refrac && del > lLo + oSpan) {
          lastOnset = now;
          beginSearch(lLo, std::min(lLo + oSpan, dMax), 0);
          stepSearchSample();
          startFade(sc.jump, oFade);
          minH.fill(float(eHf)); maxH.fill(float(eHf));
          minAcc = maxAcc = cachedMin = cachedMax = eHf;
          cachedDirty = false;
        } else if (r < 1.0) {
          if (!sc.active && !sc.ready && del >= dMax - longTrig) {
            int lead = earlyLead((double(dMax) - del) / drift);
            int shift = int(std::ceil(drift * (lead + 4)));
            int lo = lLo - shift;
            beginSearch(lo, std::max(lo, lHi - shift), lead);
          }
          if (sc.ready && del >= dMax) {
            double dest = del - double(sc.jump);
            double roomShort = (double(dMax) - dest - ld - 2.0) / drift;
            double roomLong = (double(dMax) - dest - longTrig - 2.0) / drift;
            double room = (roomLong >= double(fLo)) ? roomLong : roomShort;
            startFade(sc.jump, fadeFor(sc.bestN, room));
          }
        } else if (r > 1.0) {
          if (!sc.active && !sc.ready && del <= guard + longTrig) {
            int lead = earlyLead((del - double(guard)) / drift);
            int shift = int(std::ceil(drift * (lead + 4)));
            beginSearch(lLo + shift, lHi + shift, lead);
          }
          if (sc.active && del <= 6.0 + r) finishSearchBounded();
          if (sc.ready && del <= guard) startFade(sc.jump, fadeFor(sc.bestN, fHi));
        }
      }
      if (sc.active) stepSearchSample();

      float gA = 1.0f, gB = 0.0f;
      if (fading) {
        gB = float(0.5 - 0.5 * fadeC); gA = 1.0f - gB;
        if (normFade) {
          float invNm = 1.0f / std::sqrt(gA * gA + gB * gB + 2.0f * gA * gB * fadeNccF);
          gA *= invNm; gB *= invNm;
        }
        double nc = fadeC * fadeDC - fadeS * fadeDS;
        fadeS = fadeS * fadeDC + fadeC * fadeDS;
        fadeC = nc;
      }
      float pf = wetSm.next(), mx = mixSm.next();
      if (rA > double(now) - 2.0) rA = double(now) - 2.0;
      if (fading && rB > double(now) - 2.0) rB = double(now) - 2.0;

      float wet = ring.read(rA);
      if (fading) wet = wet * gA + gB * ring.read(rB);
      float dryRef = ring.at(now - dMin);
      float dryMix = dryRef;
      if (toneActive) {
        float tm = toneSm.next();
        dryRing.write(now, dryHP.run(dry));
        wet += tm * ((wetLP.run(wet) + dryRing.at(now - dMin)) - wet);
        dryMix = dryRef + tm * (dryAP.run(dryRef) - dryRef);
      }
      buf[i] = (1.0f - pf) * dry + pf * (dryMix + mx * (wet - dryMix));

      if (fading && --fadeLeft <= 0) { rA = rB; fading = false; }
      rA += r; rB += r;
    }
    if (!enabled && !wetSm.active()) running = false;
  }

  bool needSubBlock() const {
    if (!p.glideMode) return false;
    return gF != glideTarget();
  }

  void process(float* buf, int n) {
    if (sr <= 0 || !buf || n <= 0) return;
    if (!needSubBlock()) {
      subBlock(buf, n);
      return;
    }
    for (int off = 0; off < n; off += kSubBlock) subBlock(buf + off, std::min(kSubBlock, n - off));
  }
};

struct Inst {
  PitchShift sh; PitchShift::Params p;
  const float* in = nullptr; float* out = nullptr;
  const float *pitch = nullptr, *step = nullptr, *rise = nullptr, *fall = nullptr;
  const float *buf = nullptr, *tone = nullptr, *mix = nullptr, *up = nullptr, *down = nullptr;
  const float *glideMode = nullptr, *curve = nullptr;
};

LV2_Handle instantiate(const LV2_Descriptor*, double sr, const char*, const LV2_Feature* const*) {
  auto* s = new Inst(); s->sh.prepare(sr); return s;
}
void connectPort(LV2_Handle h, uint32_t port, void* d) {
  auto* s = static_cast<Inst*>(h);
  switch (port) {
    case 0: s->in = static_cast<const float*>(d); break;
    case 1: s->out = static_cast<float*>(d); break;
    case 2: s->pitch = static_cast<const float*>(d); break;
    case 3: s->tone = static_cast<const float*>(d); break;
    case 4: s->mix = static_cast<const float*>(d); break;
    case 5: s->buf = static_cast<const float*>(d); break;
    case 6: s->rise = static_cast<const float*>(d); break;
    case 7: s->curve = static_cast<const float*>(d); break;
    case 8: s->fall = static_cast<const float*>(d); break;
    case 9: s->step = static_cast<const float*>(d); break;
    case 10: s->glideMode = static_cast<const float*>(d); break;
    case 11: s->up = static_cast<const float*>(d); break;
    case 12: s->down = static_cast<const float*>(d); break;
    default: break;
  }
}
void activate(LV2_Handle h) { static_cast<Inst*>(h)->sh.hardReset(); }
void run(LV2_Handle h, uint32_t n) {
  auto* s = static_cast<Inst*>(h);
  if (!s->in || !s->out || n == 0) return;
  if (s->pitch)     s->p.st = std::floor(*s->pitch * 10.0f + 0.5f) * 0.1f;
  if (s->step)      s->p.step = (*s->step >= 0.5f);
  if (s->rise)      s->p.rise = *s->rise;
  if (s->fall)      s->p.fall = *s->fall;
  if (s->curve)     s->p.curve = clampV(std::floor(*s->curve * 0.2f + 0.5f) * 0.05f, -1.0f, 1.0f);
  if (s->buf)       s->p.win = int(std::lround(*s->buf));
  if (s->tone)      s->p.tone = (*s->tone >= kToneOffHz) ? 0.0f : std::floor(*s->tone * 0.01f + 0.5f) * 100.0f;
  if (s->mix)       s->p.mix = std::floor(*s->mix + 0.5f) * 0.01f;
  if (s->glideMode) s->p.glideMode = (*s->glideMode >= 0.5f);
  bool u = s->up && (*s->up >= 0.5f), d = s->down && (*s->down >= 0.5f);
  s->p.glide = (u && !d) ? Glide::Up : (d && !u) ? Glide::Down : Glide::None;
  s->sh.setParams(s->p);
  if (s->out != s->in) std::memcpy(s->out, s->in, size_t(n) * sizeof(float));
  s->sh.process(s->out, int(n));
}
void deactivate(LV2_Handle) {}
void cleanup(LV2_Handle h) { delete static_cast<Inst*>(h); }
const void* extData(const char*) { return nullptr; }
const LV2_Descriptor kDesc = { kUri, instantiate, connectPort, activate, run, deactivate, cleanup, extData };
}  // namespace

extern "C" {
LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t i) { return i == 0 ? &kDesc : nullptr; }
}
endef

define RICOCHET3K_MANIFEST_TTL
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix pset: <http://lv2plug.in/ns/ext/presets#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
<urn:guky667:ricochet3k>
  a lv2:Plugin , lv2:PitchPlugin ;
  lv2:binary <ricochet3k.so> ;
  rdfs:seeAlso <ricochet3k.ttl> , <modgui.ttl> .

<urn:guky667:ricochet3k#preset_octave_up>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Octave Up" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_octave_down>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Octave Down" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_fifth_up>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Fifth Up" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_whammy_octave>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Whammy Octave" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_dive_bomb>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Dive Bomb" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_step_climb>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Step Climb" ;
  rdfs:seeAlso <presets.ttl> .
endef

define RICOCHET3K_PRESETS_TTL
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix pset: <http://lv2plug.in/ns/ext/presets#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .

<urn:guky667:ricochet3k#preset_octave_up>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Octave Up" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 12.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "buffer" ; pset:value 2.0 ] .

<urn:guky667:ricochet3k#preset_octave_down>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Octave Down" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -12.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "buffer" ; pset:value 6.0 ] .

<urn:guky667:ricochet3k#preset_fifth_up>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Fifth Up" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 7.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "buffer" ; pset:value 2.0 ] .

<urn:guky667:ricochet3k#preset_whammy_octave>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Whammy Octave" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 12.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 300.0 ] , [ lv2:symbol "curve" ; pset:value 60.0 ] , [ lv2:symbol "fall" ; pset:value 250.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "buffer" ; pset:value 2.0 ] .

<urn:guky667:ricochet3k#preset_dive_bomb>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Dive Bomb" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -24.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 800.0 ] , [ lv2:symbol "curve" ; pset:value -100.0 ] , [ lv2:symbol "fall" ; pset:value 400.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "buffer" ; pset:value 6.0 ] .

<urn:guky667:ricochet3k#preset_step_climb>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "Step Climb" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 12.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "rise" ; pset:value 600.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 600.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "buffer" ; pset:value 2.0 ] .
endef

define RICOCHET3K_PLUGIN_TTL
@prefix doap: <http://usefulinc.com/ns/doap#> .
@prefix foaf: <http://xmlns.com/foaf/0.1/> .
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix mod: <http://moddevices.com/ns/mod#> .
@prefix pg: <http://lv2plug.in/ns/ext/port-groups#> .
@prefix pprops: <http://lv2plug.in/ns/ext/port-props#> .
@prefix rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
@prefix units: <http://lv2plug.in/ns/extensions/units#> .

<urn:guky667:ricochet3k>
  a lv2:Plugin , lv2:PitchPlugin ;
  doap:name "RicocheT3K" ;
  mod:brand "guky667" ;
  mod:label "RicocheT3K" ;
  doap:license <http://opensource.org/licenses/MIT> ;
  doap:maintainer [ foaf:name "guky667, Gemini & Claude" ; foaf:homepage <https://mod.audio> ] ;
  rdfs:comment "Low-latency mono TD-PSOLA pitch shifter with quantized STEP and momentary Glide modes." ;
  lv2:minorVersion 2 ; lv2:microVersion 28 ;
  lv2:optionalFeature lv2:hardRTCapable ;
  lv2:port [
    a lv2:InputPort , lv2:AudioPort ; lv2:index 0 ; lv2:symbol "in" ; lv2:name "Audio In"
  ] , [
    a lv2:OutputPort , lv2:AudioPort ; lv2:index 1 ; lv2:symbol "out" ; lv2:name "Audio Out"
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 2 ; lv2:symbol "pitch" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Pitch" ;
    lv2:default 0.0 ; lv2:minimum -24.0 ; lv2:maximum 24.0 ;
    pprops:rangeSteps 481 ;
    units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 3 ; lv2:symbol "tone" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Tone" ;
    lv2:default 4000.0 ; lv2:minimum 1000.0 ; lv2:maximum 20000.0 ;
    pprops:rangeSteps 191 ;
    units:unit [ a units:Unit ; rdfs:label "hertz" ; units:symbol "Hz" ; units:render "%.0f Hz" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 4 ; lv2:symbol "mix" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Mix" ;
    lv2:portProperty lv2:integer ; lv2:default 100 ; lv2:minimum 0 ; lv2:maximum 100 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 5 ; lv2:symbol "buffer" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Buffer" ;
    lv2:portProperty lv2:integer , lv2:enumeration ; lv2:default 2 ; lv2:minimum 0 ; lv2:maximum 10 ;
    lv2:scalePoint [ rdfs:label "20 ms" ; rdf:value 0 ] ;
    lv2:scalePoint [ rdfs:label "24 ms" ; rdf:value 1 ] ;
    lv2:scalePoint [ rdfs:label "28 ms" ; rdf:value 2 ] ;
    lv2:scalePoint [ rdfs:label "32 ms" ; rdf:value 3 ] ;
    lv2:scalePoint [ rdfs:label "36 ms" ; rdf:value 4 ] ;
    lv2:scalePoint [ rdfs:label "40 ms" ; rdf:value 5 ] ;
    lv2:scalePoint [ rdfs:label "44 ms" ; rdf:value 6 ] ;
    lv2:scalePoint [ rdfs:label "48 ms" ; rdf:value 7 ] ;
    lv2:scalePoint [ rdfs:label "52 ms" ; rdf:value 8 ] ;
    lv2:scalePoint [ rdfs:label "56 ms" ; rdf:value 9 ] ;
    lv2:scalePoint [ rdfs:label "60 ms" ; rdf:value 10 ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 6 ; lv2:symbol "rise" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Rise" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 7 ; lv2:symbol "curve" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Curve" ;
    lv2:default 0.0 ; lv2:minimum -100.0 ; lv2:maximum 100.0 ;
    pprops:rangeSteps 41 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 8 ; lv2:symbol "fall" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Fall" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 9 ; lv2:symbol "step" ; pg:group <urn:guky667:ricochet3k#g_switch> ; lv2:name "STEP" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 1 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 10 ; lv2:symbol "glide" ; pg:group <urn:guky667:ricochet3k#g_switch> ; lv2:name "Glide" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 11 ; lv2:symbol "glide_up" ; pg:group <urn:guky667:ricochet3k#g_switch> ; lv2:name "Glide Up" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 12 ; lv2:symbol "glide_down" ; pg:group <urn:guky667:ricochet3k#g_switch> ; lv2:name "Glide Down" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] .

<urn:guky667:ricochet3k#g_shift> a pg:InputGroup ; lv2:index 0 ; lv2:symbol "g_shift" ; lv2:name "Shift" .
<urn:guky667:ricochet3k#g_glide> a pg:InputGroup ; lv2:index 1 ; lv2:symbol "g_glide" ; lv2:name "Glide" .
<urn:guky667:ricochet3k#g_switch> a pg:InputGroup ; lv2:index 2 ; lv2:symbol "g_switch" ; lv2:name "Switches" .
endef

define RICOCHET3K_MODGUI_TTL
@prefix lv2:    <http://lv2plug.in/ns/lv2core#> .
@prefix modgui: <http://moddevices.com/ns/modgui#> .
<urn:guky667:ricochet3k>
  modgui:gui [
    modgui:resourcesDirectory <modgui> ;
    modgui:iconTemplate <modgui/icon-ricochet3k.html> ;
    modgui:stylesheet <modgui/stylesheet-ricochet3k.css> ;
    modgui:javascript <modgui/script-ricochet3k.js> ;
    modgui:screenshot <modgui/screenshot-ricochet3k.png> ;
    modgui:thumbnail <modgui/thumbnail-ricochet3k.png> ;
    modgui:documentation <modgui/manual.pdf> ;
    modgui:brand "guky667" ; modgui:label "RicocheT3K" ;
    modgui:port [ lv2:index 0 ; lv2:symbol "pitch" ; lv2:name "Pitch" ] ,
                [ lv2:index 1 ; lv2:symbol "tone" ; lv2:name "Tone" ] ,
                [ lv2:index 2 ; lv2:symbol "mix" ; lv2:name "Mix" ] ,
                [ lv2:index 3 ; lv2:symbol "buffer" ; lv2:name "Buffer" ] ,
                [ lv2:index 4 ; lv2:symbol "rise" ; lv2:name "Rise" ] ,
                [ lv2:index 5 ; lv2:symbol "curve" ; lv2:name "Curve" ] ,
                [ lv2:index 6 ; lv2:symbol "fall" ; lv2:name "Fall" ] ,
                [ lv2:index 7 ; lv2:symbol "step" ; lv2:name "STEP" ] ,
                [ lv2:index 8 ; lv2:symbol "glide" ; lv2:name "Glide" ] ,
                [ lv2:index 9 ; lv2:symbol "glide_up" ; lv2:name "Glide Up" ] ,
                [ lv2:index 10 ; lv2:symbol "glide_down" ; lv2:name "Glide Down" ] ;
  ] .
endef

define RICOCHET3K_MODGUI_HTML
<div class="mod-pedal r3k{{{cns}}}">
  <svg class="r3k-svg" viewBox="0 0 320 476" width="320" height="476" aria-hidden="true">
    <rect x="8" y="8" width="304" height="460" rx="6" fill="none" stroke="#cfb47e" stroke-opacity=".3"/>
  </svg>
  <div mod-role="drag-handle" class="mod-drag-handle"></div>
  <div class="r3k-ui">
    <div class="r3k-hd"><b>RicocheT3K</b><span>guky667</span></div>
    <div class="r3k-row r3k-r1"><div class="r3k-c"><span>PITCH</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i r-pitch-val="1"></i></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
    <div class="r3k-row r3k-r2"><div class="r3k-c"><span>RISE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="rise"></div><i mod-role="input-control-value" mod-port-symbol="rise"></i></div><div class="r3k-c"><span>CURVE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="curve"></div><i mod-role="input-control-value" mod-port-symbol="curve"></i></div><div class="r3k-c"><span>FALL</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="fall"></div><i mod-role="input-control-value" mod-port-symbol="fall"></i></div></div>
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-on gl">GLIDE</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off gl">ACTIVE</span></div><div class="r3k-c r3k-f"><div class="r3k-led l-up" r-led="glide_up"></div><div class="r3k-fs" r-mom="glide_up"></div><span>&#9650; UP</span></div><div class="r3k-c r3k-f"><div class="r3k-led l-dn" r-led="glide_down"></div><div class="r3k-fs" r-mom="glide_down"></div><span>&#9660; DOWN</span></div></div>
  </div>
  <div class="r3k-scr" r-scope="1">
    <div class="r3k-sh"><span>GLIDE CURVE</span><i r-scope-txt="1"></i></div>
    <svg viewBox="0 0 276 66" width="276" height="66">
      <line x1="4" y1="6" x2="272" y2="6" stroke="#ffffff" stroke-opacity=".08"/>
      <line x1="4" y1="60" x2="272" y2="60" stroke="#ffffff" stroke-opacity=".14"/>
      <line r-rel="1" x1="0" y1="4" x2="0" y2="62" stroke="#c8ced8" stroke-opacity=".35" stroke-dasharray="2 3"/>
      <polyline r-lin="1" points="" fill="none" stroke="#7b8390" stroke-width="1" stroke-dasharray="3 3"/>
      <polyline r-rise="1" points="" fill="none" stroke="#f3cf82" stroke-width="2" stroke-linejoin="round"/>
      <polyline r-fall="1" points="" fill="none" stroke="#8ad4f5" stroke-width="2" stroke-linejoin="round"/>
    </svg>
  </div>
  <div class="mod-pedal-input">{{#effect.ports.audio.input}}<div class="mod-input mod-input-disconnected" title="{{name}}" mod-role="input-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-input-image"></div></div>{{/effect.ports.audio.input}}</div>
  <div class="mod-pedal-output">{{#effect.ports.audio.output}}<div class="mod-output mod-output-disconnected" title="{{name}}" mod-role="output-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-output-image"></div></div>{{/effect.ports.audio.output}}</div>
</div>
endef

define RICOCHET3K_MODGUI_CSS
.mod-pedal-settings:has([mod-port-symbol="glide_up"]):has([mod-port-symbol="glide_down"]):has([mod-port-symbol="curve"]):has([mod-port-symbol="buffer"]){--group-0-color:#ff6666;--group-1-color:#ffff66;--group-2-color:#b4b9c1}
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:476px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:195px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:380px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
.mod-pedal.r3k{{{cns}}} .r3k-hd{display:flex;justify-content:space-between;align-items:baseline;padding:0 4px;margin-bottom:10px}
.mod-pedal.r3k{{{cns}}} .r3k-hd b{font-size:15px;letter-spacing:2px;color:#dcc08c}
.mod-pedal.r3k{{{cns}}} .r3k-hd span{font-size:9px;letter-spacing:1.4px;color:rgba(200,206,216,.65);text-transform:uppercase}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding-bottom:10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r3>.r3k-f{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r3>.r3k-f{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin-top:16px;align-items:flex-end}
.mod-pedal.r3k{{{cns}}} .r3k-c{width:72px;display:flex;flex-direction:column;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-c span{font-size:9px;font-weight:700;letter-spacing:1px;color:#ff6666;margin-bottom:2px;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-c i{font-style:normal;font-size:9px;line-height:13px;color:rgba(212,216,224,.75);min-height:13px;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-k{width:60px;height:60px;background:url(/resources/ricochet3k-knob.png{{{ns}}}) no-repeat;background-size:auto 60px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-sw{padding-bottom:4px}
.mod-pedal.r3k{{{cns}}} .r3k-sw span{margin:0;line-height:12px;transition:color .1s}
.mod-pedal.r3k{{{cns}}} .r3k-rk{position:relative;width:30px;height:48px;margin:3px 0;border-radius:4px;background:#0c0d10;box-shadow:inset 0 0 0 2px #3a3d44,0 1px 2px rgba(0,0,0,.7);cursor:pointer;pointer-events:auto;overflow:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-rk-top,.mod-pedal.r3k{{{cns}}} .r3k-rk-bot{position:absolute;left:4px;width:22px;height:20px;pointer-events:none;transition:background .1s,box-shadow .1s}
.mod-pedal.r3k{{{cns}}} .r3k-rk-top{top:4px;border-radius:2px 2px 0 0}
.mod-pedal.r3k{{{cns}}} .r3k-rk-bot{bottom:4px;border-radius:0 0 2px 2px}
.mod-pedal.r3k{{{cns}}} .r3k-rk.on .r3k-rk-bot,.mod-pedal.r3k{{{cns}}} .r3k-rk:not(.on) .r3k-rk-top{background:linear-gradient(#1b1d22,#2a2d33);box-shadow:inset 0 2px 3px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-rk:not(.on) .r3k-rk-bot{background:linear-gradient(#6d727c,#3d4048);box-shadow:inset 0 -2px 0 rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-rk.on .r3k-rk-top{background:linear-gradient(#3d4048,#6d727c);box-shadow:inset 0 2px 0 rgba(0,0,0,.45),inset 0 -1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw span{color:rgba(160,170,184,.32);text-shadow:none}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-on .t-on.st,.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.st,.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.gl{color:#ff6666;text-shadow:0 0 6px rgba(255,102,102,.65)}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-on .t-on.gl{color:#ffff66;text-shadow:0 0 6px rgba(255,255,102,.6)}
.mod-pedal.r3k{{{cns}}} .r3k-f span{margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-r2 .r3k-c span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c span{color:#a9afb9}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-f span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-led{width:10px;height:10px;border-radius:50%;margin-bottom:4px;background:#26282e;border:1px solid rgba(200,204,212,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-led.l-dn.on{background:#ffff66;border-color:#ffffb0;box-shadow:0 0 8px #ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-led.l-up.on{background:#ffff66;border-color:#ffffb0;box-shadow:0 0 8px #ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-fs{width:56px;height:56px;background:url(/resources/ricochet3k-fs.png{{{ns}}}) 0 0 no-repeat;background-size:56px 112px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-fs:active,.mod-pedal.r3k{{{cns}}} .r3k-fs.on{background-position:0 -56px}
.mod-pedal.r3k{{{cns}}} .r3k-scr{position:absolute;left:16px;bottom:18px;width:288px;height:88px;padding:5px 6px 0;border-radius:6px;background:#0b0c0f;border:1px solid rgba(207,180,126,.28);box-shadow:inset 0 1px 6px rgba(0,0,0,.8);z-index:2;pointer-events:none}
.mod-pedal.r3k{{{cns}}} .r3k-sh{display:flex;justify-content:space-between;font-size:9px;font-weight:700;letter-spacing:1px;line-height:11px;color:#d8be8a;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-sh i{font-style:normal;color:rgba(212,216,224,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-scr svg{display:block;margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-scr.dim svg{opacity:.35}
endef

define RICOCHET3K_MODGUI_JS
function (event, funcs) {
  var root = event && event.icon ? (event.icon[0] || event.icon) : null;
  if (!root) return;
  var state = root.__r3k || (root.__r3k = {
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0 },
    lt: 0,
    held: null,
    bound: false,
    setPort: null
  });
  if (funcs && typeof funcs.set_port_value === 'function') {
    state.setPort = funcs.set_port_value;
  }
  var st = state.st;
  var cv = state.cv || (state.cv = { pitch: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

  function setClass(el, cls, on) {
    if (!el) return;
    if (on) el.classList.add(cls);
    else el.classList.remove(cls);
  }

  function sync() {
    var togStep = root.querySelector('[mod-port-symbol="step"]');
    var togGlide = root.querySelector('[mod-port-symbol="glide"]');
    setClass(togStep, 'on', !!st.step);
    setClass(togStep, 'off', !st.step);
    setClass(togGlide, 'on', !!st.glide);
    setClass(togGlide, 'off', !st.glide);
    setClass(root.querySelector('.r3k-ui'), 'r3k-gl-off', !st.glide);
    [togStep, togGlide].forEach(function (t) {
      if (!t || !t.parentNode) return;
      setClass(t.parentNode, 'is-on', t.classList.contains('on'));
      setClass(t.parentNode, 'is-off', !t.classList.contains('on'));
    });
    ['glide_up', 'glide_down'].forEach(function (s) {
      var a = !!st[s];
      setClass(root.querySelector('[r-mom="' + s + '"]'), 'on', a);
      setClass(root.querySelector('[r-led="' + s + '"]'), 'on', a && !!st.glide);
    });
  }

  function applyPort(sym, val) {
    if (!st.hasOwnProperty(sym)) return;
    var num = Number(val);
    if (!isNaN(num)) st[sym] = num >= 0.5 ? 1 : 0;
  }

  // Glide-curve window: same shape maths as the DSP (k = 1..4). Redrawn only when
  // a control it depends on changes, at most once per animation frame.
  function applyCv(sym, val) {
    if (!cv.hasOwnProperty(sym)) return false;
    var n = Number(val);
    if (isNaN(n)) return false;
    cv[sym] = n;
    return true;
  }
  function crvK(c) { return 1 + 3 * Math.min(1, Math.abs(c)); }
  function crvF(t, c) {
    if (c > 0) return 1 - Math.pow(1 - t, crvK(c));
    if (c < 0) return Math.pow(t, crvK(c));
    return t;
  }
  function attr(sel, name, v) {
    var el = root.querySelector(sel);
    if (el) el.setAttribute(name, v);
  }
  function drawScope() {
    state.raf = 0;
    var box = root.querySelector('[r-scope]');
    if (!box) return;
    var c = Math.max(-1, Math.min(1, Math.round(cv.curve / 5) * 0.05));
    var step = cv.step >= 0.5, mag = Math.abs(Math.round(cv.pitch * 10) / 10);
    if (step) mag = Math.round(mag);
    var rise = Math.max(0, cv.rise), fall = Math.max(0, cv.fall);
    var X0 = 4, W = 268, TOP = 6, BOT = 60, wh = W * 0.1, wr = 0, wf = 0;
    if (rise + fall > 0) { wr = (W - wh) * rise / (rise + fall); wf = (W - wh) * fall / (rise + fall); }
    else wh = W;
    function yOf(f) {
      if (step && mag > 0) f = Math.round(f * mag) / mag;
      return (BOT - f * (BOT - TOP)).toFixed(1);
    }
    function seg(x, w, up) {
      var pts = [], N = 48, py = null;
      for (var i = 0; i <= N; i++) {
        var f = crvF(i / N, c), px = (x + w * i / N).toFixed(1), yy = yOf(up ? f : 1 - f);
        if (step && py !== null && yy !== py) pts.push(px + ',' + py);
        pts.push(px + ',' + yy);
        py = yy;
      }
      return pts;
    }
    var xr = X0 + wr, xf = xr + wh;
    var risePts = seg(X0, wr, true);
    risePts.push(xf.toFixed(1) + ',' + TOP);
    attr('[r-rise]', 'points', risePts.join(' '));
    attr('[r-fall]', 'points', seg(xf, wf, false).join(' '));
    attr('[r-lin]', 'points', c === 0 ? '' : X0 + ',' + BOT + ' ' + xr.toFixed(1) + ',' + TOP + ' ' + xf.toFixed(1) + ',' + TOP + ' ' + (X0 + W) + ',' + BOT);
    attr('[r-rel]', 'x1', xf.toFixed(1));
    attr('[r-rel]', 'x2', xf.toFixed(1));
    var pc = Math.round(c * 100), txt;
    if (!cv.glide) txt = 'GLIDE SWITCH OFF';
    else if (mag <= 0) txt = 'SET PITCH TO GLIDE';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
    var pv = root.querySelector('[r-pitch-val]');
    if (pv) {
      var pr = Math.round(cv.pitch * 10) / 10;
      if (step) pr = (pr < 0 ? -1 : 1) * Math.round(Math.abs(pr));
      if (pr === 0) pr = 0;
      pv.textContent = (step ? String(pr) : pr.toFixed(1)) + ' st';
    }
    var t = root.querySelector('[r-scope-txt]');
    if (t) t.textContent = txt;
    setClass(box, 'dim', !cv.glide || mag <= 0);
  }
  function queueScope() {
    if (state.raf) return;
    state.raf = window.requestAnimationFrame ? window.requestAnimationFrame(drawScope) : setTimeout(drawScope, 30);
  }

  function setMomentary(sym, val) {
    if (!sym || !st.hasOwnProperty(sym) || st[sym] === val) return;
    st[sym] = val;
    if (val) state.held = sym;
    else if (state.held === sym) state.held = null;
    sync();
    if (state.setPort) state.setPort(sym, val);
  }

  if (event.type === 'start') {
    if (event.ports) {
      if (Array.isArray(event.ports)) {
        for (var i = 0; i < event.ports.length; i++) {
          var p = event.ports[i];
          if (p && p.symbol) { applyPort(p.symbol, p.value); applyCv(p.symbol, p.value); }
        }
      } else {
        for (var k in event.ports) {
          if (event.ports.hasOwnProperty(k)) {
            var pv = event.ports[k];
            applyPort(k, (pv && typeof pv === 'object') ? pv.value : pv);
            applyCv(k, (pv && typeof pv === 'object') ? pv.value : pv);
          }
        }
      }
    }
    if (!state.bound) {
      state.bound = true;
      var switches = root.querySelectorAll('[r-mom]');
      for (var j = 0; j < switches.length; j++) {
        (function (el) {
          var sym = el.getAttribute('r-mom');
          el.addEventListener('touchstart', function (e) {
            e.preventDefault();
            e.stopPropagation();
            state.lt = Date.now();
            setMomentary(sym, 1);
          }, false);
          el.addEventListener('mousedown', function (e) {
            var leftBtn = (typeof e.button === 'number') ? (e.button === 0) : (e.which === 1);
            if (!leftBtn || Date.now() - state.lt < 1000) return;
            e.preventDefault();
            e.stopPropagation();
            setMomentary(sym, 1);
          }, false);
          var onRel = function (e) {
            e.preventDefault();
            e.stopPropagation();
            setMomentary(sym, 0);
          };
          el.addEventListener('mouseup', onRel, false);
          el.addEventListener('touchend', onRel, false);
          el.addEventListener('touchcancel', onRel, false);
          el.addEventListener('click', function (e) {
            e.preventDefault();
            e.stopPropagation();
          }, false);
        })(switches[j]);
      }
      var onWinRel = function () {
        if (!document.body.contains(root)) return;
        if (state.held) setMomentary(state.held, 0);
      };
      window.addEventListener('mouseup', onWinRel, false);
      window.addEventListener('touchend', onWinRel, false);
      window.addEventListener('touchcancel', onWinRel, false);
      window.addEventListener('blur', onWinRel, false);
    }
    sync();
    drawScope();
  } else if (event.type === 'change') {
    applyPort(event.symbol, event.value);
    if (applyCv(event.symbol, event.value)) queueScope();
    sync();
  }
}
endef

define RICOCHET3K_SCREENSHOT_B64
iVBORw0KGgoAAAANSUhEUgAAAUAAAAHcCAMAAACQ6oOgAAADAFBMVEXZxq7KtpSpo5yTjomsdG9w
cWBmanNmZ0/fW1xoXldcXmFZWVVVV11TVFNQU1g3Ul+iSEpcUDdTTkdOUFNNTExJTFJJSktHSUxH
RUFCR0tBQ0ZAPz47P0Q/PTo6PUQ6PUIvPUZcMzVBPDRBOi9BOi1BKS48Ozw+OzU7MjE2Nzs2NTQ2
NDE2My81MzA1Mi81MS40MSwzLygwMzcvMDQyLyosLzExLiktLjAwLSkrLC4uKycsKicsKSYpKy8q
KCYnKS4lJywiKC4yJSklJiokJiwkJiskJiokJSwkJSskJSkjJisjJSsjJSojJSkjJCojJCgiJSoi
JCoiJCkiJCggJCksIicmIiUiIykiIyciISYhIykhIyghIychIighIiYhISYgIyggIiggIicgIiYg
IScgISYgISQfIicfIScfISYfISUaIikiHyQfICYfICUfICQfHyQeICYeICUeICQeHyUeHyQeHyMe
HiMdICQdHyUdHyQdHyMdHiQdHiMdHiIcHyMcHiQcHiMcHiIcHiEZHyQeHSEcHSMcHSIcHSEbHSMb
HSIbHSEbHSAdHB8bHCIbHCEbHCAaHCEaHCAaHB8bGyAaGyEaGyAcGxwaGx8aGx4aGh4ZHCAZGyAZ
Gx8ZGx4ZGiAZGh8ZGh4ZGh0WHCIYGh8YGh4YGh0UGh8ZGR0YGR4YGR0YGRwXGR4XGR0XGRwTGR4Y
GBwXGB0XGBwXGBsWGBwWGBsTGB0XFxsWFxwWFxsWFxoVFxwVFxsVFxoTFxwWFhoVFhsVFhoVFhkU
FhkVFRkUFRoUFRkUFBkUFRgVFBUTFRgTFBkTFBgTFBcSFBcTExcSExcSExYSExURExYSEhUREhUR
ERQQEhUQERUQERQQERMPERQQEBMPEBQPEBMPEBIOEBIPDxEODxMODxIODxENDxINDhAMDhAMDRAM
DQ8MDA0LDA8LDA0LCw4KCw4LCwwKCgsJCg0JCgsJCQwICQwICQoICAsICAgHCAkHBwkHBwgHBwcG
BwgGBggGBgYFBgc+8MAFAAClFklEQVR42u39DXxT15nviwNObD7+Mxxcxjj2+NSFgDMaICFyXAKp
YzeYXlK7MDhTTKyYjIXNQUysEGHBHMniRJoJ8pXaylYyipJB/C0ac2Ll2BOEucFcuME48XUoBlzi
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
RU5ErkJggg==
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACsAAABACAMAAAC0sH5rAAADAFBMVEVmZWZZWVpQUFNMTVFKS09N
Rz1HSE5GQTw+QENaOTc9OzY6O0E5Oy83OT82ODg0NTZXMDNIKy86Ly8/KS0xMzgvMTYwMjQuMDQt
LzUtLjMrLTIqLC0qKy8oKzEoKi8nKS4mKS4oKSo7JyssJicnKC0nKCsmKC0mJy0mJywmJysmJisl
KC0lJy0lJyolJislJiolJSgkJy0kJiwkJiskJikkJSskJSokJSkjJSsjJSojJSgdJSsoIyImIhwj
JCojJCkjJCgjIyciJCsiJCoiJCkiJCgiIykiIygiIyciIyYiIyUiIiYhIyohIykhIyghIyYhIikh
IighIichIiYhIiUgIycgIikgIiggIicgIiYdIygkICYjIBshISUgISggIScgISYgISUgISQgISMg
ICQgICMfISgfIScfISYfISUfICYfICUfICQfICMfICIfHyMfHyEeICYeICUeICQeHyUeHyQeICIe
HyMeHyIeHyEdICYdHyUdHyQdHyMcHyQZICYeHiIdHiQdHiMdHiIdHSMfHh4dHiEdHSEdHSAdHR8c
HiQcHiMcHiIcHSMcHSIcHSAcHR8bHiMbHSMbHSIbHSEcHCEcHB8dHBwbHCIbHCEbHCAbHB8bHB4b
GxwaHiMaHCIaHCEaHCAaGyEaGyAaGx8aGx4aGx0YHiMZHSIYHCIWHSIZGyAVGyAaGh4ZGh8ZGh4a
Gh0ZGh0aGhwZGhwYGh4VGh8ZGR0ZGRwZGRsYGR0YGRwYGRsXGR0UGR4YGBsXGBwXGBsXFxsYGBkX
GBoXFxoXFxkWGB0WGBsVFxwWFxkXFhcVFhkVFRgVFRcVFRUUFxsUFRkUFRcRFx0QFRoTFBYTExUS
ExYSEhMQExYQERQRERIQEBIOERQODxEPDhENDhENDhANDRAMDhEMDRAMDQ8LDRAMDA8LDBALDA8M
DA4LCw4LCw0LCwwKDA8KCw8KCw4JCw4JCwwJCg4KCg0KCgsJCQsJCQoICg4ICQ0HCQ0ICQsHCAkG
CAsGBgUFBgsFBASf7RVaAAAJYElEQVR42n2Wf1hT1xnHL/JDEMIDkqggloHI6obgkmJuRvmhiaBz
iYvS5SiwRIZyTUip19yJ9oLm2il4IaixYDCrUUAQEGGmo1gUpQ5UWk3RBgSprEEb2w4siPJDoeeC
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
endef

define RICOCHET3K_KNOB_B64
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
endef

define RICOCHET3K_FS_B64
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
CKal3UwAAAAASUVORK5CYII=
endef

define RICOCHET3K_MANUAL_B64
JVBERi0xLjQKJdPr6eEKMSAwIG9iago8PC9UaXRsZSAoUmljb2NoZVQzSyBtYW51YWwpCi9DcmVh
dG9yIChNb3ppbGxhLzUuMCBcKFgxMTsgTGludXggeDg2XzY0XCkgQXBwbGVXZWJLaXQvNTM3LjM2
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTguMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjEy
MDI0NjA5KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTIwMjQ2MDkrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAy
NDAKL0hlaWdodCAzNTcKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAxMDM0
Nz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABgQEBQQEBgUFBQYGBgcJDgkJCAgJ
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
RjfBTpk8FA2bgpFPGDxxNKE4iTD+2U66O3mOBeMwk2zTzprCD0Ojpzy5aIhuERY4RlNey6zp3ojf
38WQB6pmii9re1JT5EAVNxRcN1UxZRMju4bTYcL4qkWdkBNPx533W1shybb9Vukm8lpmsCxa0w69
8aqXpqz1Kg1cnu3dBElXaSq3Za1X89jRRyU28RTlcsA+E8frQWv5xBr85wEi511I/Dxz1k+8jf55
qjMHMmTukc0prmZ+5i26kHXI48DluOcYT0bOuIgKRVTiAnpJm9JVYf5gVU6k3KJc2lCwZCS8f0Ls
lWkTMG2JheLbTgdwn5X3NkRUc7KyN6EzVOx9h9egnlg/VK5tFEfNVEu7d8eFROZO2fFy9Bjqh1Be
iOPz5f7kE/1+UPI8/6uVP5G4sGOIHYdgnW9wGAyI1NpOgSbPiaXKDzjc7lAP5tPXwZGjFwdktLgU
8PFoeS+Llk+Tx3XYr0kxcfAl6e4RrDzu8GCCCytEXBIAPvP1m4FSTzKgdKLl/1ubbM+xcgZ669si
xQu5PUdFjDkZkSixbnCkyu25e8ToPlPH3R0KLT3TEIzTXOG4VNbTzvx5erzPiwWSHzX5nRO4PKT8
+oomBlAZekdBSUlJ0KZ0QRCYvTDbSgUIBdM1wQQVYJXcTUKsSSUU34dVf/w8BF5OdXmuKOk5OEuc
OCK/dPlJLbpnWiHiOeqB98DmxXeAPFPv5GSvfHv5ttd5/w9/5QLYCmVuZHN0cmVhbQplbmRvYmoK
MTAgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMQovTUwgNAovU0EgdHJ1ZQov
Qk0gL05vcm1hbD4+CmVuZG9iagoxMSAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9M
VyAyLjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTIgMCBvYmoKPDwvVHlw
ZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVpZ2h0IDI2NwovQ29sb3JT
cGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERl
Y29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDI4MTg0Pj4gc3RyZWFtCv/Y/+AAEEpGSUYA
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
f5YYfDD4PdPKRo+xhz/LHjfGq3eMLEephQo9jnwweD05HiRnP+6c/wAsL+GLwfDzfKNoAb8ly36I
8cAnqfjCxKv3jEoUexx4XvB46kpVxGypJyIUy5/liUeGLweg2HErOX905/ljxoFqGij8YWJXUxaB
7NHhl8HunlI1/hOf5YKvDT4PUqSnygbVfcMuWH5o8Y41dTCxqPpGAPaY8M3g9sD5SS4HrQv7oQ8M
/g/ur+cTGX92vP8ANHi3Er7R+MEKV1MKB7QPhn8HxA/nA1n/AHS8vzQ3+GnwfEf1iaGf+iX90eMs
R6mAVq+0YUD2d/DJ4PbC/ETKfa0v7oarww+D639ZWB/6a/8ALHjPGrXEfjCKlW1MCUj2SrwweD63
9Z2M/wC6c/yxEvwveD5IJ8p5c+xpz/LHjkk2GZhpUq4zMQlHp7if5QXDdOk1p4faeqs4R5i3Gy0y
k9TfM+wCPONdrs9X6tMVKovmYmphZW4s7noOgGgEa0kmGGBT/9kKZW5kc3RyZWFtCmVuZG9iagox
NCAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNDgwCi9IZWln
aHQgMjY3Ci9Db2xvclNwYWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgK
L0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggMjU3NDQ+PiBzdHJl
YW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAcFBQYFBAcGBgYIBwcICxILCwoKCxYPEA0SGhYb
GhkWGRgcICgiHB4mHhgZIzAkJiorLS4tGyIyNTEsNSgsLSz/2wBDAQcICAsJCxULCxUsHRkdLCws
LCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCz/wAARCAELAeAD
ASIAAhEBAxEB/8QAHAAAAAcBAQAAAAAAAAAAAAAAAAECAwQFBgcI/8QAVxAAAQIEBAIECgUHCAYK
AgMAAQIDAAQFEQYSITETQRQiMlEHFRYjM0JhcYGRJDRSsdEIFyVDcpKhJjU2RFNik8EYZIKDsuFF
RlRzdISUovDxVWM3VsL/xAAZAQEBAQEBAQAAAAAAAAAAAAAAAQIDBAX/xAAvEQACAgECBQIFBAMB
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
c3UGSPuFMVf3Mmn/MeYLXzvEUv0Q7ZLGUkvJ2nVNvjo2Byc3wcnVFlmsjsbuMyes7lTornbMsWqj
dFc75jS62iI4utox5+pajhEWMZfdJ2ztFdnR1Y7FX7jaImVKIStViUz8VlQqlR2nkNxjcINIKSWM
ytUWmZgzKHOKbHS1N4lytdV7zTFT5e+utmqIcrVVk5tLuHWNteu4KeEQ3LCpC5QzumlVO9qb+ldX
tHm3ylDND1bWbP6yMvruaauh0WIb+vDpPnofZt2X7wNSe/196HZ4oI3wjiL0qaAcbTVpOjLRJ1dH
MPo07J62mq/N01bzumMnh/Xg4diGGszCgkMMwQ1dPEQ3rOIctRsakR0Ki6nCG+RfOfjVB+/xDfJS
SEm5wVQv15MTtqlohzlScpQlJEb73Ehe0kXl0eVG8tmVweFGAhRXQPvb4iO5lCNodxsJkgsV22ve
NhJU6l0725sMBl+7C5Wrrd7eXdC9Eu1ob63hMaJgb3dQ3m/rXneSux6GEIeutCHGoStYuendFMqh
72YbnP9mYR3m0IdCj3O4GEx3Ah3aa7ed7fALc7bTLWdbJjX4Qj8XZ3t3lN7ubDf+o8QQC1wcCDsF
NpgRD5eu8xtczHzLxWQBeI+2+Qh3+KsMd2jjPudU/MW5zdtem23Xm06+XhKak497/FAUUJROCMaF
Oi2wYTt8eI4L+DmGPWDZ1Iwp51hu1G074NaDj3iIX048xNTsaZEG5npn41rz65qJRk2b3wwdmAeX
zAk33SjaP7elSIjqKc3CBAT4BYMvvqQGzTCOeSSMYXY2oIf9W+J/u0/XCJ50shtzCD9z1M9vAOwB
Y37jvja+cf5ro+8Kxntrbh6+m5sHPfHjuXnmM5iZp1LNc8WzyWjnzzTbR37NB9N5yr7slVKfu0Ls
0+EKsa4yoN+u7/UrxO413MyG8/O54mfoyPyZ9iee036HO+Mbf33/olbdqqyzZD/xYpYvqhLryqVn
JqqZPhds3+BtZrCxsiyZN888kMt29i75+aRFz8wFMZ97YD7xweRlrL+wOfDGBDLZSggFV7Tv6Ww8
3ZkDQ66dW4a9d5fSoxlrZ07Tz6dLmk6gYGYysntuZ17SS8xwW/305a6m0fUd0cDnBHo3EhChZ9p9
7XfIk7t5UsVxAE/+BIPMZIA0m/XwVZuv3B997y4k8y65+aLMbdx81uQ9KA0k9szfSfVj7gjnswY9
L9vOfAKr+U/he1x9+sQ8XK/sAb609/K2AXYzY7qu/F7md3PLOP1huucmDPvVt6VzetuNuE/NqKSX
G5+N7761pRuvIf1q+zBED6yPQLdDV8UTSPDPqw7E8I3RyaKxpXPCnDnd2OvN3ASd+wz63A2oHa4S
Slx+8/8B963U7AplbmRzdHJlYW0KZW5kb2JqCjE3IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNv
ZGUKL0xlbmd0aCA0OTIyPj4gc3RyZWFtCnic5V1Nj+Q4cr3nr9DRNrBqBhnBD6DRQFd1164PY2B3
C/B5PJ4Z2Ngde8ezgH++IaUoBUW9SjKrKrsK7kujJEqKL8aLCJKRo3Vp/jeYwQy/G9WfkWlMlFIc
fvjr6W8n8jJ6KwOJG8nKYInT6E3iwVmyo3CMw68/nv71n4ZfTn87uZFIEls7v3f7K7/ld96GOFJI
YXr7GIWGMcRoh9FzoOFPvx+qa7/+fPrwezf8/D+nD3+ww8ePH767/+cvgxk+fbr7cn8ygzXJDD6Z
gSY6fjqNSWwaxuSCG8Zk7PzS/bVffz59/e7+9OHxD+sbaXsjsRlIaLByfuV+qF2GzmOmwZ7hWLeM
tSTLWAPHch4b8tgAx8oy1rE9jw34vX4Zy7SM9RGODXlsNBffG5exInmswLFpGett5m0bO8bo3TDG
xDSpJ8WzIewvrkr7/t/+8uOmN2UK5GVW3GIKZ/14mfSzXDqrYbq0GsxZ2tOlkC+dheplYn65dJbd
NCqul6LZjzpLYrok+dKZ4enB9dI0Jpma0mQqSpOpKE2mojSZitJkKkqLUWdKk6koTaak1JKvKJ2u
7SidL5WUzpdKSqdLO0rnUSWl5aiZ0vlSSen8YEEpU00pU0XpdGlH6XRpRylTRek0akdpMepM6XRp
R+n0YEGpP5Cpr2Xqa5n6Wqa+lqmvZeprmfpapn4v02RrSpOtKJ0u7SidLu0oTbaidBq1o7QYdaZ0
urSjdHpQU+ooVJRO13aUzpdKSudLJaXTpR2l86iS0nLUTOl8qaR0fnC91Ip5s6dTgEcKn5x3BeIx
JT+MdvaUxjqZ31ldzC/9l//65c+//fr3H37b3p0B7e7x9OGBB/KjlykciMPjTyc6xwjTf9ZEGh7/
evpojE2fhsf/PJEZ2VA0KQxmePz34aMxzOc7NEUVgcRvd/x8J40xOBftdkPCfCOMyVtim7YbNr+L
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
PWY8d+bbByVXzAEY8OvAtdhEpB1ZagnHCj0VQkSR3eVTEPumPdhnurXbUPaZjozo3F8iMknoTFES
ckWuieSMtd89tW4xS+E3ls1aaaTE5PQ+FRQPFzGCBrf+hB0rCuq8KdxoKqC8ILkYFFB+gjMaOOOh
9wcAA/lb99uSBJdU+y5oC+u+PWIbvKIWFuz6ix5XaLZ7emCzQuookoeC3KaALWqzKmIKr08g2eUj
koxltepSVDeDOlMIg+vCXwm3pIXoxmJXMoZEJvhq1a426oIPvbqh7cra43wK+xidei6bZ90YeQKl
luKmnrS+PsR6EPI3WWLxKuRjNLmWuNfHFIkWTF2e52N6bOHsY+LRUe7Jl4Sjja1VraolBWsrNsNv
FAYn9SH2CwanE1/zOevDJmZU9wrpYAW3qswonZM+blroPOlvPM9EC8eAKoG46IbS7ibzCcQgB7J6
G8yzTLTtG5BBjYNs6tPfs/lMXcwPcTDauqZxxkFSK+1XlGDW7qBsPNXdKg5Eon1JVGvE2jPYwCCD
1iH/FWUeVIORjsLJ2rcv7/42Szfdi1EDrQa0WxgsimLFDfhEAje+aey8Nme3MQVOLWkRrHbAQAqF
lpiq3JYnOZ8OTl8cfANXVPrju/6VBQ1TOuSF8R1mHanQZYtj6w3phvzZsMgmbjHqF1yixpG7B6Iq
/A8rN1OEXtP+l0P4alvzg7XL/uVjJJI2IzFSbW7/+nj64+mPc2nj/wAvbgfrCmVuZHN0cmVhbQpl
bmRvYmoKMiAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAv
VGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Y
T2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVk
aWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgOCAwIFIKL1N0cnVjdFBh
cmVudHMgMAovVGFicyAvUwovUGFyZW50IDE4IDAgUj4+CmVuZG9iago5IDAgb2JqCjw8L1R5cGUg
L1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAv
SW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAgMCBSCi9HMTEgMTEgMCBSPj4K
L1hPYmplY3QgPDwvWDEyIDEyIDAgUgovWDEzIDEzIDAgUgovWDE0IDE0IDAgUj4+Ci9Gb250IDw8
L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5
OF0KL0NvbnRlbnRzIDE1IDAgUgovU3RydWN0UGFyZW50cyAxCi9UYWJzIC9TCi9QYXJlbnQgMTgg
MCBSPj4KZW5kb2JqCjE2IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0
IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMg
MCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQu
OTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTcgMCBSCi9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMg
L1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKMTggMCBvYmoKPDwvVHlwZSAvUGFnZXMKL0NvdW50
IDMKL0tpZHMgWzIgMCBSIDkgMCBSIDE2IDAgUl0+PgplbmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxIDAgUgovUGcgMiAwIFIKL0sgOD4+CmVuZG9i
agoyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMQovUCAyMCAwIFIKL0sgMjIgMCBS
Pj4KZW5kb2JqCjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MyAwIFIKL1BnIDIgMCBSCi9LIDk+PgplbmRvYmoKMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAyNCAwIFI+PgplbmRvYmoKMjYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1IDAgUgovUGcgMiAwIFIKL0sgMTA+
PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sg
MjYgMCBSPj4KZW5kb2JqCjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAy
OCAwIFIKL1BnIDIgMCBSCi9LIDExPj4KZW5kb2JqCjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyOCAwIFIKL1BnIDIgMCBSCi9LIDEyPj4KZW5kb2JqCjMxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOCAwIFIKL1BnIDIgMCBS
Ci9LIDEzPj4KZW5kb2JqCjI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDI3
IDAgUgovSyBbMjkgMCBSIDMwIDAgUiAzMSAwIFJdPj4KZW5kb2JqCjMzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE0Pj4KZW5kb2JqCjM0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIg
MCBSCi9LIDE1Pj4KZW5kb2JqCjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE2Pj4KZW5kb2JqCjM2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE3Pj4KZW5k
b2JqCjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIK
L1BnIDIgMCBSCi9LIDE4Pj4KZW5kb2JqCjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE5Pj4KZW5kb2JqCjM5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDIw
Pj4KZW5kb2JqCjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDI3IDAgUgov
SyBbMzMgMCBSIDM0IDAgUiAzNSAwIFIgMzYgMCBSIDM3IDAgUiAzOCAwIFIgMzkgMCBSXT4+CmVu
ZG9iagoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIwIDAgUgovSyBbMjgg
MCBSIDMyIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRv
YmoKNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwIDAgUgov
UGcgMiAwIFIKL0sgMjE+PgplbmRvYmoKNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
UAovUCAyMCAwIFIKL0sgNDEgMCBSPj4KZW5kb2JqCjQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0ZpZ3VyZQovQWx0IChSaWNvY2hlVDNLIHBlZGFsKQovUCAyMCAwIFIKL1BnIDIgMCBS
Ci9LIDIyPj4KZW5kb2JqCjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0MyAwIFIKL1BnIDIgMCBSCi9LIDIzPj4KZW5kb2JqCjQzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMiAwIFIKL0sgWzAgNDQgMCBSXT4+CmVuZG9i
ago0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDcgMCBSCi9Q
ZyAyIDAgUgovSyAyND4+CmVuZG9iago0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
SAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFsxIDQ4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29w
ZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0KL0lEIChub2RlMDAwMDAwMzgpPj4KZW5kb2JqCjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0OSAwIFIKL1BnIDIgMCBSCi9LIDI1Pj4KZW5kb2JqCjQ5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDQ2IDAgUgovUGcgMiAwIFIKL0sg
WzIgNTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0MCk+
PgplbmRvYmoKNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUx
IDAgUgovUGcgMiAwIFIKL0sgMjY+PgplbmRvYmoKNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEgKL1AgNDYgMCBSCi9QZyAyIDAgUgovSyBbMyA1MiAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQyKT4+CmVuZG9iago0NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzQ3IDAgUiA0OSAwIFIgNTEgMCBSXT4+
CmVuZG9iago1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTQg
MCBSCi9QZyAyIDAgUgovSyAyNz4+CmVuZG9iago1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA1MyAwIFIKL1BnIDIgMCBSCi9LIFs0IDU1IDAgUl0KL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgNTQgMCBSPj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NyAwIFIKL1BnIDIgMCBSCi9LIDI4Pj4KZW5k
b2JqCjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDU2IDAgUgovSyA1OCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTkgMCBSCi9QZyAyIDAgUgov
SyAyOT4+CmVuZG9iago1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAw
IFIKL0sgNjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDYxIDAgUgov
UGcgMiAwIFIKL0sgMzA+PgplbmRvYmoKNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNTYgMCBSCi9LIDYyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAg
UgovSyBbNTcgMCBSIDU5IDAgUiA2MSAwIFJdPj4KZW5kb2JqCjY1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NCAwIFIKL1BnIDIgMCBSCi9LIDMxPj4KZW5kb2Jq
CjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYzIDAgUgovSyA2NSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjYgMCBSCi9QZyAyIDAgUgovSyAz
Mj4+CmVuZG9iago2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIK
L0sgNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY4IDAgUgovUGcg
MiAwIFIKL0sgMzM+PgplbmRvYmoKNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNjMgMCBSCi9LIDY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgov
SyBbNjQgMCBSIDY2IDAgUiA2OCAwIFJdPj4KZW5kb2JqCjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA3MSAwIFIKL1BnIDIgMCBSCi9LIDM0Pj4KZW5kb2JqCjcx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAgUgovSyA3MiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzMgMCBSCi9QZyAyIDAgUgovSyAzNT4+
CmVuZG9iago3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sg
NzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc1IDAgUgovUGcgMiAw
IFIKL0sgMzY+PgplbmRvYmoKNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NzAgMCBSCi9LIDc2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBb
NzEgMCBSIDczIDAgUiA3NSAwIFJdPj4KZW5kb2JqCjc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA3OCAwIFIKL1BnIDIgMCBSCi9LIDM3Pj4KZW5kb2JqCjc4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAgUgovSyA3OSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODAgMCBSCi9QZyAyIDAgUgovSyAzOD4+CmVu
ZG9iago4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgODEg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgyIDAgUgovUGcgMiAwIFIK
L0sgMzk+PgplbmRvYmoKODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcg
MCBSCi9LIDgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNzgg
MCBSIDgwIDAgUiA4MiAwIFJdPj4KZW5kb2JqCjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA4NSAwIFIKL1BnIDIgMCBSCi9LIDQwPj4KZW5kb2JqCjg1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg0IDAgUgovUGcgMiAwIFIKL0sgWzUgODYg
MCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjg0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyA4NSAwIFI+PgplbmRv
YmoKODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg4IDAgUgov
UGcgMiAwIFIKL0sgNDE+PgplbmRvYmoKODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgODcgMCBSCi9LIDg5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA5MCAwIFIKL1BnIDIgMCBSCi9LIDQyPj4KZW5kb2JqCjkwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgOTIgMCBSCi9QZyAyIDAgUgovSyA0Mz4+CmVuZG9iago5MiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAwIFIKL0sgOTMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs4OCAwIFIgOTAgMCBSIDkyIDAgUl0+PgplbmRvYmoK
OTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk1IDAgUgovUGcg
MiAwIFIKL0sgNDQ+PgplbmRvYmoKOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgOTQgMCBSCi9LIDk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
MzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5
NyAwIFIKL1BnIDIgMCBSCi9LIDQ1Pj4KZW5kb2JqCjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDk0IDAgUgovSyA5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoxMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDk5IDAgUgovUGcgMiAwIFIKL0sgNDY+PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDEwMCAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzk1IDAgUiA5NyAwIFIgOTkgMCBSXT4+CmVuZG9iagox
MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwMiAwIFIKL1Bn
IDIgMCBSCi9LIDQ3Pj4KZW5kb2JqCjEwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMDEgMCBSCi9LIDEwMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDEwNCAwIFIKL1BnIDIgMCBSCi9LIDQ4Pj4KZW5kb2JqCjEwNCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDEwNiAwIFIKL1BnIDIgMCBSCi9LIDQ5Pj4KZW5kb2JqCjEwNiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwNyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMDIgMCBSIDEwNCAwIFIgMTA2
IDAgUl0+PgplbmRvYmoKMTEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxMDkgMCBSCi9QZyAyIDAgUgovSyA1MD4+CmVuZG9iagoxMDkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMTA4IDAgUgovUGcgMiAwIFIKL0sgWzYgMTEwIDAgUl0KL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagoxMDggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIDEwOSAwIFI+PgplbmRvYmoKMTEz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyAy
IDAgUgovSyA1MT4+CmVuZG9iagoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTExIDAgUgovSyAxMTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMTQgMCBSCi9QZyAyIDAgUgovSyA1Mj4+CmVuZG9iagoxMTQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAxMTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAyIDAgUgovSyA1Mz4+CmVuZG9iagoxMTggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDIgMCBS
Ci9LIDU0Pj4KZW5kb2JqCjExOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTE2IDAgUgovUGcgMiAwIFIKL0sgNTU+PgplbmRvYmoKMTIwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAyIDAgUgovSyA1Nj4+CmVu
ZG9iagoxMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyBb
MTE3IDAgUiAxMTggMCBSIDExOSAwIFIgMTIwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VFIKL1AgNDUgMCBSCi9LIFsxMTIgMCBSIDExNCAwIFIgMTE2IDAgUl0+PgplbmRvYmoKMTIzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjIgMCBSCi9QZyAyIDAg
UgovSyA1Nz4+CmVuZG9iagoxMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTIxIDAgUgovSyAxMjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAz
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MjQgMCBSCi9QZyAyIDAgUgovSyA1OD4+CmVuZG9iagoxMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMjYgMCBSCi9QZyAyIDAgUgovSyA1OT4+CmVuZG9iagoxMjYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjcgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbMTIyIDAgUiAxMjQgMCBSIDEyNiAwIFJd
Pj4KZW5kb2JqCjEzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTI5IDAgUgovUGcgMiAwIFIKL0sgNjA+PgplbmRvYmoKMTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTMxIDAgUgovUGcgMiAwIFIKL0sgNjE+PgplbmRvYmoKMTMxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMzIDAgUgovUGcgMiAwIFIKL0sgNjI+Pgpl
bmRvYmoKMTMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sg
MTM0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEy
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzEyOSAwIFIg
MTMxIDAgUiAxMzMgMCBSXT4+CmVuZG9iago0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UYWJsZQovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIFs0NiAwIFIgNTMgMCBSIDU2IDAgUiA2MyAw
IFIgNzAgMCBSIDc3IDAgUiA4NCAwIFIgODcgMCBSIDk0IDAgUiAxMDEgMCBSIDEwOCAwIFIgNyAx
MTEgMCBSIDEyMSAwIFIgMTI4IDAgUl0+PgplbmRvYmoKMTM2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzUgMCBSCi9QZyA5IDAgUgovSyAzPj4KZW5kb2JqCjEz
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDkgMCBSCi9L
IFswIDEzNiAwIFJdPj4KZW5kb2JqCjEzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTM3IDAgUgovUGcgOSAwIFIKL0sgND4+CmVuZG9iagoxMzcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMTM4IDAgUj4+CmVuZG9iagoxNDAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzOSAwIFIKL1BnIDkg
MCBSCi9LIDU+PgplbmRvYmoKMTM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMCAwIFIKL0sgMTQwIDAgUj4+CmVuZG9iagoxNDEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgNj4+CmVuZG9iagox
NDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcg
OSAwIFIKL0sgNz4+CmVuZG9iagoxNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE0MyAwIFIKL1BnIDkgMCBSCi9LIDg+PgplbmRvYmoKMTQzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTQ0IDAgUj4+CmVuZG9i
agoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgov
UGcgOSAwIFIKL0sgOT4+CmVuZG9iagoxNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTA+PgplbmRvYmoKMTQ4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDcgMCBSCi9QZyA5IDAgUgovSyAx
MT4+CmVuZG9iagoxNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwIDAgUgovSyAxNDggMCBSPj4KZW5kb2JqCjE0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAxMj4+CmVuZG9iagoxNTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIK
L0sgMTM+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNTEgMCBSCi9QZyA5IDAgUgovSyAxND4+CmVuZG9iagoxNTEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNTIgMCBSPj4KZW5kb2JqCjE1
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5
IDAgUgovSyAxNT4+CmVuZG9iagoxNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTY+PgplbmRvYmoKMTU2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTUgMCBSCi9QZyA5IDAgUgovSyAxNz4+
CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIw
IDAgUgovSyAxNTYgMCBSPj4KZW5kb2JqCjE1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAxOD4+CmVuZG9iagoxNTggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sg
MTk+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNjAg
MCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9iagoxNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE2MCAwIFIKL1BnIDkgMCBSCi9LIDIxPj4KZW5kb2JqCjE2MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTYwIDAgUgovUGcgOSAw
IFIKL0sgMjI+PgplbmRvYmoKMTYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9Q
IDE1OSAwIFIKL0sgWzE2MSAwIFIgMTYyIDAgUiAxNjMgMCBSXT4+CmVuZG9iagoxNjUgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE2NCAwIFIKL1BnIDkgMCBSCi9LIDIzPj4K
ZW5kb2JqCjE2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY0
IDAgUgovUGcgOSAwIFIKL0sgMjQ+PgplbmRvYmoKMTY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxNjQgMCBSCi9QZyA5IDAgUgovSyAyNT4+CmVuZG9iagoxNjQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTU5IDAgUgovSyBbMTY1IDAgUiAx
NjYgMCBSIDE2NyAwIFJdPj4KZW5kb2JqCjE2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMTY4IDAgUgovUGcgOSAwIFIKL0sgMjY+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjggMCBSCi9QZyA5IDAgUgovSyAyNz4+
CmVuZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2
OCAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4KZW5kb2JqCjE2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MSQovUCAxNTkgMCBSCi9LIFsxNjkgMCBSIDE3MCAwIFIgMTcxIDAgUl0+PgplbmRv
YmoKMTczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNzIgMCBSCi9QZyA5
IDAgUgovSyAyOT4+CmVuZG9iagoxNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE3MiAwIFIKL1BnIDkgMCBSCi9LIDMwPj4KZW5kb2JqCjE3NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcyIDAgUgovUGcgOSAwIFIKL0sgMzE+
PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE1OSAwIFIK
L0sgWzE3MyAwIFIgMTc0IDAgUiAxNzUgMCBSXT4+CmVuZG9iagoxNTkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzE2MCAwIFIgMTY0IDAgUiAxNjggMCBSIDE3
MiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjE3
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc2IDAgUgovUGcg
OSAwIFIKL0sgMzI+PgplbmRvYmoKMTc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gy
Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgWzEgMTc3IDAgUl0+PgplbmRvYmoKMTgwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNzkgMCBSCi9QZyA5IDAgUgovSyAzMz4+CmVu
ZG9iagoxODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3OSAw
IFIKL1BnIDkgMCBSCi9LIDM0Pj4KZW5kb2JqCjE4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTc5IDAgUgovUGcgOSAwIFIKL0sgMzU+PgplbmRvYmoKMTc5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE3OCAwIFIKL0sgWzE4MCAwIFIgMTgx
IDAgUiAxODIgMCBSXT4+CmVuZG9iagoxODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TGJsCi9QIDE4MyAwIFIKL1BnIDkgMCBSCi9LIDM2Pj4KZW5kb2JqCjE4NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTgzIDAgUgovUGcgOSAwIFIKL0sgMzc+Pgpl
bmRvYmoKMTg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODMg
MCBSCi9QZyA5IDAgUgovSyAzOD4+CmVuZG9iagoxODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTEkKL1AgMTc4IDAgUgovSyBbMTg0IDAgUiAxODUgMCBSIDE4NiAwIFJdPj4KZW5kb2Jq
CjE4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTg3IDAgUgovUGcgOSAw
IFIKL0sgMzk+PgplbmRvYmoKMTg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAxODcgMCBSCi9QZyA5IDAgUgovSyA0MD4+CmVuZG9iagoxOTAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4NyAwIFIKL1BnIDkgMCBSCi9LIDQxPj4K
ZW5kb2JqCjE4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNzggMCBSCi9L
IFsxODggMCBSIDE4OSAwIFIgMTkwIDAgUl0+PgplbmRvYmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xibAovUCAxOTEgMCBSCi9QZyA5IDAgUgovSyA0Mj4+CmVuZG9iagoxOTMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5MSAwIFIKL1BnIDkg
MCBSCi9LIDQzPj4KZW5kb2JqCjE5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTkxIDAgUgovUGcgOSAwIFIKL0sgNDQ+PgplbmRvYmoKMTkxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE3OCAwIFIKL0sgWzE5MiAwIFIgMTkzIDAgUiAxOTQg
MCBSXT4+CmVuZG9iagoxOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE5
NSAwIFIKL1BnIDkgMCBSCi9LIDQ1Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk1IDAgUgovUGcgOSAwIFIKL0sgNDY+PgplbmRvYmoKMTk4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTUgMCBSCi9QZyA5
IDAgUgovSyA0Nz4+CmVuZG9iagoxOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkK
L1AgMTc4IDAgUgovSyBbMTk2IDAgUiAxOTcgMCBSIDE5OCAwIFJdPj4KZW5kb2JqCjE3OCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIwIDAgUgovSyBbMTc5IDAgUiAxODMgMCBS
IDE4NyAwIFIgMTkxIDAgUiAxOTUgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAv
RGlzYz4+XT4+CmVuZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE5OSAwIFIKL1BnIDkgMCBSCi9LIDQ4Pj4KZW5kb2JqCjE5OSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIFsyIDIwMCAwIFJdPj4K
ZW5kb2JqCjIwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAx
IDAgUgovUGcgOSAwIFIKL0sgNDk+PgplbmRvYmoKMjAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDIwMiAwIFI+PgplbmRvYmoKMjA0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMDMgMCBSCi9QZyA5IDAgUgovSyA1MD4+CmVuZG9i
agoyMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwNSAwIFIK
L1BnIDkgMCBSCi9LIDUxPj4KZW5kb2JqCjIwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjA1IDAgUgovUGcgOSAwIFIKL0sgNTI+PgplbmRvYmoKMjA1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjAzIDAgUgovSyBbMjA2IDAgUiAy
MDcgMCBSXT4+CmVuZG9iagoyMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJl
Ci9QIDIwIDAgUgovSyBbMjA0IDAgUiAyMDUgMCBSXT4+CmVuZG9iagoyMDkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwOCAwIFIKL1BnIDkgMCBSCi9LIDUzPj4KZW5k
b2JqCjIxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEwIDAg
UgovUGcgOSAwIFIKL0sgNTQ+PgplbmRvYmoKMjEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMTAgMCBSCi9QZyA5IDAgUgovSyA1NT4+CmVuZG9iagoyMTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMDggMCBSCi9LIFsyMTEgMCBS
IDIxMiAwIFJdPj4KZW5kb2JqCjIwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1
cmUKL1AgMjAgMCBSCi9LIFsyMDkgMCBSIDIxMCAwIFJdPj4KZW5kb2JqCjIxNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjEzIDAgUgovUGcgOSAwIFIKL0sgNTY+Pgpl
bmRvYmoKMjE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTUg
MCBSCi9QZyA5IDAgUgovSyA1Nz4+CmVuZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIxNSAwIFIKL1BnIDkgMCBSCi9LIDU4Pj4KZW5kb2JqCjIxNSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIxMyAwIFIKL0sgWzIxNiAw
IFIgMjE3IDAgUl0+PgplbmRvYmoKMjEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0Zp
Z3VyZQovUCAyMCAwIFIKL0sgWzIxNCAwIFIgMjE1IDAgUl0+PgplbmRvYmoKMjE5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTggMCBSCi9QZyA5IDAgUgovSyA1
OT4+CmVuZG9iagoyMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIK
L0sgMjE5IDAgUj4+CmVuZG9iagoyMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIyMCAwIFIKL1BnIDE2IDAgUgovSyAxMj4+CmVuZG9iagoyMjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9QZyAxNiAwIFIKL0sgWzAgMjIxIDAg
Ul0+PgplbmRvYmoKMjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMjIgMCBSCi9QZyAxNiAwIFIKL0sgMTM+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDIyMyAwIFI+PgplbmRvYmoKMjI3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjYgMCBSCi9QZyAxNiAwIFIKL0sg
MTQ+PgplbmRvYmoKMjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAw
IFIKL1BnIDE2IDAgUgovSyBbMSAyMjcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDI3MSk+PgplbmRvYmoKMjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMjggMCBSCi9QZyAxNiAwIFIKL0sgMTU+PgplbmRvYmoKMjI4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAgUgovSyBb
MiAyMjkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3Myk+
PgplbmRvYmoKMjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MzAgMCBSCi9QZyAxNiAwIFIKL0sgMTY+PgplbmRvYmoKMjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAgUgovSyBbMyAyMzEgMCBSXQovQSBbPDwv
TyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3NSk+PgplbmRvYmoKMjMzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxNiAwIFIK
L0sgMTc+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIy
NSAwIFIKL1BnIDE2IDAgUgovSyBbNCAyMzMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9D
b2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XQovSUQgKG5vZGUwMDAwMDI3Nyk+PgplbmRvYmoKMjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMzQgMCBSCi9QZyAxNiAwIFIKL0sgMTg+PgplbmRvYmoKMjM0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAgUgov
SyBbNSAyMzUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3
OSk+PgplbmRvYmoKMjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMzYgMCBSCi9QZyAxNiAwIFIKL0sgMTk+PgplbmRvYmoKMjM2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAgUgovSyBbNiAyMzcgMCBSXQovQSBb
PDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4MSk+PgplbmRvYmoKMjM5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzggMCBSCi9QZyAxNiAw
IFIKL0sgMjA+PgplbmRvYmoKMjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDIyNSAwIFIKL1BnIDE2IDAgUgovSyBbNyAyMzkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDI4Myk+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDAgMCBSCi9QZyAxNiAwIFIKL0sgMjE+PgplbmRvYmoK
MjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAg
UgovSyBbOCAyNDEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDI4NSk+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNDIgMCBSCi9QZyAxNiAwIFIKL0sgMjI+PgplbmRvYmoKMjQyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyNSAwIFIKL1BnIDE2IDAgUgovSyBbOSAyNDMgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4Nyk+PgplbmRvYmoKMjI1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIyNCAwIFIKL0sgWzIyNiAwIFIg
MjI4IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjM0IDAgUiAyMzYgMCBSIDIzOCAwIFIgMjQwIDAgUiAy
NDIgMCBSXT4+CmVuZG9iagoyNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0NSAwIFIKL1BnIDE2IDAgUgovSyAyMz4+CmVuZG9iagoyNDUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQ0IDAgUgovSyAyNDYgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDcgMCBSCi9QZyAxNiAwIFIKL0sgMjQ+PgplbmRvYmoK
MjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0NCAwIFIKL0sgMjQ4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzMpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ5IDAgUgovUGcgMTYgMCBS
Ci9LIDI1Pj4KZW5kb2JqCjI0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NDQgMCBSCi9LIDI1MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc1
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1
MSAwIFIKL1BnIDE2IDAgUgovSyAyNj4+CmVuZG9iagoyNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjQ0IDAgUgovSyAyNTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI3NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNTMgMCBSCi9QZyAxNiAwIFIKL0sgMjc+PgplbmRvYmoKMjUzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0NCAwIFIKL0sgMjU0IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU1IDAgUgovUGcgMTYgMCBSCi9LIDI4Pj4K
ZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNDQgMCBSCi9L
IDI1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgxKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
NTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NyAwIFIKL1Bn
IDE2IDAgUgovSyAyOT4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjQ0IDAgUgovSyAyNTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNTkgMCBSCi9QZyAxNiAwIFIKL0sgMzA+PgplbmRvYmoKMjU5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0NCAwIFIKL0sgMjYwIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYxIDAgUgovUGcgMTYgMCBSCi9LIDMxPj4KZW5kb2JqCjI2
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNDQgMCBSCi9LIDI2MiAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg3KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNDQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjI0IDAgUgovSyBbMjQ1IDAgUiAyNDcgMCBS
IDI0OSAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NSAwIFIgMjU3IDAgUiAyNTkgMCBSIDI2MSAwIFJd
Pj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjY0IDAgUgovUGcgMTYgMCBSCi9LIDMyPj4KZW5kb2JqCjI2NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNjMgMCBSCi9LIDI2NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjcxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI2NiAwIFIKL1BnIDE2IDAgUgovSyAzMz4+CmVuZG9iagoyNjYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjYzIDAgUgovSyAyNjcgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MyldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjggMCBSCi9QZyAxNiAwIFIKL0sgMzQ+
PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MyAwIFIK
L0sgMjY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzUpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcwIDAgUgov
UGcgMTYgMCBSCi9LIDM1Pj4KZW5kb2JqCjI3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNjMgMCBSCi9LIDI3MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjc3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI3MiAwIFIKL1BnIDE2IDAgUgovSyAzNj4+CmVuZG9iagoyNzIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjYzIDAgUgovSyAyNzMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzQgMCBSCi9QZyAxNiAwIFIKL0sgMzc+PgplbmRvYmoK
Mjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MyAwIFIKL0sgMjc1IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc2IDAgUgovUGcgMTYgMCBS
Ci9LIDM4Pj4KZW5kb2JqCjI3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NjMgMCBSCi9LIDI3NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgz
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3
OCAwIFIKL1BnIDE2IDAgUgovSyAzOT4+CmVuZG9iagoyNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjYzIDAgUgovSyAyNzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyODAgMCBSCi9QZyAxNiAwIFIKL0sgNDA+PgplbmRvYmoKMjgwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MyAwIFIKL0sgMjgxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMjQgMCBSCi9LIFsyNjQgMCBSIDI2NiAwIFIgMjY4IDAg
UiAyNzAgMCBSIDI3MiAwIFIgMjc0IDAgUiAyNzYgMCBSIDI3OCAwIFIgMjgwIDAgUl0+PgplbmRv
YmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODMgMCBS
Ci9QZyAxNiAwIFIKL0sgNDE+PgplbmRvYmoKMjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI4MiAwIFIKL0sgMjg0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjg1IDAgUgovUGcgMTYgMCBSCi9LIDQyPj4KZW5kb2JqCjI4NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODIgMCBSCi9LIDI4NiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjczKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NyAwIFIKL1BnIDE2IDAgUgovSyA0Mz4+CmVuZG9i
agoyODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgyIDAgUgovSyAyODgg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODkgMCBSCi9QZyAxNiAw
IFIKL0sgNDQ+PgplbmRvYmoKMjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI4MiAwIFIKL0sgMjkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjkxIDAgUgovUGcgMTYgMCBSCi9LIDQ1Pj4KZW5kb2JqCjI5MSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyODIgMCBSCi9LIDI5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjc5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI5MyAwIFIKL1BnIDE2IDAgUgovSyA0Nj4+CmVuZG9iagoyOTMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgyIDAgUgovSyAyOTQgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTUgMCBSCi9QZyAxNiAwIFIKL0sgNDc+
PgplbmRvYmoKMjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MiAwIFIK
L0sgMjk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk3IDAgUgov
UGcgMTYgMCBSCi9LIDQ4Pj4KZW5kb2JqCjI5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyODIgMCBSCi9LIDI5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjg1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI5OSAwIFIKL1BnIDE2IDAgUgovSyA0OT4+CmVuZG9iagoyOTkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgyIDAgUgovSyAzMDAgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDIyNCAwIFIKL0sgWzI4MyAwIFIgMjg1IDAgUiAyODcgMCBSIDI4OSAw
IFIgMjkxIDAgUiAyOTMgMCBSIDI5NSAwIFIgMjk3IDAgUiAyOTkgMCBSXT4+CmVuZG9iagozMDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMiAwIFIKL1BnIDE2
IDAgUgovSyA1MD4+CmVuZG9iagozMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzAxIDAgUgovSyAzMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI3MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMDQgMCBSCi9QZyAxNiAwIFIKL0sgNTE+PgplbmRvYmoKMzA0IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMwMSAwIFIKL0sgMzA1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzA2IDAgUgovUGcgMTYgMCBSCi9LIDUyPj4KZW5kb2JqCjMwNiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMwNyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc1KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwOCAwIFIKL1BnIDE2IDAgUgovSyA1
Mz4+CmVuZG9iagozMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAxIDAg
UgovSyAzMDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTAgMCBS
Ci9QZyAxNiAwIFIKL0sgNTQ+PgplbmRvYmoKMzEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMwMSAwIFIKL0sgMzExIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzEyIDAgUgovUGcgMTYgMCBSCi9LIDU1Pj4KZW5kb2JqCjMxMiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMxMyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNCAwIFIKL1BnIDE2IDAgUgovSyA1Nj4+CmVuZG9i
agozMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAxIDAgUgovSyAzMTUg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTYgMCBSCi9QZyAxNiAw
IFIKL0sgNTc+PgplbmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDMwMSAwIFIKL0sgMzE3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
ODUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjMxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzE4IDAgUgovUGcgMTYgMCBSCi9LIDU4Pj4KZW5kb2JqCjMxOCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMxOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjg3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgMjI0IDAgUgovSyBbMzAyIDAgUiAzMDQgMCBSIDMwNiAwIFIgMzA4IDAgUiAzMTAg
MCBSIDMxMiAwIFIgMzE0IDAgUiAzMTYgMCBSIDMxOCAwIFJdPj4KZW5kb2JqCjMyMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIxIDAgUgovUGcgMTYgMCBSCi9L
IDU5Pj4KZW5kb2JqCjMyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjAg
MCBSCi9LIDMyMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcxKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyMyAw
IFIKL1BnIDE2IDAgUgovSyA2MD4+CmVuZG9iagozMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzIwIDAgUgovSyAzMjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI3MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMjUgMCBSCi9QZyAxNiAwIFIKL0sgNjE+PgplbmRvYmoKMzI1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyMCAwIFIKL0sgMzI2IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyOCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI3IDAgUgovUGcgMTYgMCBSCi9LIDYyPj4KZW5k
b2JqCjMyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjAgMCBSCi9LIDMy
OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc3KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyOSAwIFIKL1BnIDE2
IDAgUgovSyA2Mz4+CmVuZG9iagozMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzIwIDAgUgovSyAzMzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI3OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMzEgMCBSCi9QZyAxNiAwIFIKL0sgNjQ+PgplbmRvYmoKMzMxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMyMCAwIFIKL0sgMzMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzMzIDAgUgovUGcgMTYgMCBSCi9LIDY1Pj4KZW5kb2JqCjMzMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjAgMCBSCi9LIDMzNCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgzKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNSAwIFIKL1BnIDE2IDAgUgovSyA2
Nj4+CmVuZG9iagozMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzIwIDAg
UgovSyAzMzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4NSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzcgMCBS
Ci9QZyAxNiAwIFIKL0sgNjc+PgplbmRvYmoKMzM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMyMCAwIFIKL0sgMzM4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCAyMjQgMCBSCi9LIFszMjEgMCBSIDMyMyAwIFIgMzI1IDAgUiAzMjcgMCBSIDMyOSAwIFIgMzMx
IDAgUiAzMzMgMCBSIDMzNSAwIFIgMzM3IDAgUl0+PgplbmRvYmoKMzQxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDAgMCBSCi9QZyAxNiAwIFIKL0sgNjg+Pgpl
bmRvYmoKMzQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzOSAwIFIKL0sg
MzQxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzEpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQyIDAgUgovUGcg
MTYgMCBSCi9LIDY5Pj4KZW5kb2JqCjM0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMzkgMCBSCi9LIDM0MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjczKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM0NCAwIFIKL1BnIDE2IDAgUgovSyA3MD4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzM5IDAgUgovSyAzNDUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI3NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBSCi9QZyAxNiAwIFIKL0sgNzE+PgplbmRvYmoKMzQ2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzOSAwIFIKL0sgMzQ3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzcpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ4IDAgUgovUGcgMTYgMCBSCi9L
IDcyPj4KZW5kb2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzkg
MCBSCi9LIDM0OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc5KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1MCAw
IFIKL1BnIDE2IDAgUgovSyA3Mz4+CmVuZG9iagozNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzM5IDAgUgovSyAzNTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNTIgMCBSCi9QZyAxNiAwIFIKL0sgNzQ+PgplbmRvYmoKMzUyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzOSAwIFIKL0sgMzUzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU0IDAgUgovUGcgMTYgMCBSCi9LIDc1Pj4KZW5k
b2JqCjM1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzkgMCBSCi9LIDM1
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NiAwIFIKL1BnIDE2
IDAgUgovSyA3Nj4+CmVuZG9iagozNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzM5IDAgUgovSyAzNTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIyNCAw
IFIKL0sgWzM0MCAwIFIgMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzQ4IDAgUiAzNTAgMCBSIDM1
MiAwIFIgMzU0IDAgUiAzNTYgMCBSXT4+CmVuZG9iagoyMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVGFibGUKL1AgMjAgMCBSCi9QZyAxNiAwIFIKL0sgWzIyNSAwIFIgMTAgMjQ0IDAg
UiAyNjMgMCBSIDI4MiAwIFIgMzAxIDAgUiAzMjAgMCBSIDMzOSAwIFJdPj4KZW5kb2JqCjM1OSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU4IDAgUgovUGcgMTYg
MCBSCi9LIDc3Pj4KZW5kb2JqCjM1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgov
UCAyMCAwIFIKL1BnIDE2IDAgUgovSyBbMTEgMzU5IDAgUl0+PgplbmRvYmoKMzYxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjAgMCBSCi9QZyAxNiAwIFIKL0sg
Nzg+PgplbmRvYmoKMzYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBS
Ci9LIDM2MSAwIFI+PgplbmRvYmoKMzYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNjIgMCBSCi9QZyAxNiAwIFIKL0sgNzk+PgplbmRvYmoKMzY0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjIgMCBSCi9QZyAxNiAwIFIKL0sg
ODA+PgplbmRvYmoKMzYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBS
Ci9LIFszNjMgMCBSIDM2NCAwIFJdPj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY1IDAgUgovUGcgMTYgMCBSCi9LIDgxPj4KZW5kb2JqCjM2
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAzNjYgMCBSPj4K
ZW5kb2JqCjM2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY3
IDAgUgovUGcgMTYgMCBSCi9LIDgyPj4KZW5kb2JqCjM2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9QCi9QIDIwIDAgUgovSyAzNjggMCBSPj4KZW5kb2JqCjIwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0RvY3VtZW50Ci9MYW5nIChlbikKL1AgMTkgMCBSCi9LIFsyMSAwIFIg
MjMgMCBSIDI1IDAgUiAyNyAwIFIgNDAgMCBSIDQyIDAgUiA0MyAwIFIgNDUgMCBSIDEzNSAwIFIg
MTM3IDAgUiAxMzkgMCBSIDE0MSAwIFIgMTQyIDAgUiAxNDMgMCBSIDE0NSAwIFIgMTQ2IDAgUiAx
NDcgMCBSIDE0OSAwIFIgMTUwIDAgUiAxNTEgMCBSIDE1MyAwIFIgMTU0IDAgUiAxNTUgMCBSIDE1
NyAwIFIgMTU4IDAgUiAxNTkgMCBSIDE3NiAwIFIgMTc4IDAgUiAxOTkgMCBSIDIwMSAwIFIgMjAz
IDAgUiAyMDggMCBSIDIxMyAwIFIgMjE4IDAgUiAyMjAgMCBSIDIyMiAwIFIgMjI0IDAgUiAzNTgg
MCBSIDM2MCAwIFIgMzYyIDAgUiAzNjUgMCBSIDM2NyAwIFJdPj4KZW5kb2JqCjM2OSAwIG9iagpb
NDMgMCBSIDQ3IDAgUiA0OSAwIFIgNTEgMCBSIDU0IDAgUiA4NSAwIFIgMTA5IDAgUiA0NSAwIFIg
MjIgMCBSIDI0IDAgUiAyNiAwIFIgMjkgMCBSIDMwIDAgUiAzMSAwIFIgMzMgMCBSIDM0IDAgUiAz
NSAwIFIgMzYgMCBSIDM3IDAgUiAzOCAwIFIgMzkgMCBSIDQxIDAgUiA0MiAwIFIgNDQgMCBSIDQ4
IDAgUiA1MCAwIFIgNTIgMCBSIDU1IDAgUiA1OCAwIFIgNjAgMCBSIDYyIDAgUiA2NSAwIFIgNjcg
MCBSIDY5IDAgUiA3MiAwIFIgNzQgMCBSIDc2IDAgUiA3OSAwIFIgODEgMCBSIDgzIDAgUiA4NiAw
IFIgODkgMCBSIDkxIDAgUiA5MyAwIFIgOTYgMCBSIDk4IDAgUiAxMDAgMCBSIDEwMyAwIFIgMTA1
IDAgUiAxMDcgMCBSIDExMCAwIFIgMTEzIDAgUiAxMTUgMCBSIDExNyAwIFIgMTE4IDAgUiAxMTkg
MCBSIDEyMCAwIFIgMTIzIDAgUiAxMjUgMCBSIDEyNyAwIFIgMTMwIDAgUiAxMzIgMCBSIDEzNCAw
IFJdCmVuZG9iagozNzAgMCBvYmoKWzEzNSAwIFIgMTc2IDAgUiAxOTkgMCBSIDEzNiAwIFIgMTM4
IDAgUiAxNDAgMCBSIDE0MSAwIFIgMTQyIDAgUiAxNDQgMCBSIDE0NSAwIFIgMTQ2IDAgUiAxNDgg
MCBSIDE0OSAwIFIgMTUwIDAgUiAxNTIgMCBSIDE1MyAwIFIgMTU0IDAgUiAxNTYgMCBSIDE1NyAw
IFIgMTU4IDAgUiAxNjEgMCBSIDE2MiAwIFIgMTYzIDAgUiAxNjUgMCBSIDE2NiAwIFIgMTY3IDAg
UiAxNjkgMCBSIDE3MCAwIFIgMTcxIDAgUiAxNzMgMCBSIDE3NCAwIFIgMTc1IDAgUiAxNzcgMCBS
IDE4MCAwIFIgMTgxIDAgUiAxODIgMCBSIDE4NCAwIFIgMTg1IDAgUiAxODYgMCBSIDE4OCAwIFIg
MTg5IDAgUiAxOTAgMCBSIDE5MiAwIFIgMTkzIDAgUiAxOTQgMCBSIDE5NiAwIFIgMTk3IDAgUiAx
OTggMCBSIDIwMCAwIFIgMjAyIDAgUiAyMDQgMCBSIDIwNiAwIFIgMjA3IDAgUiAyMDkgMCBSIDIx
MSAwIFIgMjEyIDAgUiAyMTQgMCBSIDIxNiAwIFIgMjE3IDAgUiAyMTkgMCBSXQplbmRvYmoKMzcx
IDAgb2JqClsyMjAgMCBSIDIyNiAwIFIgMjI4IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjM0IDAgUiAy
MzYgMCBSIDIzOCAwIFIgMjQwIDAgUiAyNDIgMCBSIDIyNCAwIFIgMzU4IDAgUiAyMjEgMCBSIDIy
MyAwIFIgMjI3IDAgUiAyMjkgMCBSIDIzMSAwIFIgMjMzIDAgUiAyMzUgMCBSIDIzNyAwIFIgMjM5
IDAgUiAyNDEgMCBSIDI0MyAwIFIgMjQ2IDAgUiAyNDggMCBSIDI1MCAwIFIgMjUyIDAgUiAyNTQg
MCBSIDI1NiAwIFIgMjU4IDAgUiAyNjAgMCBSIDI2MiAwIFIgMjY1IDAgUiAyNjcgMCBSIDI2OSAw
IFIgMjcxIDAgUiAyNzMgMCBSIDI3NSAwIFIgMjc3IDAgUiAyNzkgMCBSIDI4MSAwIFIgMjg0IDAg
UiAyODYgMCBSIDI4OCAwIFIgMjkwIDAgUiAyOTIgMCBSIDI5NCAwIFIgMjk2IDAgUiAyOTggMCBS
IDMwMCAwIFIgMzAzIDAgUiAzMDUgMCBSIDMwNyAwIFIgMzA5IDAgUiAzMTEgMCBSIDMxMyAwIFIg
MzE1IDAgUiAzMTcgMCBSIDMxOSAwIFIgMzIyIDAgUiAzMjQgMCBSIDMyNiAwIFIgMzI4IDAgUiAz
MzAgMCBSIDMzMiAwIFIgMzM0IDAgUiAzMzYgMCBSIDMzOCAwIFIgMzQxIDAgUiAzNDMgMCBSIDM0
NSAwIFIgMzQ3IDAgUiAzNDkgMCBSIDM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5
IDAgUiAzNjEgMCBSIDM2MyAwIFIgMzY0IDAgUiAzNjYgMCBSIDM2OCAwIFJdCmVuZG9iagozNzIg
MCBvYmoKPDwvVHlwZSAvUGFyZW50VHJlZQovTnVtcyBbMCAzNjkgMCBSIDEgMzcwIDAgUiAyIDM3
MSAwIFJdPj4KZW5kb2JqCjM3MyAwIG9iago8PC9MaW1pdHMgWyhub2RlMDAwMDAwMzgpIChub2Rl
MDAwMDAyODcpXQovTmFtZXMgWyhub2RlMDAwMDAwMzgpIDQ3IDAgUiAobm9kZTAwMDAwMDQwKSA0
OSAwIFIgKG5vZGUwMDAwMDA0MikgNTEgMCBSIChub2RlMDAwMDAyNzEpIDIyNiAwIFIgKG5vZGUw
MDAwMDI3MykgMjI4IDAgUiAobm9kZTAwMDAwMjc1KSAyMzAgMCBSIChub2RlMDAwMDAyNzcpIDIz
MiAwIFIgKG5vZGUwMDAwMDI3OSkgMjM0IDAgUiAobm9kZTAwMDAwMjgxKSAyMzYgMCBSIChub2Rl
MDAwMDAyODMpIDIzOCAwIFIgKG5vZGUwMDAwMDI4NSkgMjQwIDAgUiAobm9kZTAwMDAwMjg3KSAy
NDIgMCBSXT4+CmVuZG9iagozNzQgMCBvYmoKPDwvS2lkcyBbMzczIDAgUl0+PgplbmRvYmoKMTkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMjAgMCBSCi9QYXJlbnRUcmVlTmV4dEtl
eSAzCi9QYXJlbnRUcmVlIDM3MiAwIFIKL0lEVHJlZSAzNzQgMCBSPj4KZW5kb2JqCjM3NSAwIG9i
ago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAxOCAwIFIKL01hcmtJbmZvIDw8L1R5cGUgL01hcmtJ
bmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAxOSAwIFIKL1ZpZXdlclByZWZlcmVu
Y2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0bGUgdHJ1ZT4+Ci9M
YW5nIChlbik+PgplbmRvYmoKMzc2IDAgb2JqCjw8L0xlbmd0aDEgNDQ2MjAKL0ZpbHRlciAvRmxh
dGVEZWNvZGUKL0xlbmd0aCAxMDg5Nj4+IHN0cmVhbQp4nO18CXRUVdbuPmefc6eabiVVlVSGGhKK
EAMkJCQQBimROYiIiEyBMBWDDJGAiAEJbTtLC42MooyNqIgRaBUMihi7laGBlmgj0mgD6q8l0j5E
DMnJ+++tBNHuXv2/tf63/rfeqm9X3XvqjufsffZ0Tt0LBADsUAUIZbfenps/Y6J1NgB5CgCGTZgx
rrzzY5ZbAEgUALZMuGdO4MY9HRQA3g2ADo2UT54xit51EYAuBYDtk8dVlIMMMgAYx1snT58fOe94
cAJA0WqANpenTBo3sc20gd0AyGgAKJoyZdI4+8upAQDS+T+v32rKjDn3Dron/UOAsUsBBtVMnzVh
3Lrp28YAODoDZJXNGHdvufeS1A4ArgBAYOa4GZNC22+6HwCNa4ryWRVzmk7BSACSbOwvnz2pfMG4
TV8AyEsB5OcAgIICtKkJEAhA4ss4CHLgXrACBR3CYLTsGxoEBRggmGj6i3G9fwICIM8Q6QB68IfZ
P+Y7jhhbrkfiy+YWOuZ18btz58c6un0PfsXc82n98eKW9Q+zG3Y4jqiTgRg1a7k2W0FrgAPwAr4G
gPhia/wIIjQBgFoURIlRyoxjwwDhlnsOjvSeCAEIXCWSS7jIWnkGOVsGpKmpqfkA4w5Gy1wxDoAL
GBiyC0AAmLkOQTa0hQIohB7QF+6AO2EqlMN9GQlXiXkV44g2kAPtzSNughK4E8bBXTA7I+EqNDU1
nf1X9NXjyS/9kkf/iNdkiTOkBNoG9Goa6j+xOnzb8MB7I4Lt2v7iZ0CXA9UwuNo2P/B6U9Pg4SyV
j6jmadUYUqpZKPOzf7Xzs3ZtSwYPD7xO2vTu1XzZ3mW92rUtuX14NQ0Zv3qNCAbbte3dy9xn3LWa
h6p5qH9ZdWDClMBj+mOZXR7TJ3Ux+qEMIw1OMhWA5MGc5jIBD4xpLhs9blhzGSEARc1ldl2ZQzL4
mssS+ACgF0yCaTAOhsFcuB3GwUyogHbQE2bBdJgIw2ASzIYKmAqzYCYEIB/aQwF0+tlZgWvnBa6d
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
xBFHHHHEEUccccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUcccfy/C+PZkf/pOsQRRxxxxBFH
HHHEEUccccQRRxxxxBFHHHHEEUccccQRRxz/b0Ay3sd2AXL+N7TAdTAKZW5kc3RyZWFtCmVuZG9i
agozNzcgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9BQUFBQUErRGVq
YVZ1U2Fucy1Cb2xkCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5
ODQKL1N0ZW1WIDkxLjc5Njg3NQovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAov
Rm9udEJCb3ggWy0xMDY5LjMzNTk0IC00MTUuMDM5MDYgMTk3NS4wOTc3IDExNzUuMjkyOTddCi9G
b250RmlsZTIgMzc2IDAgUj4+CmVuZG9iagozNzggMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERl
c2NyaXB0b3IgMzc3IDAgUgovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL1N1YnR5
cGUgL0NJREZvbnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8
L1JlZ2lzdHJ5IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9X
IFswIFs2MDAuMDk3NjYgMCAwIDM0OC4xNDQ1M10gOCBbMTAwMS45NTMxMyAwIDAgNDU3LjAzMTI1
IDQ1Ny4wMzEyNSAwIDgzNy44OTA2MyAzNzkuODgyODEgMCAzNzkuODgyODEgMzY1LjIzNDM4XSAx
OSAyNCA2OTUuODAwNzggMzQgWzU4MC4wNzgxMyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4
NjcyIDgzMC4wNzgxMyA2ODMuMTA1NDcgNjgzLjEwNTQ3IDgyMC44MDA3OCAwIDAgMCA3NzQuOTAy
MzQgNjM3LjIwNzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4NTAu
MDk3NjYgNzcwLjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDAgMTEwMy4wMjcz
NF0gNjggWzY3NC44MDQ2OSA3MTUuODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2NzguMjIyNjYg
NDM1LjA1ODU5IDcxNS44MjAzMSA3MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2IDM0Mi43
NzM0NCAxMDQxLjk5MjE5IDcxMS45MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkzLjE2NDA2
IDU5NS4yMTQ4NCA0NzguMDI3MzQgNzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMgNjQ1LjAx
OTUzIDY1MS44NTU0NyA1ODIuMDMxMjVdIDMyMjkgWzgzNy44OTA2M10gNTAzNyBbODEwLjA1ODU5
IDc0MS4yMTA5NF1dCi9EVyAwPj4KZW5kb2JqCjM3OSAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVj
b2RlCi9MZW5ndGggMzQyPj4gc3RyZWFtCnicXZLLboMwEEX3/govk0XkB5CHhCwRCBKLPlSaDyBm
oEjFWMZZ8PcVnjSVugB0hnu5M4xZXhWVGTxl727SNXjaDaZ1ME93p4HeoB8MEZK2g/YPCnc9Npaw
vCrqZfYwVqabSJpSyj6gH2bvFrrJ2ukGW8LeXAtuMD3dXPN6S1h9t/YbRjCecqIUbaEjLH9p7Gsz
AmXBtqtaMH7wy+6a13+Kz8UClYEFdqOnFmbbaHCN6YGknHOuaFqWZakImPbf+z26bp3+alxQR4qm
nEuuAh2RkkACKUKSEqkMFGWBksNK+alQNJVSyJD5+PrpN+uvtXMw8RxTjph5wWKJxTNGi0Bij8UL
dhAjYXQssIj2CHuN0R6jMsagPSpjVCY48R6VSYLFIjwOUpFURNlKIspWQ3nm/DEVzrH+1HX5z43p
u3NgfDghYUvrfgYDz0NkJ7u61usHv92r3QplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlw
ZSAvRm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xk
Ci9FbmNvZGluZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFszNzggMCBSXQovVG9Vbmlj
b2RlIDM3OSAwIFI+PgplbmRvYmoKMzgwIDAgb2JqCjw8L0xlbmd0aDEgNDc1OTIKL0ZpbHRlciAv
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
CVHOZCHMLuF2PRr+GuhJ43+/BP5h0pp//F9F8nZ4WLoJluMMeJ/EQi2JhV3ivHQQzuA1sAOfhwK8
Bs7iAwAsFMpYKHzGQqGShUIVC4UCFgo7WCisZ6Gwl4WCcQd8QKyKDUC00/1+bDHY2VI4xiqhSEqB
Y8wKx+h2OCZlQJFE4Rj+hXh1VLJhcIwugGPSBTjG/HBMGgdF9JRYrwHA1sMx5oIyer6jjZ2FA6JN
+Wsx1/tfg16AYuaCw7QQHmYueJi2wsP4Y0gVx8wBh3EWvIOzOs7S5wLHchMcFufpF8b7D4v3kTFw
mPaCecQLA5kD9tMGuElaAxNpAwwRxzRDxCz/PhQQ8cG/xo2y7ILon/+d+/3fgnQQhf9P3j+IIIII
IogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCC+Pfx
r76nEEQQQQTxvwsKUHv9C68T+/9pvoIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIfx9sJaQy
LfCSGyD1fwFE+C16CmVuZHN0cmVhbQplbmRvYmoKMzgxIDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNj
cmlwdG9yCi9Gb250TmFtZSAvQkFBQUFBK0RlamFWdVNhbnMKL0ZsYWdzIDQKL0FzY2VudCA5Mjgu
MjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYgNDUuODk4NDM4Ci9DYXBIZWlnaHQgMzU4
LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBbLTEwMjAuNTA3ODEgLTQ2Mi44OTA2MyAx
NzkzLjQ1NyAxMjMyLjQyMTg4XQovRm9udEZpbGUyIDM4MCAwIFI+PgplbmRvYmoKMzgyIDAgb2Jq
Cjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDM4MSAwIFIKL0Jhc2VGb250IC9CQUFBQUEr
RGVqYVZ1U2FucwovU3VidHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkK
L0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQov
U3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2NiAwIDAgMzE3Ljg3MTA5XSA4IFs5NTAuMTk1
MzEgNzc5Ljc4NTE2IDI3NC45MDIzNCAzOTAuMTM2NzIgMzkwLjEzNjcyIDAgODM3Ljg5MDYzIDMx
Ny44NzEwOSAzNjAuODM5ODQgMzE3Ljg3MTA5IDMzNi45MTQwNl0gMTkgMjcgNjM2LjIzMDQ3IDI5
IFszMzYuOTE0MDYgMCAwIDgzNy44OTA2MyAwIDAgMCA2ODQuMDgyMDMgNjg2LjAzNTE2IDY5OC4y
NDIxOSA3NzAuMDE5NTMgNjMxLjgzNTk0IDU3NS4xOTUzMSA3NzQuOTAyMzQgNzUxLjk1MzEzIDI5
NC45MjE4OCAyOTQuOTIxODggNjU1Ljc2MTcyIDU1Ny4xMjg5MSA4NjIuNzkyOTcgNzQ4LjA0Njg4
IDc4Ny4xMDkzOCA2MDMuMDI3MzQgMCA2OTQuODI0MjIgNjM0Ljc2NTYzIDYxMC44Mzk4NCA3MzEu
OTMzNTkgNjg0LjA4MjAzIDk4OC43Njk1M10gNjggWzYxMi43OTI5NyA2MzQuNzY1NjMgNTQ5Ljgw
NDY5IDYzNC43NjU2MyA2MTUuMjM0MzggMzUyLjA1MDc4IDYzNC43NjU2MyA2MzMuNzg5MDYgMjc3
LjgzMjAzIDI3Ny44MzIwMyA1NzkuMTAxNTYgMjc3LjgzMjAzIDk3NC4xMjEwOSA2MzMuNzg5MDYg
NjExLjgxNjQxIDYzNC43NjU2MyA2MzQuNzY1NjMgNDExLjEzMjgxIDUyMC45OTYwOSAzOTIuMDg5
ODQgNjMzLjc4OTA2IDU5MS43OTY4OCA4MTcuODcxMDkgNTkxLjc5Njg4IDU5MS43OTY4OCA1MjQu
OTAyMzRdIDExNSBbODM3Ljg5MDYzXSAxMjEgWzMxNy44NzEwOV0gMTUzIDMyMjkgODM3Ljg5MDYz
IDUwNDEgWzY4OC45NjQ4NCA2MjkuODgyODEgNjI5Ljg4MjgxIDk2Ni43OTY4OF1dCi9EVyAxMDAw
Pj4KZW5kb2JqCjM4MyAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMzMxPj4g
c3RyZWFtCnicXZLLboMwEEX3/govm0XkByEJEkIKUCQWfag0H0BgoEjFIOMs+PvKM3lIXYB17Ln2
wYPIyrw0g+Pi005NBY53g2ktLNPVNsAv0A+GKc3boXE3wncz1jMTWZlX6+JgLE03sTjmXHxBPyzO
rvzl1E4X2DDxYVuwg+n5yzmrNkxU13n+hRGM45IlCW+hYyJ7q+f3egQuMLYtWzBucOv2nFXPiu91
Bq6RFdk0UwvLXDdga9MDi6WUMuFxURRFwsC0/9aPlLp0zU9tsTpIeCylloknlSMFJyQtiXKkfYp0
ipAOlEsVUUR0QIqIcqQs8ntqrTT63E7e3z2e2kcMyYx8QtxJviIpOlqnpLUjLTLYkUEQ3s39EGqc
3FFlSF+195UqSFXC/eDXilTKmxaJ+BvznX20o7laC8Zh+7EF/vIHA48/ZJ5mn/LPHxSEpOMKZW5k
c3RyZWFtCmVuZG9iago1IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNl
Rm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50
Rm9udHMgWzM4MiAwIFJdCi9Ub1VuaWNvZGUgMzgzIDAgUj4+CmVuZG9iagp4cmVmCjAgMzg0CjAw
MDAwMDAwMDAgNjU1MzUgZiAKMDAwMDAwMDAxNSAwMDAwMCBuIAowMDAwMTE5MTM2IDAwMDAwIG4g
CjAwMDAwMDAyODcgMDAwMDAgbiAKMDAwMDE3MjE4MyAwMDAwMCBuIAowMDAwMTg3MjAyIDAwMDAw
IG4gCjAwMDAwMDA2OTIgMDAwMDAgbiAKMDAwMDAwMDMyNCAwMDAwMCBuIAowMDAwMDExMjMxIDAw
MDAwIG4gCjAwMDAxMTkzOTkgMDAwMDAgbiAKMDAwMDAxODgxMCAwMDAwMCBuIAowMDAwMDE4ODg3
IDAwMDAwIG4gCjAwMDAwMTg5NjYgMDAwMDAgbiAKMDAwMDA0NzM0MyAwMDAwMCBuIAowMDAwMDcy
NDQ2IDAwMDAwIG4gCjAwMDAwOTgzODMgMDAwMDAgbiAKMDAwMDExOTcxMyAwMDAwMCBuIAowMDAw
MTE0MTQyIDAwMDAwIG4gCjAwMDAxMTk5NTUgMDAwMDAgbiAKMDAwMDE1OTM2OSAwMDAwMCBuIAow
MDAwMTU2ODQ3IDAwMDAwIG4gCjAwMDAxMjAxMDEgMDAwMDAgbiAKMDAwMDEyMDAyNCAwMDAwMCBu
IAowMDAwMTIwMjQzIDAwMDAwIG4gCjAwMDAxMjAxNjYgMDAwMDAgbiAKMDAwMDEyMDM5MyAwMDAw
MCBuIAowMDAwMTIwMzE1IDAwMDAwIG4gCjAwMDAxMjE0MTUgMDAwMDAgbiAKMDAwMDEyMDY4NSAw
MDAwMCBuIAowMDAwMTIwNDU3IDAwMDAwIG4gCjAwMDAxMjA1MjkgMDAwMDAgbiAKMDAwMDEyMDYw
NyAwMDAwMCBuIAowMDAwMTIxMzA2IDAwMDAwIG4gCjAwMDAxMjA3NjYgMDAwMDAgbiAKMDAwMDEy
MDgzOCAwMDAwMCBuIAowMDAwMTIwOTE2IDAwMDAwIG4gCjAwMDAxMjA5OTQgMDAwMDAgbiAKMDAw
MDEyMTA3MiAwMDAwMCBuIAowMDAwMTIxMTUwIDAwMDAwIG4gCjAwMDAxMjEyMjggMDAwMDAgbiAK
MDAwMDEyMTYwNSAwMDAwMCBuIAowMDAwMTIxNTI3IDAwMDAwIG4gCjAwMDAxMjE2NjkgMDAwMDAg
biAKMDAwMDEyMTg0NiAwMDAwMCBuIAowMDAwMTIxNzY4IDAwMDAwIG4gCjAwMDAxMzIwMzggMDAw
MDAgbiAKMDAwMDEyMjcwNSAwMDAwMCBuIAowMDAwMTIyMDAzIDAwMDAwIG4gCjAwMDAxMjE5MjUg
MDAwMDAgbiAKMDAwMDEyMjI2MyAwMDAwMCBuIAowMDAwMTIyMTg1IDAwMDAwIG4gCjAwMDAxMjI1
MjMgMDAwMDAgbiAKMDAwMDEyMjQ0NSAwMDAwMCBuIAowMDAwMTIzMDM4IDAwMDAwIG4gCjAwMDAx
MjI4NjQgMDAwMDAgbiAKMDAwMDEyMjc4NiAwMDAwMCBuIAowMDAwMTIzODE3IDAwMDAwIG4gCjAw
MDAxMjMxODEgMDAwMDAgbiAKMDAwMDEyMzEwMyAwMDAwMCBuIAowMDAwMTIzNDE5IDAwMDAwIG4g
CjAwMDAxMjMzNDEgMDAwMDAgbiAKMDAwMDEyMzY1NyAwMDAwMCBuIAowMDAwMTIzNTc5IDAwMDAw
IG4gCjAwMDAxMjQ2MTIgMDAwMDAgbiAKMDAwMDEyMzk3NiAwMDAwMCBuIAowMDAwMTIzODk4IDAw
MDAwIG4gCjAwMDAxMjQyMTQgMDAwMDAgbiAKMDAwMDEyNDEzNiAwMDAwMCBuIAowMDAwMTI0NDUy
IDAwMDAwIG4gCjAwMDAxMjQzNzQgMDAwMDAgbiAKMDAwMDEyNTQwNyAwMDAwMCBuIAowMDAwMTI0
NzcxIDAwMDAwIG4gCjAwMDAxMjQ2OTMgMDAwMDAgbiAKMDAwMDEyNTAwOSAwMDAwMCBuIAowMDAw
MTI0OTMxIDAwMDAwIG4gCjAwMDAxMjUyNDcgMDAwMDAgbiAKMDAwMDEyNTE2OSAwMDAwMCBuIAow
MDAwMTI2MjAyIDAwMDAwIG4gCjAwMDAxMjU1NjYgMDAwMDAgbiAKMDAwMDEyNTQ4OCAwMDAwMCBu
IAowMDAwMTI1ODA0IDAwMDAwIG4gCjAwMDAxMjU3MjYgMDAwMDAgbiAKMDAwMDEyNjA0MiAwMDAw
MCBuIAowMDAwMTI1OTY0IDAwMDAwIG4gCjAwMDAxMjY1MzUgMDAwMDAgbiAKMDAwMDEyNjM2MSAw
MDAwMCBuIAowMDAwMTI2MjgzIDAwMDAwIG4gCjAwMDAxMjczMTQgMDAwMDAgbiAKMDAwMDEyNjY3
OCAwMDAwMCBuIAowMDAwMTI2NjAwIDAwMDAwIG4gCjAwMDAxMjY5MTYgMDAwMDAgbiAKMDAwMDEy
NjgzOCAwMDAwMCBuIAowMDAwMTI3MTU0IDAwMDAwIG4gCjAwMDAxMjcwNzYgMDAwMDAgbiAKMDAw
MDEyODExMSAwMDAwMCBuIAowMDAwMTI3NDczIDAwMDAwIG4gCjAwMDAxMjczOTUgMDAwMDAgbiAK
MDAwMDEyNzcxMSAwMDAwMCBuIAowMDAwMTI3NjMzIDAwMDAwIG4gCjAwMDAxMjc5NTAgMDAwMDAg
biAKMDAwMDEyNzg3MSAwMDAwMCBuIAowMDAwMTI4OTIxIDAwMDAwIG4gCjAwMDAxMjgyNzIgMDAw
MDAgbiAKMDAwMDEyODE5MiAwMDAwMCBuIAowMDAwMTI4NTE1IDAwMDAwIG4gCjAwMDAxMjg0MzUg
MDAwMDAgbiAKMDAwMDEyODc1OCAwMDAwMCBuIAowMDAwMTI4Njc4IDAwMDAwIG4gCjAwMDAxMjky
NjMgMDAwMDAgbiAKMDAwMDEyOTA4NiAwMDAwMCBuIAowMDAwMTI5MDA2IDAwMDAwIG4gCjAwMDAx
MzAzMjUgMDAwMDAgbiAKMDAwMDEyOTQxMCAwMDAwMCBuIAowMDAwMTI5MzMwIDAwMDAwIG4gCjAw
MDAxMjk2NTMgMDAwMDAgbiAKMDAwMDEyOTU3MyAwMDAwMCBuIAowMDAwMTMwMTM2IDAwMDAwIG4g
CjAwMDAxMjk4MTYgMDAwMDAgbiAKMDAwMDEyOTg5NiAwMDAwMCBuIAowMDAwMTI5OTc2IDAwMDAw
IG4gCjAwMDAxMzAwNTYgMDAwMDAgbiAKMDAwMDEzMTEzOSAwMDAwMCBuIAowMDAwMTMwNDkwIDAw
MDAwIG4gCjAwMDAxMzA0MTAgMDAwMDAgbiAKMDAwMDEzMDczMyAwMDAwMCBuIAowMDAwMTMwNjUz
IDAwMDAwIG4gCjAwMDAxMzA5NzYgMDAwMDAgbiAKMDAwMDEzMDg5NiAwMDAwMCBuIAowMDAwMTMx
OTUzIDAwMDAwIG4gCjAwMDAxMzEzMDQgMDAwMDAgbiAKMDAwMDEzMTIyNCAwMDAwMCBuIAowMDAw
MTMxNTQ3IDAwMDAwIG4gCjAwMDAxMzE0NjcgMDAwMDAgbiAKMDAwMDEzMTc5MCAwMDAwMCBuIAow
MDAwMTMxNzEwIDAwMDAwIG4gCjAwMDAxMzIyOTUgMDAwMDAgbiAKMDAwMDEzMjIxNiAwMDAwMCBu
IAowMDAwMTMyNDU1IDAwMDAwIG4gCjAwMDAxMzIzNzYgMDAwMDAgbiAKMDAwMDEzMjYwMCAwMDAw
MCBuIAowMDAwMTMyNTIxIDAwMDAwIG4gCjAwMDAxMzI2NzQgMDAwMDAgbiAKMDAwMDEzMjc1MiAw
MDAwMCBuIAowMDAwMTMyOTA5IDAwMDAwIG4gCjAwMDAxMzI4MzAgMDAwMDAgbiAKMDAwMDEzMjk4
MyAwMDAwMCBuIAowMDAwMTMzMDYxIDAwMDAwIG4gCjAwMDAxMzMyMjAgMDAwMDAgbiAKMDAwMDEz
MzE0MCAwMDAwMCBuIAowMDAwMTMzMjk0IDAwMDAwIG4gCjAwMDAxMzMzNzMgMDAwMDAgbiAKMDAw
MDEzMzUzMiAwMDAwMCBuIAowMDAwMTMzNDUyIDAwMDAwIG4gCjAwMDAxMzM2MDYgMDAwMDAgbiAK
MDAwMDEzMzY4NSAwMDAwMCBuIAowMDAwMTMzODQ0IDAwMDAwIG4gCjAwMDAxMzM3NjQgMDAwMDAg
biAKMDAwMDEzMzkxOCAwMDAwMCBuIAowMDAwMTMzOTk3IDAwMDAwIG4gCjAwMDAxMzUzNTYgMDAw
MDAgbiAKMDAwMDEzNDMxMCAwMDAwMCBuIAowMDAwMTM0MDc2IDAwMDAwIG4gCjAwMDAxMzQxNTAg
MDAwMDAgbiAKMDAwMDEzNDIzMCAwMDAwMCBuIAowMDAwMTM0NjMwIDAwMDAwIG4gCjAwMDAxMzQz
OTYgMDAwMDAgbiAKMDAwMDEzNDQ3MCAwMDAwMCBuIAowMDAwMTM0NTUwIDAwMDAwIG4gCjAwMDAx
MzQ5NTAgMDAwMDAgbiAKMDAwMDEzNDcxNiAwMDAwMCBuIAowMDAwMTM0NzkwIDAwMDAwIG4gCjAw
MDAxMzQ4NzAgMDAwMDAgbiAKMDAwMDEzNTI3MCAwMDAwMCBuIAowMDAwMTM1MDM2IDAwMDAwIG4g
CjAwMDAxMzUxMTAgMDAwMDAgbiAKMDAwMDEzNTE5MCAwMDAwMCBuIAowMDAwMTM1NTY3IDAwMDAw
IG4gCjAwMDAxMzU0ODcgMDAwMDAgbiAKMDAwMDEzNzI0OCAwMDAwMCBuIAowMDAwMTM1ODgyIDAw
MDAwIG4gCjAwMDAxMzU2NDggMDAwMDAgbiAKMDAwMDEzNTcyMiAwMDAwMCBuIAowMDAwMTM1ODAy
IDAwMDAwIG4gCjAwMDAxMzYyMDIgMDAwMDAgbiAKMDAwMDEzNTk2OCAwMDAwMCBuIAowMDAwMTM2
MDQyIDAwMDAwIG4gCjAwMDAxMzYxMjIgMDAwMDAgbiAKMDAwMDEzNjUyMiAwMDAwMCBuIAowMDAw
MTM2Mjg4IDAwMDAwIG4gCjAwMDAxMzYzNjIgMDAwMDAgbiAKMDAwMDEzNjQ0MiAwMDAwMCBuIAow
MDAwMTM2ODQyIDAwMDAwIG4gCjAwMDAxMzY2MDggMDAwMDAgbiAKMDAwMDEzNjY4MiAwMDAwMCBu
IAowMDAwMTM2NzYyIDAwMDAwIG4gCjAwMDAxMzcxNjIgMDAwMDAgbiAKMDAwMDEzNjkyOCAwMDAw
MCBuIAowMDAwMTM3MDAyIDAwMDAwIG4gCjAwMDAxMzcwODIgMDAwMDAgbiAKMDAwMDEzNzQ2NyAw
MDAwMCBuIAowMDAwMTM3Mzg3IDAwMDAwIG4gCjAwMDAxMzc2MjggMDAwMDAgbiAKMDAwMDEzNzU0
OCAwMDAwMCBuIAowMDAwMTM4MDE0IDAwMDAwIG4gCjAwMDAxMzc2OTQgMDAwMDAgbiAKMDAwMDEz
NzkzMSAwMDAwMCBuIAowMDAwMTM3NzcxIDAwMDAwIG4gCjAwMDAxMzc4NTEgMDAwMDAgbiAKMDAw
MDEzODQxNSAwMDAwMCBuIAowMDAwMTM4MDk1IDAwMDAwIG4gCjAwMDAxMzgzMzIgMDAwMDAgbiAK
MDAwMDEzODE3MiAwMDAwMCBuIAowMDAwMTM4MjUyIDAwMDAwIG4gCjAwMDAxMzg4MTYgMDAwMDAg
biAKMDAwMDEzODQ5NiAwMDAwMCBuIAowMDAwMTM4NzMzIDAwMDAwIG4gCjAwMDAxMzg1NzMgMDAw
MDAgbiAKMDAwMDEzODY1MyAwMDAwMCBuIAowMDAwMTM4OTc3IDAwMDAwIG4gCjAwMDAxMzg4OTcg
MDAwMDAgbiAKMDAwMDEzOTEyNCAwMDAwMCBuIAowMDAwMTM5MDQzIDAwMDAwIG4gCjAwMDAxMzky
ODcgMDAwMDAgbiAKMDAwMDEzOTIwNiAwMDAwMCBuIAowMDAwMTU1ODcwIDAwMDAwIG4gCjAwMDAx
NDE3NTYgMDAwMDAgbiAKMDAwMDEzOTQzNCAwMDAwMCBuIAowMDAwMTM5MzUzIDAwMDAwIG4gCjAw
MDAxMzk3MDEgMDAwMDAgbiAKMDAwMDEzOTYyMCAwMDAwMCBuIAowMDAwMTM5OTY4IDAwMDAwIG4g
CjAwMDAxMzk4ODcgMDAwMDAgbiAKMDAwMDE0MDIzNSAwMDAwMCBuIAowMDAwMTQwMTU0IDAwMDAw
IG4gCjAwMDAxNDA1MDIgMDAwMDAgbiAKMDAwMDE0MDQyMSAwMDAwMCBuIAowMDAwMTQwNzY5IDAw
MDAwIG4gCjAwMDAxNDA2ODggMDAwMDAgbiAKMDAwMDE0MTAzNiAwMDAwMCBuIAowMDAwMTQwOTU1
IDAwMDAwIG4gCjAwMDAxNDEzMDMgMDAwMDAgbiAKMDAwMDE0MTIyMiAwMDAwMCBuIAowMDAwMTQx
NTcwIDAwMDAwIG4gCjAwMDAxNDE0ODkgMDAwMDAgbiAKMDAwMDE0NDA4NiAwMDAwMCBuIAowMDAw
MTQxOTcxIDAwMDAwIG4gCjAwMDAxNDE4OTAgMDAwMDAgbiAKMDAwMDE0MjIxNSAwMDAwMCBuIAow
MDAwMTQyMTM0IDAwMDAwIG4gCjAwMDAxNDI0NTkgMDAwMDAgbiAKMDAwMDE0MjM3OCAwMDAwMCBu
IAowMDAwMTQyNzAzIDAwMDAwIG4gCjAwMDAxNDI2MjIgMDAwMDAgbiAKMDAwMDE0Mjk0NyAwMDAw
MCBuIAowMDAwMTQyODY2IDAwMDAwIG4gCjAwMDAxNDMxOTEgMDAwMDAgbiAKMDAwMDE0MzExMCAw
MDAwMCBuIAowMDAwMTQzNDM1IDAwMDAwIG4gCjAwMDAxNDMzNTQgMDAwMDAgbiAKMDAwMDE0MzY3
OSAwMDAwMCBuIAowMDAwMTQzNTk4IDAwMDAwIG4gCjAwMDAxNDM5MjMgMDAwMDAgbiAKMDAwMDE0
Mzg0MiAwMDAwMCBuIAowMDAwMTQ2NDE2IDAwMDAwIG4gCjAwMDAxNDQzMDEgMDAwMDAgbiAKMDAw
MDE0NDIyMCAwMDAwMCBuIAowMDAwMTQ0NTQ1IDAwMDAwIG4gCjAwMDAxNDQ0NjQgMDAwMDAgbiAK
MDAwMDE0NDc4OSAwMDAwMCBuIAowMDAwMTQ0NzA4IDAwMDAwIG4gCjAwMDAxNDUwMzMgMDAwMDAg
biAKMDAwMDE0NDk1MiAwMDAwMCBuIAowMDAwMTQ1Mjc3IDAwMDAwIG4gCjAwMDAxNDUxOTYgMDAw
MDAgbiAKMDAwMDE0NTUyMSAwMDAwMCBuIAowMDAwMTQ1NDQwIDAwMDAwIG4gCjAwMDAxNDU3NjUg
MDAwMDAgbiAKMDAwMDE0NTY4NCAwMDAwMCBuIAowMDAwMTQ2MDA5IDAwMDAwIG4gCjAwMDAxNDU5
MjggMDAwMDAgbiAKMDAwMDE0NjI1MyAwMDAwMCBuIAowMDAwMTQ2MTcyIDAwMDAwIG4gCjAwMDAx
NDg3NDYgMDAwMDAgbiAKMDAwMDE0NjYzMSAwMDAwMCBuIAowMDAwMTQ2NTUwIDAwMDAwIG4gCjAw
MDAxNDY4NzUgMDAwMDAgbiAKMDAwMDE0Njc5NCAwMDAwMCBuIAowMDAwMTQ3MTE5IDAwMDAwIG4g
CjAwMDAxNDcwMzggMDAwMDAgbiAKMDAwMDE0NzM2MyAwMDAwMCBuIAowMDAwMTQ3MjgyIDAwMDAw
IG4gCjAwMDAxNDc2MDcgMDAwMDAgbiAKMDAwMDE0NzUyNiAwMDAwMCBuIAowMDAwMTQ3ODUxIDAw
MDAwIG4gCjAwMDAxNDc3NzAgMDAwMDAgbiAKMDAwMDE0ODA5NSAwMDAwMCBuIAowMDAwMTQ4MDE0
IDAwMDAwIG4gCjAwMDAxNDgzMzkgMDAwMDAgbiAKMDAwMDE0ODI1OCAwMDAwMCBuIAowMDAwMTQ4
NTgzIDAwMDAwIG4gCjAwMDAxNDg1MDIgMDAwMDAgbiAKMDAwMDE1MTA3NiAwMDAwMCBuIAowMDAw
MTQ4OTYxIDAwMDAwIG4gCjAwMDAxNDg4ODAgMDAwMDAgbiAKMDAwMDE0OTIwNSAwMDAwMCBuIAow
MDAwMTQ5MTI0IDAwMDAwIG4gCjAwMDAxNDk0NDkgMDAwMDAgbiAKMDAwMDE0OTM2OCAwMDAwMCBu
IAowMDAwMTQ5NjkzIDAwMDAwIG4gCjAwMDAxNDk2MTIgMDAwMDAgbiAKMDAwMDE0OTkzNyAwMDAw
MCBuIAowMDAwMTQ5ODU2IDAwMDAwIG4gCjAwMDAxNTAxODEgMDAwMDAgbiAKMDAwMDE1MDEwMCAw
MDAwMCBuIAowMDAwMTUwNDI1IDAwMDAwIG4gCjAwMDAxNTAzNDQgMDAwMDAgbiAKMDAwMDE1MDY2
OSAwMDAwMCBuIAowMDAwMTUwNTg4IDAwMDAwIG4gCjAwMDAxNTA5MTMgMDAwMDAgbiAKMDAwMDE1
MDgzMiAwMDAwMCBuIAowMDAwMTUzNDA2IDAwMDAwIG4gCjAwMDAxNTEyOTEgMDAwMDAgbiAKMDAw
MDE1MTIxMCAwMDAwMCBuIAowMDAwMTUxNTM1IDAwMDAwIG4gCjAwMDAxNTE0NTQgMDAwMDAgbiAK
MDAwMDE1MTc3OSAwMDAwMCBuIAowMDAwMTUxNjk4IDAwMDAwIG4gCjAwMDAxNTIwMjMgMDAwMDAg
biAKMDAwMDE1MTk0MiAwMDAwMCBuIAowMDAwMTUyMjY3IDAwMDAwIG4gCjAwMDAxNTIxODYgMDAw
MDAgbiAKMDAwMDE1MjUxMSAwMDAwMCBuIAowMDAwMTUyNDMwIDAwMDAwIG4gCjAwMDAxNTI3NTUg
MDAwMDAgbiAKMDAwMDE1MjY3NCAwMDAwMCBuIAowMDAwMTUyOTk5IDAwMDAwIG4gCjAwMDAxNTI5
MTggMDAwMDAgbiAKMDAwMDE1MzI0MyAwMDAwMCBuIAowMDAwMTUzMTYyIDAwMDAwIG4gCjAwMDAx
NTU3MzYgMDAwMDAgbiAKMDAwMDE1MzYyMSAwMDAwMCBuIAowMDAwMTUzNTQwIDAwMDAwIG4gCjAw
MDAxNTM4NjUgMDAwMDAgbiAKMDAwMDE1Mzc4NCAwMDAwMCBuIAowMDAwMTU0MTA5IDAwMDAwIG4g
CjAwMDAxNTQwMjggMDAwMDAgbiAKMDAwMDE1NDM1MyAwMDAwMCBuIAowMDAwMTU0MjcyIDAwMDAw
IG4gCjAwMDAxNTQ1OTcgMDAwMDAgbiAKMDAwMDE1NDUxNiAwMDAwMCBuIAowMDAwMTU0ODQxIDAw
MDAwIG4gCjAwMDAxNTQ3NjAgMDAwMDAgbiAKMDAwMDE1NTA4NSAwMDAwMCBuIAowMDAwMTU1MDA0
IDAwMDAwIG4gCjAwMDAxNTUzMjkgMDAwMDAgbiAKMDAwMDE1NTI0OCAwMDAwMCBuIAowMDAwMTU1
NTczIDAwMDAwIG4gCjAwMDAxNTU0OTIgMDAwMDAgbiAKMDAwMDE1NjA4NSAwMDAwMCBuIAowMDAw
MTU2MDA0IDAwMDAwIG4gCjAwMDAxNTYyNDkgMDAwMDAgbiAKMDAwMDE1NjE2OCAwMDAwMCBuIAow
MDAwMTU2NDc3IDAwMDAwIG4gCjAwMDAxNTYzMTUgMDAwMDAgbiAKMDAwMDE1NjM5NiAwMDAwMCBu
IAowMDAwMTU2NjM0IDAwMDAwIG4gCjAwMDAxNTY1NTMgMDAwMDAgbiAKMDAwMDE1Njc4MSAwMDAw
MCBuIAowMDAwMTU2NzAwIDAwMDAwIG4gCjAwMDAxNTcyNTIgMDAwMDAgbiAKMDAwMDE1NzczMCAw
MDAwMCBuIAowMDAwMTU4MjI5IDAwMDAwIG4gCjAwMDAxNTg5MTIgMDAwMDAgbiAKMDAwMDE1ODk4
OSAwMDAwMCBuIAowMDAwMTU5MzMyIDAwMDAwIG4gCjAwMDAxNTk0NzggMDAwMDAgbiAKMDAwMDE1
OTY3NSAwMDAwMCBuIAowMDAwMTcwNjYwIDAwMDAwIG4gCjAwMDAxNzA5MTIgMDAwMDAgbiAKMDAw
MDE3MTc2OSAwMDAwMCBuIAowMDAwMTcyMzMyIDAwMDAwIG4gCjAwMDAxODU1NjUgMDAwMDAgbiAK
MDAwMDE4NTgxMSAwMDAwMCBuIAowMDAwMTg2Nzk5IDAwMDAwIG4gCnRyYWlsZXIKPDwvU2l6ZSAz
ODQKL1Jvb3QgMzc1IDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJlZgoxODczNDYKJSVFT0YK
endef

export RICOCHET3K_CPP

define RICOCHET3K_CONFIGURE_CMDS
	mkdir -p $(@D)/ricochet3k
	printf '%s\n' "$$RICOCHET3K_CPP" > $(@D)/ricochet3k/Ricochet3k.cpp
endef

define RICOCHET3K_BUILD_CMDS
	$(TARGET_CXX) $(TARGET_CXXFLAGS) -O3 -fno-math-errno -fno-trapping-math -std=c++14 -fPIC -shared -fvisibility=hidden \
		-I$(@D)/distrho/src/lv2 $(@D)/ricochet3k/Ricochet3k.cpp \
		-o $(@D)/ricochet3k/ricochet3k.so $(TARGET_LDFLAGS) -lm
endef

define RICOCHET3K_INSTALL_TARGET_CMDS
	mkdir -p $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui
	cp $(@D)/ricochet3k/ricochet3k.so $($(PKG)_PKGDIR)/ricochet3k.lv2/
	$(file >$(@D)/.m.ttl,$(RICOCHET3K_MANIFEST_TTL))
	cp $(@D)/.m.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/manifest.ttl
	$(file >$(@D)/.pr.ttl,$(RICOCHET3K_PRESETS_TTL))
	cp $(@D)/.pr.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/presets.ttl
	$(file >$(@D)/.p.ttl,$(RICOCHET3K_PLUGIN_TTL))
	cp $(@D)/.p.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/ricochet3k.ttl
	$(file >$(@D)/.g.ttl,$(RICOCHET3K_MODGUI_TTL))
	cp $(@D)/.g.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui.ttl
	$(file >$(@D)/.g.html,$(RICOCHET3K_MODGUI_HTML))
	cp $(@D)/.g.html $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/icon-ricochet3k.html
	$(file >$(@D)/.g.css,$(RICOCHET3K_MODGUI_CSS))
	cp $(@D)/.g.css $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/stylesheet-ricochet3k.css
	$(file >$(@D)/.g.js,$(RICOCHET3K_MODGUI_JS))
	cp $(@D)/.g.js $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/script-ricochet3k.js
	$(file >$(@D)/.s.b64,$(RICOCHET3K_SCREENSHOT_B64))
	base64 -d $(@D)/.s.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/screenshot-ricochet3k.png
	$(file >$(@D)/.t.b64,$(RICOCHET3K_THUMBNAIL_B64))
	base64 -d $(@D)/.t.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/thumbnail-ricochet3k.png
	$(file >$(@D)/.k.b64,$(RICOCHET3K_KNOB_B64))
	base64 -d $(@D)/.k.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-knob.png
	$(file >$(@D)/.f.b64,$(RICOCHET3K_FS_B64))
	base64 -d $(@D)/.f.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-fs.png
	$(file >$(@D)/.man.b64,$(RICOCHET3K_MANUAL_B64))
	base64 -d $(@D)/.man.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/manual.pdf
endef

$(eval $(generic-package))
