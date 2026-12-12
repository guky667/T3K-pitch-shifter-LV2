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
constexpr int kMaxSt = 24, kHistCells = 50, kHistSkip = 5, kSubBlock = 16, kDefWin = 1;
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
// One shifted voice: its own read heads, splice search and crossfade. The ring
// buffers, onset detector and Tone crossover are shared by both voices.
struct Voice {
  double ratio = 1, rA = 0, rB = 0, fadeNcc = 1;
  double fadeC = 1, fadeS = 0, fadeDC = 1, fadeDS = 0;
  float fadeNccF = 1.0f; bool normFade = false;
  int fadeLeft = 0;
  float curSt = 0; bool gliding = false, fading = false, act = false;
  int64_t lastOnset = 0;
  int fLo = 0, fHi = 0, leadNow = 1;
  Search sc; std::vector<float> ref, refDec;
  double refXX = 0, refDecXX = 0;
  WinEnergy enFine, enDec;
  Smoother vs;  // 0 = this voice outputs the aligned dry, 1 = it outputs its shifted signal
  // splice plan, refreshed once per sub-block
  double r = 1, drift = 0, ld = 0, longTrig = 0;
  int ldI = 0, fd = 0, guard = 0, lLo = 0, lHi = 0, longCap = 1;
};
struct PitchShift {
  struct Params {
    float st = 0, st2 = 0, rise = 150, fall = 150, tone = 0, mix = 0, curve = 0;
    bool step = true, glideMode = false; Glide glide = Glide::None; int win = kDefWin;
  };

  double sr = 48000;
  Params p; float envSt = 0, gF = 0; int gSign = 1, gDir = 0; double gTau = 0.0;
  bool enabled = false, running = false, toneWasOff = true;
  Smoother wetSm, mixSm, toneSm;
  MirroredRing ring, ringDec; Ring dryRing;
  int64_t written = 0, decWritten = 0;
  float decAcc = 0, invCoarse = 1;
  int decPhase = 0;
  int dMin = 0, dMax = 0, corrLen = 0, corrLenDec = 0;
  int fLen = 0, fMax = 0, fMin = 0;
  int oFade = 0, oSpan = 0, refrac = 0, cellLen = 1, coarse = 1;
  int sLead = 1, sLeadLong = 1;
  Voice vo[2]; Voice* v = &vo[0];
  double hpA = 0, hpZ1 = 0, hpZ2 = 0, smA = 0, eHf = 0, minAcc = 1e9, maxAcc = 0;
  double cachedMin = 1e9, cachedMax = 0;
  int cellPos = 0, cellIdx = 0; bool cachedDirty = true;
  std::array<float, kHistCells> minH{}, maxH{};
  LR4 wetLP, dryHP;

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
    for (Voice& V : vo) {
      V.ref.assign(size_t(maxCorr), 0);
      V.refDec.assign(size_t(maxCorr / coarse + 1), 0);
      V.vs.reset(sr, kBlendSec);
    }
    dryRing.init(minDel() + 8);
    wetLP.prepare(sr, LR4::Type::LP); dryHP.prepare(sr, LR4::Type::HP);
    toneSm.reset(sr, kBlendSec); toneWasOff = true; setTone(p.tone);
    wetSm.reset(sr, kBlendSec); mixSm.reset(sr, kBlendSec); mixSm.setNow(mixTarget());
    applyWin(); hardReset();
  }

  void applyWin() {
    dMin = minDel(); dMax = winSamp(p.win);
    corrLen = std::min(dMax, int(sr * kMaxCorrMs * 0.001));
    corrLenDec = corrLen / coarse;
    for (Voice& V : vo) { v = &V; updateFade(); }
    v = &vo[0];
  }

  // Mix crossfades Pitch 1 (0) to Pitch 2 (1). In Glide mode only the gliding voice sounds.
  float mixTarget() const { return p.glideMode ? 0.0f : clampV(p.mix, 0.0f, 1.0f); }

  void updateFade() {
    double d = std::abs(1.0 - v->ratio), hi = fMax, lead = sLead; int fl = fMin;
    if (v->ratio > 1.0) {
      hi = std::max<double>(fMin, std::min(hi, double(dMax - dMin) / (6.0 * d)));
      double cost = d * (2.0 * hi + lead + 4.0) + 6.0, bud = dMax * (1.0 - kUpshiftShare);
      if (cost > bud) { double k = bud / cost; hi *= k; lead *= k; fl = 8; }
    }
    v->fHi = std::max(fl, int(hi)); v->fLo = std::min(fLen, v->fHi); v->leadNow = std::max(1, int(lead));
  }

  void setTone(float hz) {
    bool on = hz > 0.0f;
    if (on) {
      float c = clampV(hz, kToneMinHz, kToneMaxHz);
      wetLP.set(c); dryHP.set(c);
      if (toneWasOff && !toneSm.active() && toneSm.cur <= 0.0f) {
        wetLP.reset(); dryHP.reset(); dryRing.clear();
      }
      toneWasOff = false;
    } else {
      toneWasOff = true;
    }
    toneSm.set(on ? 1.0f : 0.0f);
  }

  void setParams(const Params& np) {
    int w = clampV(np.win, 0, int(kWinMs.size()) - 1);
    if (w != p.win) { p.win = w; applyWin(); for (Voice& V : vo) V.sc = Search{}; }
    p.st = clampV(np.st, -float(kMaxSt), float(kMaxSt));
    p.st2 = clampV(np.st2, -float(kMaxSt), float(kMaxSt));
    p.step = np.step; p.glideMode = np.glideMode; p.glide = np.glide;
    p.rise = std::max(0.0f, np.rise); p.fall = std::max(0.0f, np.fall);
    p.curve = clampV(np.curve, -1.0f, 1.0f);
    if (np.tone != p.tone) { p.tone = np.tone; setTone(p.tone); }
    p.mix = np.mix;
    mixSm.set(mixTarget());
  }

  void hardReset() {
    ring.clear(); ringDec.clear(); dryRing.clear(); wetLP.reset(); dryHP.reset();
    written = 0; decWritten = 0; decAcc = 0; decPhase = 0;
    envSt = 0; gF = 0; gSign = 1; gDir = 0; gTau = 0.0; enabled = running = false;
    wetSm.setNow(0);
    for (Voice& V : vo) {
      V.curSt = 0; V.ratio = 1; V.gliding = V.fading = V.act = false; V.fadeLeft = 0;
      V.rA = V.rB = double(written - dMin); V.sc = Search{}; V.vs.setNow(0);
      V.lastOnset = -(1 << 30);
    }
    v = &vo[0];
    hpZ1 = hpZ2 = eHf = 0; minH.fill(1e9f); maxH.fill(0); minAcc = 1e9; maxAcc = 0;
    cellPos = 0; cellIdx = 0; cachedMin = 1e9; cachedMax = 0; cachedDirty = true;
  }

  void wakeReset(bool up) {
    v->rA = v->rB = double(written - (up ? dMax : dMin)); v->fading = false; v->fadeLeft = 0; v->sc = Search{};
    v->lastOnset = written;
  }


  void applySt(float st) {
    if (st == v->curSt) return;
    v->curSt = st;
    double nr = std::pow(2.0, double(st) / 12.0);
    auto dir = [](double x) { return x > 1 ? 1 : x < 1 ? -1 : 0; };
    if (v->sc.active || v->sc.ready) {
      bool cancel = (dir(nr) != dir(v->ratio)) || (std::abs(nr - v->ratio) > kSearchKeep) ||
                    (std::abs(nr - v->sc.ratio0) * double(v->sc.lead + 4) > kSearchKeepSamples);
      if (cancel) v->sc = Search{};
    }
    v->ratio = nr; updateFade();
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
    float a1 = p.step ? std::round(p.st) : p.st;
    float a2 = p.step ? std::round(p.st2) : p.st2;
    if (!p.glideMode) {
      v->gliding = false;
      gF = 0.0f; gSign = a2 < 0.0f ? -1 : 1; gDir = 0;
      envSt = a1;
      applySt(a1);
      return;
    }
    // Glide: Pitch 1 is the base, Up/Down glide by |Pitch 2| from it (sign ignored).
    float mag = std::abs(a2);
    if (p.glide != Glide::None && gF <= kGZero) gSign = (p.glide == Glide::Down) ? -1 : 1;
    float tgt = glideTarget();
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (gF == tgt) {
      v->gliding = false; gDir = 0;
    } else if (tMs <= 0.0f || mag <= 0.0f) {
      v->gliding = false; gF = tgt; gDir = 0;
    } else {
      // Progress is tracked as linear time (gTau, double) so the glide can never stall
      // short of its target; it is only re-derived from the position when direction changes.
      int dir = tgt > gF ? 1 : -1;
      if (dir != gDir) { gDir = dir; gTau = double(dir > 0 ? curveInv(gF, p.curve) : curveInv(1.0f - gF, p.curve)); }
      gTau += double(n) * 1000.0 / (sr * double(tMs));
      if (gTau >= 1.0) { v->gliding = false; gF = tgt; gDir = 0; }
      else { v->gliding = true; float f = curveFwd(float(gTau), p.curve); gF = dir > 0 ? f : 1.0f - f; }
    }
    envSt = clampV(a1 + float(gSign) * mag * gF, -float(kMaxSt), float(kMaxSt));
    applySt(p.step ? std::round(envSt) : envSt);
  }

  int maxLeadNow() const {
    if (!v->gliding) return sLeadLong;
    float activeSt = p.step ? std::round(p.st2) : p.st2;
    float mag = std::abs(activeSt);
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (tMs <= 0.0f || mag <= 0.0f) return v->leadNow;
    double stPerSamp = (double(mag) / (double(tMs) * 0.001)) / sr * double(curveK(p.curve));  // peak speed of the curve
    double dRatioPerSamp = v->ratio * kLn2Over12 * stPerSamp;
    if (dRatioPerSamp <= 1e-12) return sLeadLong;
    int safeLead = int(std::sqrt(kSearchKeepSamples / dRatioPerSamp));
    return clampV(safeLead, v->leadNow, sLeadLong);
  }

  int lowGuard() const { return std::max(dMin, int(std::max(0.0, v->ratio - 1.0) * v->fHi) + 4); }
  int fadeFor(double ncc, double room) const {
    double t = clampV((kFadeNccHi - ncc) / (kFadeNccHi - kFadeNccLo), 0.0, 1.0);
    return std::max(8, int(std::min(v->fLo + t * (v->fHi - v->fLo), room)));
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
    double yy = v->enFine.at(ring, b, corrLen);
    return dotXY(v->ref.data(), ring.winEnd(b, corrLen), corrLen) / (std::sqrt(v->refXX * yy) + 1e-9);
  }
  double nccDecAt(int64_t b) {
    int64_t i = b / coarse;
    double yy = v->enDec.at(ringDec, i, corrLenDec);
    return dotXY(v->refDec.data(), ringDec.winEnd(i, corrLenDec), corrLenDec) / (std::sqrt(v->refDecXX * yy) + 1e-9);
  }
  bool available(int d) const { return v->sc.now0 - d <= written; }

  void beginSearch(int lo, int hi, int lead) {
    v->sc.active = true; v->sc.ready = false; v->sc.refining = false;
    v->enFine.invalidate(); v->enDec.invalidate();
    v->sc.now0 = written - 1; v->sc.a0 = int64_t(std::floor(v->rA));
    v->sc.lo = lo; v->sc.hi = std::max(lo, hi); v->sc.lead = lead; v->sc.ratio0 = v->ratio;
    v->sc.next = v->sc.hi;
    if (coarse > 1) {
      // Largest d <= hi such that (now0 - d) is an exact multiple of coarse
      int64_t r = ((v->sc.now0 - v->sc.hi) % coarse + coarse) % coarse;
      int k = (r == 0) ? 0 : (coarse - int(r));
      v->sc.next = v->sc.hi - k;
    }
    v->sc.bestS = -1e9; v->sc.bestD = v->sc.lo; v->sc.bestN = 0.0;
    for (int k = 0; k < Search::kTop; ++k) { v->sc.topS[k] = -1e9; v->sc.topD[k] = v->sc.lo; }

    const float* x = ring.winEnd(v->sc.a0, corrLen);
    std::copy(x, x + corrLen, v->ref.begin());
    v->refXX = 0.0;
    for (int i = 0; i < corrLen; ++i) v->refXX += double(x[i]) * x[i];
    if (coarse > 1) {
      int off = corrLen - corrLenDec * coarse;
      v->refDecXX = 0.0;
      for (int j = 0; j < corrLenDec; ++j) {
        float acc = 0.0f;
        for (int k = 0; k < coarse; ++k) acc += x[off + j * coarse + k];
        float val = acc * invCoarse;
        v->refDec[size_t(j)] = val;
        v->refDecXX += double(val) * val;
      }
    }

    v->sc.nTop = (lead > 0 && !v->gliding) ? Search::kTop : 1;
    v->sc.nRefine = v->sc.nextRefine = 0;
    int cand = (v->sc.next >= v->sc.lo) ? ((v->sc.next - v->sc.lo) / coarse + 1) : 0;
    int refineUnits = (coarse > 1) ? v->sc.nTop * (2 * coarse - 1) * coarse : 0;
    int totalUnits = std::max(1, cand + refineUnits);
    v->sc.rateNum = totalUnits;
    v->sc.rateDen = lead > 0 ? lead : 1;
    v->sc.accNum = 0;
    v->sc.credit = 0;
    int perSamp = (totalUnits + v->sc.rateDen - 1) / v->sc.rateDen;
    v->sc.maxCredit = std::max(4 * coarse, 4 * perSamp);
  }

  void consider(int d, bool isCoarse) {
    double jump = std::max(1.0, std::abs(double(v->sc.now0 - v->sc.a0) - double(d)));
    double ncc = isCoarse ? nccDecAt(v->sc.now0 - d) : nccAt(v->sc.now0 - d);
    double s = -(1.0 - ncc) / jump;
    if (isCoarse) {
      for (int k = 0; k < Search::kTop; ++k) {
        if (s > v->sc.topS[k]) {
          for (int m = Search::kTop - 1; m > k; --m) { v->sc.topS[m] = v->sc.topS[m - 1]; v->sc.topD[m] = v->sc.topD[m - 1]; }
          v->sc.topS[k] = s; v->sc.topD[k] = d;
          break;
        }
      }
    }
    if (s > v->sc.bestS) { v->sc.bestS = s; v->sc.bestD = d; v->sc.bestN = ncc; }
  }

  void buildRefineList(int maxTops) {
    v->sc.refining = true;
    v->sc.nRefine = v->sc.nextRefine = 0;
    if (coarse <= 1) return;
    int tops = std::min(v->sc.nTop, maxTops);
    bool any = false;
    for (int k = 0; k < tops; ++k) {
      if (v->sc.topS[k] < -1e8) continue;
      any = true;
      int c = v->sc.topD[k];
      bool dup = false;
      for (int m = 0; m < k; ++m) dup = dup || (v->sc.topD[m] == c);
      if (dup) continue;
      for (int d = std::max(v->sc.lo, c - coarse + 1); d <= std::min(v->sc.hi, c + coarse - 1); ++d) {
        bool seen = false;
        for (int m = 0; m < v->sc.nRefine; ++m) seen = seen || (v->sc.refineD[m] == d);
        if (!seen && v->sc.nRefine < Search::kMaxRefine) v->sc.refineD[v->sc.nRefine++] = d;
      }
    }
    if (!any) {
      int mid = (v->sc.lo + v->sc.hi) / 2;
      for (int d = std::max(v->sc.lo, mid - coarse + 1); d <= std::min(v->sc.hi, mid + coarse - 1); ++d)
        if (v->sc.nRefine < Search::kMaxRefine) v->sc.refineD[v->sc.nRefine++] = d;
    }
    v->sc.bestS = -1e9;
  }

  void stepSearchSample() {
    if (v->sc.rateDen == 1) {
      v->sc.credit = v->sc.rateNum + v->sc.maxCredit;
    } else {
      v->sc.accNum += v->sc.rateNum;
      int add = 0;
      while (v->sc.accNum >= v->sc.rateDen) { v->sc.accNum -= v->sc.rateDen; ++add; }
      v->sc.credit = std::min(v->sc.credit + add, v->sc.maxCredit);
    }

    while (!v->sc.refining && v->sc.credit > 0 && v->sc.next >= v->sc.lo) {
      if (!available(v->sc.next)) return;
      consider(v->sc.next, coarse > 1);
      v->sc.next -= coarse;
      --v->sc.credit;
    }
    if (!v->sc.refining && v->sc.next < v->sc.lo) buildRefineList(v->sc.nTop);

    if (v->sc.refining) {
      while (v->sc.credit > 0 && v->sc.nextRefine < v->sc.nRefine) {
        if (!available(v->sc.refineD[v->sc.nextRefine])) return;
        consider(v->sc.refineD[v->sc.nextRefine++], false);
        v->sc.credit -= coarse;
      }
      if (v->sc.nextRefine >= v->sc.nRefine) {
        v->sc.jump = (v->sc.now0 - v->sc.bestD) - v->sc.a0;
        v->sc.active = false; v->sc.ready = true; v->sc.credit = 0;
      }
    }
  }

  void finishSearchBounded() {
    if (!v->sc.active) return;
    if (!v->sc.refining) {
      // Finish remaining coarse candidates with a bounded budget (<= 16 evals)
      if (v->sc.next >= v->sc.lo) {
        int rem = (v->sc.next - v->sc.lo) / coarse + 1;
        int mult = (rem > 16) ? ((rem + 15) / 16) : 1;
        int stride = mult * coarse;
        while (v->sc.next >= v->sc.lo && available(v->sc.next)) {
          consider(v->sc.next, coarse > 1);
          v->sc.next -= stride;
        }
      }
      buildRefineList(1);
    }
    int lim = std::min(v->sc.nRefine, v->sc.nextRefine + 2 * coarse);
    while (v->sc.nextRefine < lim && available(v->sc.refineD[v->sc.nextRefine]))
      consider(v->sc.refineD[v->sc.nextRefine++], false);
    if (v->sc.bestS < -1e8) v->sc.bestD = v->sc.topD[0];
    v->sc.jump = (v->sc.now0 - v->sc.bestD) - v->sc.a0;
    v->sc.active = false; v->sc.ready = true; v->sc.credit = 0;
  }

  void startFade(int64_t jump, int len) {
    v->sc.ready = false;
    double dest = double(written - 1) - (v->rA + double(jump));
    if (dest < 2.0 || dest > double(ring.sz) - 8.0) return;
    v->rB = v->rA + double(jump); v->fading = true;
    v->fadeLeft = std::max(1, len);
    double step = kPi / double(v->fadeLeft);
    v->fadeC = 1.0; v->fadeS = 0.0;
    v->fadeDC = std::cos(step); v->fadeDS = std::sin(step);
    v->fadeNcc = clampV(v->sc.bestN, 0.0, 1.0); v->fadeNccF = float(v->fadeNcc); v->normFade = (v->fadeNcc < 0.999);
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

  // Refresh one voice's splice plan for this sub-block (v = that voice).
  void planVoice() {
    Voice& V = *v;
    V.r = V.ratio; V.drift = std::abs(1.0 - V.r); V.ld = V.drift * (V.leadNow + 4);
    V.ldI = int(std::ceil(V.ld)); V.fd = int(std::ceil(V.drift * (V.r > 1 ? V.fHi : fMin)));
    V.guard = lowGuard();
    V.lLo = V.r > 1 ? std::min(V.guard + V.fd + V.ldI + 2, dMax) : dMin;
    V.lHi = V.r < 1 ? std::max(dMin, dMax - V.fd - V.ldI - 2) : dMax;
    V.longCap = maxLeadNow();
    V.longTrig = V.drift * (V.longCap + 4);
  }

  // One sample of one voice (v): splice scheduling, search, crossfade, read. Returns the shifted sample.
  float tickVoice(int64_t now, bool onset, bool& tookOnset) {
    Voice& V = *v;
    const double r = V.r, drift = V.drift;
    double del = double(now) - V.rA;
    if (!V.fading) {
      if (!V.gliding && onset && now - V.lastOnset > refrac && del > V.lLo + oSpan) {
        V.lastOnset = now;
        beginSearch(V.lLo, std::min(V.lLo + oSpan, dMax), 0);
        stepSearchSample();
        startFade(V.sc.jump, oFade);
        tookOnset = true;
      } else if (r < 1.0) {
        if (!V.sc.active && !V.sc.ready && del >= dMax - V.longTrig) {
          int left = int(std::floor((double(dMax) - del) / drift)) - 4;
          int lead = std::max(V.leadNow, std::min(V.longCap, left));
          int shift = int(std::ceil(drift * (lead + 4)));
          int lo = V.lLo - shift;
          beginSearch(lo, std::max(lo, V.lHi - shift), lead);
        }
        if (V.sc.ready && del >= dMax) {
          double dest = del - double(V.sc.jump);
          double roomShort = (double(dMax) - dest - V.ld - 2.0) / drift;
          double roomLong = (double(dMax) - dest - V.longTrig - 2.0) / drift;
          double room = (roomLong >= double(V.fLo)) ? roomLong : roomShort;
          startFade(V.sc.jump, fadeFor(V.sc.bestN, room));
        }
      } else if (r > 1.0) {
        if (!V.sc.active && !V.sc.ready && del <= V.guard + V.longTrig) {
          int left = int(std::floor((del - double(V.guard)) / drift)) - 4;
          int lead = std::max(V.leadNow, std::min(V.longCap, left));
          int shift = int(std::ceil(drift * (lead + 4)));
          beginSearch(V.lLo + shift, V.lHi + shift, lead);
        }
        if (V.sc.active && del <= 6.0 + r) finishSearchBounded();
        if (V.sc.ready && del <= V.guard) startFade(V.sc.jump, fadeFor(V.sc.bestN, V.fHi));
      }
    }
    if (V.sc.active) stepSearchSample();

    float gA = 1.0f, gB = 0.0f;
    if (V.fading) {
      gB = float(0.5 - 0.5 * V.fadeC); gA = 1.0f - gB;
      if (V.normFade) {
        float invNm = 1.0f / std::sqrt(gA * gA + gB * gB + 2.0f * gA * gB * V.fadeNccF);
        gA *= invNm; gB *= invNm;
      }
      double nc = V.fadeC * V.fadeDC - V.fadeS * V.fadeDS;
      V.fadeS = V.fadeS * V.fadeDC + V.fadeC * V.fadeDS;
      V.fadeC = nc;
    }
    if (V.rA > double(now) - 2.0) V.rA = double(now) - 2.0;
    if (V.fading && V.rB > double(now) - 2.0) V.rB = double(now) - 2.0;
    float wet = ring.read(V.rA);
    if (V.fading) wet = wet * gA + gB * ring.read(V.rB);
    if (V.fading && --V.fadeLeft <= 0) { V.rA = V.rB; V.fading = false; }
    V.rA += r; V.rB += r;
    return wet;
  }

  // Wake, keep or retire each voice, and the shared on/off ramp (wetSm).
  void manageVoices(const bool want[2], const bool up[2]) {
    bool any = want[0] || want[1];
    if (!running) {
      if (!any) return;
      running = enabled = true; wetSm.set(1); wetLP.reset();
      for (int k = 0; k < 2; ++k) {
        Voice& V = vo[k]; V.act = false; V.vs.setNow(0);
        if (want[k]) { v = &V; wakeReset(up[k]); V.act = true; V.vs.setNow(1); }
      }
      v = &vo[0];
      return;
    }
    if (!any) {
      if (enabled) { enabled = false; wetSm.set(0); }  // fade everything out together
      return;
    }
    if (!enabled) { enabled = true; wetSm.set(1); }
    for (int k = 0; k < 2; ++k) {
      Voice& V = vo[k];
      float wNow = k == 0 ? 1.0f - mixSm.cur : mixSm.cur;
      float wTgt = k == 0 ? 1.0f - mixSm.tgt : mixSm.tgt;
      if (want[k]) {
        if (!V.act) {
          v = &V; wakeReset(up[k]); V.act = true;
          if (wNow <= 0.0f) V.vs.setNow(1);  // silent now: the Mix ramp brings it in
          else { V.vs.setNow(0); V.vs.set(1); }  // audible as dry: fade dry -> shifted
        } else {
          V.vs.set(1);
        }
      } else if (V.act) {
        if (wNow <= 0.0f && wTgt <= 0.0f) { V.act = false; V.vs.setNow(0); }
        else V.vs.set(0);
      }
    }
    v = &vo[0];
  }

  void subBlock(float* buf, int n) {
    if (!running) mixSm.setNow(mixSm.tgt);
    float a1 = p.step ? std::round(p.st) : p.st;
    float a2 = p.step ? std::round(p.st2) : p.st2;
    bool w1on = (mixSm.tgt < 1.0f) || (mixSm.cur < 1.0f);
    bool w2on = (mixSm.tgt > 0.0f) || (mixSm.cur > 0.0f);
    bool want[2], up[2];
    if (!p.glideMode) {
      want[0] = w1on && std::abs(a1) > 1e-3f;
      up[0] = a1 > 0.0f;
    } else {
      bool held = p.glide != Glide::None && std::abs(a2) > 1e-3f;
      want[0] = w1on && (std::abs(a1) > 1e-3f || held || std::abs(envSt) > 1e-3f);
      float goal = a1 + (p.glide == Glide::Up ? std::abs(a2) : p.glide == Glide::Down ? -std::abs(a2) : 0.0f);
      up[0] = goal > 0.0f;
    }
    want[1] = w2on && std::abs(a2) > 1e-3f;
    up[1] = a2 > 0.0f;
    manageVoices(want, up);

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
    v = &vo[0]; updateEnv(n);
    if (vo[0].act) planVoice();
    v = &vo[1];
    if (vo[1].act) { applySt(a2); planVoice(); }
    v = &vo[0];
    const bool toneActive = (toneSm.tgt > 0.0f) || toneSm.active();
    const bool act0 = vo[0].act, act1 = vo[1].act;

    for (int i = 0; i < n; ++i) {
      int64_t now = written++; float dry = buf[i];
      writeSample(now, dry);
      bool onset = detectOnset(dry);
      bool took = false;
      float w0 = 0.0f, w1 = 0.0f;
      if (act0) { v = &vo[0]; w0 = tickVoice(now, onset, took); }
      if (act1) { v = &vo[1]; w1 = tickVoice(now, onset, took); }
      v = &vo[0];
      if (took) {
        minH.fill(float(eHf)); maxH.fill(float(eHf));
        minAcc = maxAcc = cachedMin = cachedMax = eHf;
        cachedDirty = false;
      }
      float pf = wetSm.next(), mx = mixSm.next();
      float dryRef = ring.at(now - dMin);
      float o0 = dryRef, o1 = dryRef;
      if (act0) { float s = vo[0].vs.next(); o0 = (s >= 1.0f) ? w0 : dryRef + s * (w0 - dryRef); }
      if (act1) { float s = vo[1].vs.next(); o1 = (s >= 1.0f) ? w1 : dryRef + s * (w1 - dryRef); }
      float wet = (mx <= 0.0f) ? o0 : (mx >= 1.0f) ? o1 : o0 + mx * (o1 - o0);
      if (toneActive) {
        float tm = toneSm.next();
        dryRing.write(now, dryHP.run(dry));
        wet += tm * ((wetLP.run(wet) + dryRing.at(now - dMin)) - wet);
      }
      buf[i] = (1.0f - pf) * dry + pf * wet;
    }
    for (Voice& V : vo)
      if (V.act && enabled && !V.vs.active() && V.vs.cur <= 0.0f) V.act = false;
    if (!enabled && !wetSm.active()) {
      running = false;
      for (Voice& V : vo) { V.act = false; V.vs.setNow(0); }
    }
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
  const float *pitch = nullptr, *mix = nullptr, *pitch2 = nullptr, *rise = nullptr, *curve = nullptr, *fall = nullptr;
  const float *step = nullptr, *glideMode = nullptr, *tone = nullptr, *buf = nullptr, *up = nullptr, *down = nullptr;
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
    case 3: s->mix = static_cast<const float*>(d); break;
    case 4: s->pitch2 = static_cast<const float*>(d); break;
    case 5: s->rise = static_cast<const float*>(d); break;
    case 6: s->curve = static_cast<const float*>(d); break;
    case 7: s->fall = static_cast<const float*>(d); break;
    case 8: s->step = static_cast<const float*>(d); break;
    case 9: s->glideMode = static_cast<const float*>(d); break;
    case 10: s->tone = static_cast<const float*>(d); break;
    case 11: s->buf = static_cast<const float*>(d); break;
    case 12: s->up = static_cast<const float*>(d); break;
    case 13: s->down = static_cast<const float*>(d); break;
    default: break;
  }
}
void activate(LV2_Handle h) { static_cast<Inst*>(h)->sh.hardReset(); }
void run(LV2_Handle h, uint32_t n) {
  auto* s = static_cast<Inst*>(h);
  if (!s->in || !s->out || n == 0) return;
  if (s->pitch)     s->p.st = std::floor(*s->pitch * 10.0f + 0.5f) * 0.1f;
  if (s->pitch2)    s->p.st2 = std::floor(*s->pitch2 * 10.0f + 0.5f) * 0.1f;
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

<urn:guky667:ricochet3k#preset_doom>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-8 Doom" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  rdfs:seeAlso <presets.ttl> .
endef

define RICOCHET3K_PRESETS_TTL
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix pset: <http://lv2plug.in/ns/ext/presets#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .

<urn:guky667:ricochet3k#preset_doom>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-8 Doom" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -8.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -4.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -6.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 6.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 0.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 24.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value -25.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .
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
  rdfs:comment "Low-latency mono TD-PSOLA pitch shifter with two blendable pitches, quantized STEP and momentary Glide modes." ;
  lv2:minorVersion 2 ; lv2:microVersion 29 ;
  lv2:optionalFeature lv2:hardRTCapable ;
  lv2:port [
    a lv2:InputPort , lv2:AudioPort ; lv2:index 0 ; lv2:symbol "in" ; lv2:name "Audio In"
  ] , [
    a lv2:OutputPort , lv2:AudioPort ; lv2:index 1 ; lv2:symbol "out" ; lv2:name "Audio Out"
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 2 ; lv2:symbol "pitch" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Pitch 1" ;
    lv2:default 0.0 ; lv2:minimum -24.0 ; lv2:maximum 24.0 ;
    pprops:rangeSteps 481 ;
    units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 3 ; lv2:symbol "mix" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Mix" ;
    rdfs:comment "Blend from Pitch 1 (0%) to Pitch 2 (100%). Ignored in Glide mode." ;
    lv2:portProperty lv2:integer ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 100 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 4 ; lv2:symbol "pitch2" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Pitch 2" ;
    rdfs:comment "Second pitch. In Glide mode, Up/Down glide from Pitch 1 by this many semitones (sign ignored)." ;
    lv2:default 0.0 ; lv2:minimum -24.0 ; lv2:maximum 24.0 ;
    pprops:rangeSteps 481 ;
    units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 5 ; lv2:symbol "rise" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Rise" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 6 ; lv2:symbol "curve" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Curve" ;
    lv2:default 0.0 ; lv2:minimum -100.0 ; lv2:maximum 100.0 ;
    pprops:rangeSteps 41 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 7 ; lv2:symbol "fall" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Fall" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 8 ; lv2:symbol "step" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "STEP" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 1 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 9 ; lv2:symbol "glide" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Glide" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 10 ; lv2:symbol "tone" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Tone" ;
    lv2:default 4000.0 ; lv2:minimum 1000.0 ; lv2:maximum 20000.0 ;
    pprops:rangeSteps 191 ;
    units:unit [ a units:Unit ; rdfs:label "hertz" ; units:symbol "Hz" ; units:render "%.0f Hz" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 11 ; lv2:symbol "buffer" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Buffer" ;
    lv2:portProperty lv2:integer , lv2:enumeration ; lv2:default 1 ; lv2:minimum 0 ; lv2:maximum 10 ;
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
    a lv2:InputPort , lv2:ControlPort ; lv2:index 12 ; lv2:symbol "glide_up" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Up" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 13 ; lv2:symbol "glide_down" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Down" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] .

<urn:guky667:ricochet3k#g_shift> a pg:InputGroup ; lv2:index 0 ; lv2:symbol "g_shift" ; lv2:name "Shift" .
<urn:guky667:ricochet3k#g_glide> a pg:InputGroup ; lv2:index 1 ; lv2:symbol "g_glide" ; lv2:name "Glide" .
<urn:guky667:ricochet3k#g_settings> a pg:InputGroup ; lv2:index 2 ; lv2:symbol "g_settings" ; lv2:name "Settings" .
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
    modgui:port [ lv2:index 0 ; lv2:symbol "pitch" ; lv2:name "Pitch 1" ] ,
                [ lv2:index 1 ; lv2:symbol "mix" ; lv2:name "Mix" ] ,
                [ lv2:index 2 ; lv2:symbol "pitch2" ; lv2:name "Pitch 2" ] ,
                [ lv2:index 3 ; lv2:symbol "rise" ; lv2:name "Rise" ] ,
                [ lv2:index 4 ; lv2:symbol "curve" ; lv2:name "Curve" ] ,
                [ lv2:index 5 ; lv2:symbol "fall" ; lv2:name "Fall" ] ,
                [ lv2:index 6 ; lv2:symbol "step" ; lv2:name "STEP" ] ,
                [ lv2:index 7 ; lv2:symbol "glide" ; lv2:name "Glide" ] ,
                [ lv2:index 8 ; lv2:symbol "tone" ; lv2:name "Tone" ] ,
                [ lv2:index 9 ; lv2:symbol "buffer" ; lv2:name "Buffer" ] ,
                [ lv2:index 10 ; lv2:symbol "glide_up" ; lv2:name "Glide Up" ] ,
                [ lv2:index 11 ; lv2:symbol "glide_down" ; lv2:name "Glide Down" ] ;
  ] .
endef

define RICOCHET3K_MODGUI_HTML
<div class="mod-pedal r3k{{{cns}}}">
  <svg class="r3k-svg" viewBox="0 0 320 540" width="320" height="540" aria-hidden="true">
    <rect x="8" y="8" width="304" height="524" rx="6" fill="none" stroke="#cfb47e" stroke-opacity=".3"/>
  </svg>
  <div mod-role="drag-handle" class="mod-drag-handle"></div>
  <div class="r3k-ui">
    <div class="r3k-hd"><b>RicocheT3K</b><span>guky667</span></div>
    <div class="r3k-row r3k-r1"><div class="r3k-c r3k-p1"><span>PITCH 1</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i r-pv="pitch"></i></div><div class="r3k-c r3k-mx"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c r3k-p2"><span>PITCH 2</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch2"></div><i r-pv="pitch2"></i></div></div>
    <div class="r3k-row r3k-r2"><div class="r3k-c"><span>RISE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="rise"></div><i mod-role="input-control-value" mod-port-symbol="rise"></i></div><div class="r3k-c"><span>CURVE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="curve"></div><i mod-role="input-control-value" mod-port-symbol="curve"></i></div><div class="r3k-c"><span>FALL</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="fall"></div><i mod-role="input-control-value" mod-port-symbol="fall"></i></div></div>
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-on gl">GLIDE</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off gl">ACTIVE</span></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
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
    <div class="r3k-row r3k-r4"><div class="r3k-c r3k-f"><div class="r3k-led l-up" r-led="glide_up"></div><div class="r3k-fs" r-mom="glide_up"></div><span>&#9650; UP</span></div><div class="r3k-c r3k-f"><div class="r3k-led l-dn" r-led="glide_down"></div><div class="r3k-fs" r-mom="glide_down"></div><span>&#9660; DOWN</span></div></div>
  </div>
  <div class="mod-pedal-input">{{#effect.ports.audio.input}}<div class="mod-input mod-input-disconnected" title="{{name}}" mod-role="input-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-input-image"></div></div>{{/effect.ports.audio.input}}</div>
  <div class="mod-pedal-output">{{#effect.ports.audio.output}}<div class="mod-output mod-output-disconnected" title="{{name}}" mod-role="output-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-output-image"></div></div>{{/effect.ports.audio.output}}</div>
</div>
endef

define RICOCHET3K_MODGUI_CSS
.mod-pedal-settings:has([mod-port-symbol="pitch2"]):has([mod-port-symbol="glide_up"]):has([mod-port-symbol="curve"]):has([mod-port-symbol="buffer"]){--group-0-color:#ff6666;--group-1-color:#ffff66;--group-2-color:#b4b9c1}
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:540px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:225px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:540px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
.mod-pedal.r3k{{{cns}}} .r3k-hd{display:flex;justify-content:space-between;align-items:baseline;padding:0 4px;margin-bottom:10px}
.mod-pedal.r3k{{{cns}}} .r3k-hd b{font-size:15px;letter-spacing:2px;color:#dcc08c}
.mod-pedal.r3k{{{cns}}} .r3k-hd span{font-size:9px;letter-spacing:1.4px;color:rgba(200,206,216,.65);text-transform:uppercase}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin:10px 2px 0;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-r4{margin:6px 50px 0;justify-content:space-between}
.mod-pedal.r3k{{{cns}}} .r3k-r1>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r4>.r3k-f{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r4>.r3k-f,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-mx{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-c{width:72px;display:flex;flex-direction:column;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-c span{font-size:9px;font-weight:700;letter-spacing:1px;color:#ff6666;margin-bottom:2px;white-space:nowrap;transition:color .15s}
.mod-pedal.r3k{{{cns}}} .r3k-c i{font-style:normal;font-size:9px;line-height:13px;color:rgba(212,216,224,.75);min-height:13px;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-k{width:60px;height:60px;background:url(/resources/ricochet3k-knob.png{{{ns}}}) no-repeat;background-size:auto 60px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-p2 span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-r2 .r3k-c span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c span{color:#a9afb9}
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
.mod-pedal.r3k{{{cns}}} .r3k-scr{position:relative;margin:10px 4px 0;width:288px;height:88px;flex:none;padding:5px 6px 0;border-radius:6px;background:#0b0c0f;border:1px solid rgba(207,180,126,.28);box-shadow:inset 0 1px 6px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-sh{display:flex;justify-content:space-between;font-size:9px;font-weight:700;letter-spacing:1px;line-height:11px;color:#d8be8a;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-sh i{font-style:normal;color:rgba(212,216,224,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-scr svg{display:block;margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-scr.dim svg{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-f span{margin-top:3px;color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-led{width:10px;height:10px;border-radius:50%;margin-bottom:4px;background:#26282e;border:1px solid rgba(200,204,212,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-led.on{background:#ffff66;border-color:#ffffb0;box-shadow:0 0 8px #ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-fs{width:56px;height:56px;background:url(/resources/ricochet3k-fs.png{{{ns}}}) 0 0 no-repeat;background-size:56px 112px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-fs:active,.mod-pedal.r3k{{{cns}}} .r3k-fs.on{background-position:0 -56px}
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
  var cv = state.cv || (state.cv = { pitch: 0, pitch2: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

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
    var ui = root.querySelector('.r3k-ui');
    setClass(ui, 'r3k-gl-off', !st.glide);
    setClass(ui, 'r3k-gl-on', !!st.glide);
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
  function fmtSt(x) {
    var s = cv.step >= 0.5 ? String(Math.abs(x)) : Math.abs(x).toFixed(1);
    return (x < 0 ? '\u2212' : x > 0 ? '+' : '') + s;
  }
  function drawScope() {
    state.raf = 0;
    var box = root.querySelector('[r-scope]');
    if (!box) return;
    var c = Math.max(-1, Math.min(1, Math.round(cv.curve / 5) * 0.05));
    var step = cv.step >= 0.5, mag = Math.abs(Math.round(cv.pitch2 * 10) / 10);
    if (step) mag = Math.round(mag);
    var base = Math.round(cv.pitch * 10) / 10;
    if (step) base = (base < 0 ? -1 : 1) * Math.round(Math.abs(base));
    if (base === 0) base = 0;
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
    else if (mag <= 0) txt = 'SET PITCH 2 TO GLIDE';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 ' + fmtSt(base) + ' \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
    ['pitch', 'pitch2'].forEach(function (k) {
      var pv = root.querySelector('[r-pv="' + k + '"]');
      if (!pv) return;
      var pr = Math.round(cv[k] * 10) / 10;
      if (step) pr = (pr < 0 ? -1 : 1) * Math.round(Math.abs(pr));
      if (pr === 0) pr = 0;
      pv.textContent = fmtSt(pr) + ' st';
    });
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAIcCAMAAACw6oeJAAADAFBMVEXYxrLQupO3rZqfoqqWko2E
goN1dGpqbW7vYWFzZFJhYl5ZXWVZWk9TVVd2Tj5VTUFQUVVOTU1KTVRLTEtJSEhGSU5GR0c6TlhD
Q0Q+QUVcNjZBPjlBOi9BOi1APDc8PkQ6PkQ6PUQ8PT09Ojc4OTw4NjQ3NTE2My4yNjo0MzE1Mi8x
MjY0MS0vMDMyLyoxLyoxLikwLiowLSkzLiMuLi4pLjI9KC0wKSkuKyktKictKCcpKzEqKy4pKSkp
JiQmKC4mJy0lJy0lJywlJiskJywkJi0kJiwkJSwkJiskJSskJSkhJy0jJSsjJSojJSkhJSorIygm
IycjJCojJCgjIiciJCoiJCkiIykiIychJCkhIykhIyghIychIighIiYgIyggIiggIicgIiYeIicj
ISUgISggIScgISYgISQgICUfIScfISYfISUfICYfICUfICMfHyQeISUeICYeICUeICQeHyUeHyQe
HyIeHiMdHyUdHyQdHiQdHyMdHiMdHiIYICUcHiQcHiMcHiIcHiEbHiIdHSMcHSMcHSIcHCIbHSIb
HCIcHSAbHSEbHSAbHCEbHCAaHSEaHCEaHCAZHCAaHB8bGyAaGyEaGyAcGx0aGx8aGx4ZGyAZGx8Z
Gx4bGh8ZGiAZGh8ZGh4ZGh0ZGR0WHCIYGh8YGh4YGh0VGh4YGR4YGR0YGRwXGR4XGR0XGRwUGR4Y
GBwXGB0XGBwXGBsWGBwWGBsTGB0XFxwWFxwWFxsWFxoVFxsVFxoSFx0WFhoVFhsVFhoVFhkVFRkU
FhoUFhkUFhgUFRoUFRkUFRgUFBgTFRgTFBkTFBgTFBcSFBcTExcSExcSExYSExURExYSEhUREhUR
ERQQEhYQERUQERQQERMPERQQEBMPEBMPEBIOEBIPDxEODxMODxIODxENDxINDhAMDhAMDRAMDQ8L
DQ8MDA4LDA8LDA0LCw4KCw4KCwwKCgsJCg0JCgsJCQwICQwJCQoICAsICAgHCAkHBwkHBwgHBwcG
BwkGBggGBgYFBgdZjgCvAAC2UElEQVR42u39DUBUV5rvC2uAEEMUYxqPRG1Hm1FGJN2Jmo/GxK95
vWpDd0cDOBBoKuNbJJaQ3BSUOQXldFVPW4eGLl7qpKesWOaltJtcyoMTSryhxFeLaAdii0qU9JhO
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
Dy5f+Wes/zfoWFZ5k4F1PAAAAABJRU5ErkJggg==
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACYAAABACAMAAABBTvXbAAADAFBMVEVpZmRZVlNTTkhLTFBJSU1E
Rk1BQ0lUPD4+PDk5Oz05OT42Nzw1Ny8zNTpZMTVOLjE2MTIwMjcvMDUuMDYuLzEtLS8rLjQsLSsq
LC4pKzEqKy0oKzBBKSwzJykqKSooKi4oKSgnKjAnKS4nKC0mKC4mKC0mKCsmJyolKC4lJy0lJywl
JiwlJislJigkKC4kJiwkJiskJiorJCkkJSskJSokJSYjJSsjJSojJSkjJCojJCkjJCcjIyciJCoi
JCkiIyoiIykiJCgiIygiIyciIyUhJCkhIyohIykhIyghIycfIyklISEiIiUjICEhIikhIighIich
IiYhIiQhICAgIikgIiggIicgIiYgISggIScgISYgICYgISUgISQgICIfIigfIScfISYfISUfICYf
ICUfICQfICMfHyMfHyEeISYeICYeICUeICQeHyUeHyQeHyMeHyEdISYdHyUdHyQdHyMcICYYICYe
HiIdHiQdHiMdHiIdHSIdHiEeHh8dHSAcHiQcHiMcHiIcHSMcHSIcHiEcHSEcHR8bHiMbHSIbHSEa
HSIcHCEbHCIbHCEbHCAaHCEaHCAaGyEaGyAcHB4bHB8bGx8bGx4eHBgbGxwaHB8aGx8aGx4aGx0a
Gh4aGh0aGhsbGRcXHSIZGyAZGx8ZGx4ZGiAZGh8ZGh4ZGh0ZGhwYGh8YGh4YGh0UGh8ZGR0YGR4Y
GR0ZGRwYGRwXGR4XGR0XGRwTGR4YGB0XGB4XGB0XGBwaGBYYGBsXGBsXFxkWGB0WGBwWGBsWFxwW
FxsWFxoWFhgVGBwVFxsVFxoVFhwVFhsVFhkUFhoSFxsVFRcUFRkVFBYTFRkTFBkTFBcTFBYTExUS
ExYSEhQSEhMRFBgREhQPEhURERMPERQPEBEODxIODhANDhENDQ8MDRAMDQ8NDQ0LDRAMDA8LDBAL
DA8MDA0KDA8LCw4KCxAKCw8KCw4LCwwKCgwJCw4JCg4ICg4JCg0JCQwICQ0ICQwJCQoHCQ0HCAoG
CAsICAgGBQYCAwLfM2/7AAAIo0lEQVR42k2VDVhT1xnHL4LZBMGHj8aCiowPu0TYReFJIJIsgh2X
whoYy3VJwXIlgHghcVwE4kACWTC2Eliw4gLCKFuI0JHA0rFEtBRktEABoSoggnzMNtXxUfkQFdy5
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
qq423bz/Pzmkm60vYqR3AAAAAElFTkSuQmCC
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
MTkzMjQ1KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTIxOTMyNDUrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1MDYKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyMTQ3
Mj4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABAMDAwMCBAMDAwQEBAUGCgYGBQUG
DAgJBwoODA8ODgwNDQ8RFhMPEBURDQ0TGhMVFxgZGRkPEhsdGxgdFhgZGP/bAEMBBAQEBgUGCwYG
CxgQDRAYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGP/A
ABEIAfoBLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APjBEAAJHNW4bO7uI98FrNIvTciEiiyhWfUbeB/uvIqnHoTzSzzzXd1lm6ttRAcKozgA
DsK0b6IQ8aZqP/Phc/8Afo0f2ZqX/Phc/wDfs16Jd/AH4m2k01sLDSrm9hQyNYWurW8lyQBu4i3b
jxzjFcFa6W1zouo6g2o2Nu1lsH2W4lKTz7m24iXHzberZIwKyhWhPWMkypQcfiRD/Zmpf8+Fz/37
NH9l6lj/AI8Ln/v0arqrlGcByq/eYAkL9T2pVV3fYiuzf3VBJ/IVrqToTjS9S/58Lr/v2aX+zNS/
6B9z/wB+zVXJ9T+dTRW88t9FaYZJZHVFEmVwWIAz7c0ahoSf2ZqX/QPuf+/Zo/szUv8Anwuf+/Zr
Q8VeGdU8HeMdS8M6sYmvNOn+zzPbuXjL7Q2FYgZ4IrICuVZgHKr94gEhfr6Uoy5kmnoDVnZlj+zN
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
rLGhNKKlh+7EK9LQQJQ/HCgHOQ8M99qHU95ziAFspCbLEX64K0j+LLf4/7+KvU8rQOpAYmxIEbHL
/8RrEtiog/ng0YcDdxtOdPnLXyMuA3RMaplH0y1+OYs5ReBLpJ6dLm6I374YXOBrR8N9E/fLrdbz
skg9ffYsubv0AIAqf5Ad3bGcYaHvL9/3DvX/A8+pJ7UKZW5kc3RyZWFtCmVuZG9iagoxMCAwIG9i
ago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAxCi9NTCA0Ci9TQSB0cnVlCi9CTSAvTm9y
bWFsPj4KZW5kb2JqCjExIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xXIDIuNQov
TUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMiAwIG9iago8PC9GaWx0ZXIgL0Zs
YXRlRGVjb2RlCi9MZW5ndGggMTQ2NDI+PiBzdHJlYW0KeJztfV2v5raR5v35FbqcWWBoVpHFD8Aw
4G67swtsBsjEwF5nvHFmFu3sjDcB5ucvipLIoqTqV9RRn9M2ThAkfahXIln8qnqeqqJBl8t/JjvZ
6Z+M+DN5MBlyTtOPPz/95xMEMgFpAnIGkCYEn02ghJNDQBN8oOmXPz/9r/82/fXpP5/m3/A353+t
b/+TswEN8Sdhgsn46V9+Ny3/+uUvT1/9zk1/+X9PX/3w3fT111/9/v3/+G6y0zffvPvu/ZOdADJN
IaUJS00/PZmUgptMyh4mk21O/LF94S9/efr+9++fvvrhT//68c/1u9C+azFPYLkV5bPln6WMwlqG
FOcy7+rvuEVod2+Wss2bXLZ5M/v9m1y2fTP7zZt4UCce1Im7OjHg/k0u274ZUL5pEsFkYko4meAj
zFLelK1C/u9YJYxNws7GMnLLF7e/dO2X0ZP8pQFLeTIALk4GnHOl8l3hWvs//9+//vFvv/z9x7/V
T/vl0+9+ePrqg58ATESe4DT98NMTzLMepmAClcltfZh++Pnpa2td/Gb64f88BeMdJRvcZKcf/vf0
tbWE5UEylmyGFNoDWB44j9Fjrg98Kg++/+HJYAhxkv/L3dkV6t0h2R3SugM2mk13wJc2ROOJElKq
jQN32wM7P3AmIlmCJgCaZekNZZ+skMwiy2gg5IiOHn8K6PP3Y7yD+G4Z+sSblI2tg9/VoX/uTA6n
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
B0mttM9x0JQ+2KrXreXR2UVG47MiB3BJBDkHOF2FpBqaHIy23Wx72fzt5pLGpw/Qaj+7dcEqJ1bd
gE8UcOOrUue1ZqzPJXGxzIpgsgPyKGRVWKqlKk8JsRwcvjh4B06o9NO7/oUFHaU044X0DkNHKgyL
xbGPjnSd4MWwyBe2GPUdV6gxcY+qq5wiWJXvSXqoIeYFCRbOGcPUZf/qMYrC/UayZTX++PDHS2bj
/wDRoxAOCmVuZHN0cmVhbQplbmRvYmoKMiAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMg
PDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0
ZSA8PC9HMyAzIDAgUj4+Ci9YT2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIK
L0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVu
dHMgOCAwIFIKL1N0cnVjdFBhcmVudHMgMAovVGFicyAvUwovUGFyZW50IDE1IDAgUj4+CmVuZG9i
ago5IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0
IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAg
MCBSCi9HMTEgMTEgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFC
b3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTIgMCBSCi9TdHJ1Y3RQYXJl
bnRzIDEKL1RhYnMgL1MKL1BhcmVudCAxNSAwIFI+PgplbmRvYmoKMTMgMCBvYmoKPDwvVHlwZSAv
UGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9J
bWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAw
IFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxNCAw
IFIKL1N0cnVjdFBhcmVudHMgMgovVGFicyAvUwovUGFyZW50IDE1IDAgUj4+CmVuZG9iagoxNSAw
IG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQgMwovS2lkcyBbMiAwIFIgOSAwIFIgMTMgMCBSXT4+
CmVuZG9iagoxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTgg
MCBSCi9QZyAyIDAgUgovSyA4Pj4KZW5kb2JqCjE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0gxCi9QIDE3IDAgUgovSyAxOSAwIFI+PgplbmRvYmoKMjEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgMiAwIFIKL0sgOT4+CmVuZG9iagoy
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9LIDIx
IDAgUj4+CmVuZG9iagoyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjIgMCBSCi9QZyAyIDAgUgovSyAxMD4+CmVuZG9iagoyMiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9QCi9QIDE3IDAgUgovSyAyMyAwIFI+PgplbmRvYmoKMjYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDI1IDAgUgovUGcgMiAwIFIKL0sgMTE+PgplbmRvYmoK
MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1IDAgUgovUGcg
MiAwIFIKL0sgMTI+PgplbmRvYmoKMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI1IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjQgMCBSCi9LIFsyNiAwIFIgMjcgMCBSIDI4IDAgUl0+
PgplbmRvYmoKMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDI5IDAgUgov
UGcgMiAwIFIKL0sgMTQ+PgplbmRvYmoKMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDI5IDAgUgovUGcgMiAwIFIKL0sgMTU+PgplbmRvYmoKMzIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5IDAgUgovUGcgMiAwIFIKL0sgMTY+
PgplbmRvYmoKMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5
IDAgUgovUGcgMiAwIFIKL0sgMTc+PgplbmRvYmoKMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI5IDAgUgovUGcgMiAwIFIKL0sgMTg+PgplbmRvYmoKMzUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5IDAgUgovUGcgMiAwIFIK
L0sgMTk+PgplbmRvYmoKMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI5IDAgUgovUGcgMiAwIFIKL0sgMjA+PgplbmRvYmoKMjkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTEkKL1AgMjQgMCBSCi9LIFszMCAwIFIgMzEgMCBSIDMyIDAgUiAzMyAwIFIg
MzQgMCBSIDM1IDAgUiAzNiAwIFJdPj4KZW5kb2JqCjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0wKL1AgMTcgMCBSCi9LIFsyNSAwIFIgMjkgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlz
dE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagozOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzcgMCBSCi9QZyAyIDAgUgovSyAyMT4+CmVuZG9iagozNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDE3IDAgUgovSyAzOCAwIFI+PgplbmRvYmoK
MzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9BbHQgKFJpY29jaGVUM0sg
cGVkYWwpCi9QIDE3IDAgUgovUGcgMiAwIFIKL0sgMjI+PgplbmRvYmoKNDEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwIDAgUgovUGcgMiAwIFIKL0sgMjM+Pgpl
bmRvYmoKNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMTcgMCBSCi9QZyAy
IDAgUgovSyBbMCA0MSAwIFJdPj4KZW5kb2JqCjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0NCAwIFIKL1BnIDIgMCBSCi9LIDI0Pj4KZW5kb2JqCjQ0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDQzIDAgUgovUGcgMiAwIFIKL0sgWzEgNDUg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDAzOCk+PgplbmRv
YmoKNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2IDAgUgov
UGcgMiAwIFIKL0sgMjU+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgNDMgMCBSCi9QZyAyIDAgUgovSyBbMiA0NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMDQwKT4+CmVuZG9iago0OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDggMCBSCi9QZyAyIDAgUgovSyAyNj4+CmVuZG9iago0
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0MyAwIFIKL1BnIDIgMCBSCi9L
IFszIDQ5IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDIp
Pj4KZW5kb2JqCjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQyIDAgUgov
SyBbNDQgMCBSIDQ2IDAgUiA0OCAwIFJdPj4KZW5kb2JqCjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA1MSAwIFIKL1BnIDIgMCBSCi9LIDI3Pj4KZW5kb2JqCjUx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUwIDAgUgovUGcgMiAwIFIKL0sg
WzQgNTIgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2Jq
CjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQyIDAgUgovSyA1MSAwIFI+
PgplbmRvYmoKNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0
IDAgUgovUGcgMiAwIFIKL0sgMjg+PgplbmRvYmoKNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNTMgMCBSCi9LIDU1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA1NiAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjU2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDUzIDAgUgovSyA1NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTggMCBSCi9QZyAyIDAgUgovSyAzMD4+CmVuZG9iago1OCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MyAwIFIKL0sgNTkgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNDIgMCBSCi9LIFs1NCAwIFIgNTYgMCBSIDU4IDAgUl0+Pgpl
bmRvYmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDYxIDAg
UgovUGcgMiAwIFIKL0sgMzE+PgplbmRvYmoKNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNjAgMCBSCi9LIDYyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA2MyAwIFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDYwIDAgUgovSyA2NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNjUgMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVuZG9iago2NSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MCAwIFIKL0sgNjYgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgNDIgMCBSCi9LIFs2MSAwIFIgNjMgMCBSIDY1IDAgUl0+PgplbmRv
YmoKNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY4IDAgUgov
UGcgMiAwIFIKL0sgMzQ+PgplbmRvYmoKNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNjcgMCBSCi9LIDY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA3MCAwIFIKL1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDY3IDAgUgovSyA3MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNzIgMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9iago3MiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2NyAwIFIKL0sgNzMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVFIKL1AgNDIgMCBSCi9LIFs2OCAwIFIgNzAgMCBSIDcyIDAgUl0+PgplbmRvYmoK
NzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc1IDAgUgovUGcg
MiAwIFIKL0sgMzc+PgplbmRvYmoKNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNzQgMCBSCi9QZyAyIDAgUgovSyBbNSA3NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VFIKL1AgNDIgMCBSCi9LIDc1IDAgUj4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzOD4+CmVuZG9iago3OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgNzkgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcgMiAwIFIKL0sgMzk+Pgpl
bmRvYmoKODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDgx
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjgzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MiAwIFIKL1BnIDIgMCBS
Ci9LIDQwPj4KZW5kb2JqCjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3
IDAgUgovSyA4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzc4
IDAgUiA4MCAwIFIgODIgMCBSXT4+CmVuZG9iago4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgODUgMCBSCi9QZyAyIDAgUgovSyA0MT4+CmVuZG9iago4NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NCAwIFIKL0sgODYgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg3IDAgUgovUGcgMiAwIFIKL0sgNDI+PgplbmRv
YmoKODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODQgMCBSCi9LIDg4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4OSAwIFIKL1BnIDIgMCBSCi9L
IDQzPj4KZW5kb2JqCjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg0IDAg
UgovSyA5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzg1IDAg
UiA4NyAwIFIgODkgMCBSXT4+CmVuZG9iago5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgOTIgMCBSCi9QZyAyIDAgUgovSyA0ND4+CmVuZG9iago5MiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5MSAwIFIKL0sgOTMgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk0IDAgUgovUGcgMiAwIFIKL0sgNDU+PgplbmRvYmoK
OTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTEgMCBSCi9LIDk1IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjk3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5NiAwIFIKL1BnIDIgMCBSCi9LIDQ2
Pj4KZW5kb2JqCjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDkxIDAgUgov
SyA5NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzkyIDAgUiA5
NCAwIFIgOTYgMCBSXT4+CmVuZG9iagoxMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDk5IDAgUgovUGcgMiAwIFIKL0sgNDc+PgplbmRvYmoKOTkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTggMCBSCi9QZyAyIDAgUgovSyBbNiAxMDAgMCBS
XQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjk4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQyIDAgUgovSyA5OSAwIFI+PgplbmRvYmoK
MTAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDIgMCBSCi9Q
ZyAyIDAgUgovSyA0OD4+CmVuZG9iagoxMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTAxIDAgUgovSyAxMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxMDQgMCBSCi9QZyAyIDAgUgovSyA0OT4+CmVuZG9iagoxMDQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyAyIDAgUgovSyA1MD4+CmVuZG9iagoxMDgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNiAwIFIKL1BnIDIg
MCBSCi9LIDUxPj4KZW5kb2JqCjEwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTA2IDAgUgovUGcgMiAwIFIKL0sgNTI+PgplbmRvYmoKMTEwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyAyIDAgUgovSyA1Mz4+
CmVuZG9iagoxMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgov
SyBbMTA3IDAgUiAxMDggMCBSIDEwOSAwIFIgMTEwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDIgMCBSCi9LIFsxMDIgMCBSIDEwNCAwIFIgMTA2IDAgUl0+PgplbmRvYmoKMTEz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyAy
IDAgUgovSyA1ND4+CmVuZG9iagoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTExIDAgUgovSyAxMTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMTQgMCBSCi9QZyAyIDAgUgovSyA1NT4+CmVuZG9iagoxMTQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAxMTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAyIDAgUgovSyA1Nj4+CmVuZG9iagoxMTYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAxMTcgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQyIDAgUgovSyBbMTEyIDAgUiAxMTQgMCBSIDExNiAw
IFJdPj4KZW5kb2JqCjEyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTE5IDAgUgovUGcgOSAwIFIKL0sgND4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTE4IDAgUgovSyAxMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMjEgMCBSCi9QZyA5IDAgUgovSyA1Pj4KZW5kb2JqCjEyMSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTggMCBSCi9LIDEyMiAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyMyAwIFIKL1BnIDkgMCBSCi9LIDY+Pgpl
bmRvYmoKMTIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExOCAwIFIKL0sg
MTI0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEx
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzExOSAwIFIg
MTIxIDAgUiAxMjMgMCBSXT4+CmVuZG9iagoxMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEyNiAwIFIKL1BnIDkgMCBSCi9LIDc+PgplbmRvYmoKMTI2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyNSAwIFIKL0sgMTI3IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyOSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI4IDAgUgovUGcgOSAwIFIKL0sgOD4+CmVu
ZG9iagoxMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI1IDAgUgovSyAx
MjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTMx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzAgMCBSCi9QZyA5
IDAgUgovSyA5Pj4KZW5kb2JqCjEzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAxMjUgMCBSCi9LIDEzMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoxMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDIgMCBS
Ci9LIFsxMjYgMCBSIDEyOCAwIFIgMTMwIDAgUl0+PgplbmRvYmoKMTM0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzMgMCBSCi9QZyA5IDAgUgovSyAxMD4+CmVu
ZG9iagoxMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTMyIDAgUgovUGcg
OSAwIFIKL0sgWzAgMTM0IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+
XT4+CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDIgMCBS
Ci9LIDEzMyAwIFI+PgplbmRvYmoKMTM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxMzYgMCBSCi9QZyA5IDAgUgovSyAxMT4+CmVuZG9iagoxMzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAxMzcgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzggMCBSCi9QZyA5IDAgUgovSyAxMj4+CmVuZG9i
agoxMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAxMzkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDAgMCBSCi9QZyA5IDAg
UgovSyAxMz4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTM1IDAgUgovSyAxNDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQyIDAgUgov
SyBbMTM2IDAgUiAxMzggMCBSIDE0MCAwIFJdPj4KZW5kb2JqCjQyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDE3IDAgUgovUGcgMiAwIFIKL0sgWzQzIDAgUiA1MCAwIFIg
NTMgMCBSIDYwIDAgUiA2NyAwIFIgNzQgMCBSIDc3IDAgUiA4NCAwIFIgOTEgMCBSIDk4IDAgUiA3
IDEwMSAwIFIgMTExIDAgUiAxMTggMCBSIDEyNSAwIFIgMTMyIDAgUiA8PC9UeXBlIC9NQ1IKL1Bn
IDkgMCBSCi9NQ0lEIDE+PiAxMzUgMCBSXT4+CmVuZG9iagoxNDMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MiAwIFIKL1BnIDkgMCBSCi9LIDE0Pj4KZW5kb2Jq
CjE0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAxNyAwIFIKL1BnIDkgMCBS
Ci9LIFsyIDE0MyAwIFJdPj4KZW5kb2JqCjE0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTQ0IDAgUgovUGcgOSAwIFIKL0sgMTU+PgplbmRvYmoKMTQ0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDE0NSAwIFI+PgplbmRvYmoK
MTQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDYgMCBSCi9Q
ZyA5IDAgUgovSyAxNj4+CmVuZG9iagoxNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE3IDAgUgovSyAxNDcgMCBSPj4KZW5kb2JqCjE0OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAxNz4+CmVu
ZG9iagoxNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAg
UgovUGcgOSAwIFIKL0sgMTg+PgplbmRvYmoKMTUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNTAgMCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxNTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgovSyAxNTEgMCBS
Pj4KZW5kb2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTcgMCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9iagoxNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgovUGcgOSAwIFIKL0sgMjE+PgplbmRvYmoKMTU1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTQgMCBSCi9QZyA5
IDAgUgovSyAyMj4+CmVuZG9iagoxNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE3IDAgUgovSyAxNTUgMCBSPj4KZW5kb2JqCjE1NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAyMz4+CmVuZG9i
agoxNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgov
UGcgOSAwIFIKL0sgMjQ+PgplbmRvYmoKMTU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNTggMCBSCi9QZyA5IDAgUgovSyAyNT4+CmVuZG9iagoxNTggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgovSyAxNTkgMCBSPj4K
ZW5kb2JqCjE2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcg
MCBSCi9QZyA5IDAgUgovSyAyNj4+CmVuZG9iagoxNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgovUGcgOSAwIFIKL0sgMjc+PgplbmRvYmoKMTYzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjIgMCBSCi9QZyA5IDAg
UgovSyAyOD4+CmVuZG9iagoxNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE3IDAgUgovSyAxNjMgMCBSPj4KZW5kb2JqCjE2NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagox
NjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3IDAgUgovUGcg
OSAwIFIKL0sgMzA+PgplbmRvYmoKMTY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xi
bAovUCAxNjcgMCBSCi9QZyA5IDAgUgovSyAzMT4+CmVuZG9iagoxNjkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NyAwIFIKL1BnIDkgMCBSCi9LIDMyPj4KZW5k
b2JqCjE3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY3IDAg
UgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoKMTY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xJCi9QIDE2NiAwIFIKL0sgWzE2OCAwIFIgMTY5IDAgUiAxNzAgMCBSXT4+CmVuZG9iagox
NzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE3MSAwIFIKL1BnIDkgMCBS
Ci9LIDM0Pj4KZW5kb2JqCjE3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTcxIDAgUgovUGcgOSAwIFIKL0sgMzU+PgplbmRvYmoKMTc0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzEgMCBSCi9QZyA5IDAgUgovSyAzNj4+CmVu
ZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTY2IDAgUgovSyBb
MTcyIDAgUiAxNzMgMCBSIDE3NCAwIFJdPj4KZW5kb2JqCjE3NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MYmwKL1AgMTc1IDAgUgovUGcgOSAwIFIKL0sgMzc+PgplbmRvYmoKMTc3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzUgMCBSCi9QZyA5IDAg
UgovSyAzOD4+CmVuZG9iagoxNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE3NSAwIFIKL1BnIDkgMCBSCi9LIDM5Pj4KZW5kb2JqCjE3NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNjYgMCBSCi9LIFsxNzYgMCBSIDE3NyAwIFIgMTc4IDAg
Ul0+PgplbmRvYmoKMTgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNzkg
MCBSCi9QZyA5IDAgUgovSyA0MD4+CmVuZG9iagoxODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE3OSAwIFIKL1BnIDkgMCBSCi9LIDQxPj4KZW5kb2JqCjE4MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc5IDAgUgovUGcgOSAw
IFIKL0sgNDI+PgplbmRvYmoKMTc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9Q
IDE2NiAwIFIKL0sgWzE4MCAwIFIgMTgxIDAgUiAxODIgMCBSXT4+CmVuZG9iagoxNjYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAxNyAwIFIKL0sgWzE2NyAwIFIgMTcxIDAgUiAx
NzUgMCBSIDE3OSAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4K
ZW5kb2JqCjE4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTgz
IDAgUgovUGcgOSAwIFIKL0sgNDM+PgplbmRvYmoKMTgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0gyCi9QIDE3IDAgUgovUGcgOSAwIFIKL0sgWzMgMTg0IDAgUl0+PgplbmRvYmoKMTg3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxODYgMCBSCi9QZyA5IDAgUgov
SyA0ND4+CmVuZG9iagoxODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE4NiAwIFIKL1BnIDkgMCBSCi9LIDQ1Pj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgOSAwIFIKL0sgNDY+PgplbmRv
YmoKMTg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4NSAwIFIKL0sgWzE4
NyAwIFIgMTg4IDAgUiAxODkgMCBSXT4+CmVuZG9iagoxOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTGJsCi9QIDE5MCAwIFIKL1BnIDkgMCBSCi9LIDQ3Pj4KZW5kb2JqCjE5MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkwIDAgUgovUGcgOSAwIFIK
L0sgNDg+PgplbmRvYmoKMTkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxOTAgMCBSCi9QZyA5IDAgUgovSyA0OT4+CmVuZG9iagoxOTAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTEkKL1AgMTg1IDAgUgovSyBbMTkxIDAgUiAxOTIgMCBSIDE5MyAwIFJd
Pj4KZW5kb2JqCjE5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTk0IDAg
UgovUGcgOSAwIFIKL0sgNTA+PgplbmRvYmoKMTk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxOTQgMCBSCi9QZyA5IDAgUgovSyA1MT4+CmVuZG9iagoxOTcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NCAwIFIKL1BnIDkgMCBS
Ci9LIDUyPj4KZW5kb2JqCjE5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAx
ODUgMCBSCi9LIFsxOTUgMCBSIDE5NiAwIFIgMTk3IDAgUl0+PgplbmRvYmoKMTk5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTggMCBSCi9QZyA5IDAgUgovSyA1Mz4+CmVu
ZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5OCAw
IFIKL1BnIDkgMCBSCi9LIDU0Pj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTk4IDAgUgovUGcgOSAwIFIKL0sgNTU+PgplbmRvYmoKMTk4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4NSAwIFIKL0sgWzE5OSAwIFIgMjAw
IDAgUiAyMDEgMCBSXT4+CmVuZG9iagoyMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TGJsCi9QIDIwMiAwIFIKL1BnIDkgMCBSCi9LIDU2Pj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAyIDAgUgovUGcgOSAwIFIKL0sgNTc+Pgpl
bmRvYmoKMjA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDIg
MCBSCi9QZyA5IDAgUgovSyA1OD4+CmVuZG9iagoyMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTEkKL1AgMTg1IDAgUgovSyBbMjAzIDAgUiAyMDQgMCBSIDIwNSAwIFJdPj4KZW5kb2Jq
CjE4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDE3IDAgUgovSyBbMTg2IDAg
UiAxOTAgMCBSIDE5NCAwIFIgMTk4IDAgUiAyMDIgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51
bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoyMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIwNiAwIFIKL1BnIDEzIDAgUgovSyAxND4+CmVuZG9iagoyMDYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMTcgMCBSCi9QZyAxMyAwIFIKL0sgWzAg
MjA3IDAgUl0+PgplbmRvYmoKMjA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMDggMCBSCi9QZyAxMyAwIFIKL0sgMTU+PgplbmRvYmoKMjA4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDIwOSAwIFI+PgplbmRvYmoKMjEzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTIgMCBSCi9QZyAxMyAw
IFIKL0sgMTY+PgplbmRvYmoKMjEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbMSAyMTMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDI1NSk+PgplbmRvYmoKMjE1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTQgMCBSCi9QZyAxMyAwIFIKL0sgMTc+PgplbmRvYmoK
MjE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAg
UgovSyBbMiAyMTUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDI1Nyk+PgplbmRvYmoKMjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMTYgMCBSCi9QZyAxMyAwIFIKL0sgMTg+PgplbmRvYmoKMjE2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbMyAyMTcgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI1OSk+PgplbmRvYmoKMjE5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTggMCBSCi9QZyAx
MyAwIFIKL0sgMTk+PgplbmRvYmoKMjE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbNCAyMTkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDI2MSk+PgplbmRvYmoKMjIxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjAgMCBSCi9QZyAxMyAwIFIKL0sgMjA+PgplbmRv
YmoKMjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1BnIDEz
IDAgUgovSyBbNSAyMjEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUw
MDAwMDI2Myk+PgplbmRvYmoKMjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMjIgMCBSCi9QZyAxMyAwIFIKL0sgMjE+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbNiAyMjMgMCBS
XQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI2NSk+PgplbmRvYmoK
MjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjQgMCBSCi9Q
ZyAxMyAwIFIKL0sgMjI+PgplbmRvYmoKMjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbNyAyMjUgMCBSXQovQSBbPDwvTyAvVGFibGUK
L1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI2Nyk+PgplbmRvYmoKMjI3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjYgMCBSCi9QZyAxMyAwIFIKL0sgMjM+Pgpl
bmRvYmoKMjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1Bn
IDEzIDAgUgovSyBbOCAyMjcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5v
ZGUwMDAwMDI2OSk+PgplbmRvYmoKMjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMjggMCBSCi9QZyAxMyAwIFIKL0sgMjQ+PgplbmRvYmoKMjI4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbOSAyMjkg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3MSk+PgplbmRv
YmoKMjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzAgMCBS
Ci9QZyAxMyAwIFIKL0sgMjU+PgplbmRvYmoKMjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbMTAgMjMxIDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNzMpPj4KZW5kb2JqCjIzMyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMyIDAgUgovUGcgMTMgMCBSCi9LIDI2
Pj4KZW5kb2JqCjIzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMTEgMCBS
Ci9QZyAxMyAwIFIKL0sgWzExIDIzMyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwMjc1KT4+CmVuZG9iagoyMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgMjEwIDAgUgovSyBbMjEyIDAgUiAyMTQgMCBSIDIxNiAwIFIgMjE4IDAgUiAyMjAg
MCBSIDIyMiAwIFIgMjI0IDAgUiAyMjYgMCBSIDIyOCAwIFIgMjMwIDAgUiAyMzIgMCBSXT4+CmVu
ZG9iagoyMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNSAw
IFIKL1BnIDEzIDAgUgovSyAyNz4+CmVuZG9iagoyMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjM0IDAgUgovSyAyMzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI1NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMzcgMCBSCi9QZyAxMyAwIFIKL0sgMjg+PgplbmRvYmoKMjM3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDIzNCAwIFIKL0sgMjM4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI0MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM5IDAgUgovUGcgMTMgMCBSCi9LIDI5Pj4KZW5k
b2JqCjIzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyMzQgMCBSCi9LIDI0
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU5KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNDIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0MSAwIFIKL1BnIDEz
IDAgUgovSyAzMD4+CmVuZG9iagoyNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjM0IDAgUgovSyAyNDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNDMgMCBSCi9QZyAxMyAwIFIKL0sgMzE+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDIzNCAwIFIKL0sgMjQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjQ1IDAgUgovUGcgMTMgMCBSCi9LIDMyPj4KZW5kb2JqCjI0NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyMzQgMCBSCi9LIDI0NiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY1KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNDggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NyAwIFIKL1BnIDEzIDAgUgovSyAz
Mz4+CmVuZG9iagoyNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjM0IDAg
UgovSyAyNDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDkgMCBS
Ci9QZyAxMyAwIFIKL0sgMzQ+PgplbmRvYmoKMjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDIzNCAwIFIKL0sgMjUwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNjkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjUxIDAgUgovUGcgMTMgMCBSCi9LIDM1Pj4KZW5kb2JqCjI1MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyMzQgMCBSCi9LIDI1MiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNTQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MyAwIFIKL1BnIDEzIDAgUgovSyAzNj4+CmVuZG9i
agoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjM0IDAgUgovSyAyNTQg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MyldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTUgMCBSCi9QZyAxMyAw
IFIKL0sgMzc+PgplbmRvYmoKMjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDIzNCAwIFIKL0sgMjU2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjIzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMTAgMCBS
Ci9LIFsyMzUgMCBSIDIzNyAwIFIgMjM5IDAgUiAyNDEgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDcg
MCBSIDI0OSAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NSAwIFJdPj4KZW5kb2JqCjI1OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU4IDAgUgovUGcgMTMgMCBSCi9L
IDM4Pj4KZW5kb2JqCjI1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcg
MCBSCi9LIDI1OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagoyNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MCAw
IFIKL1BnIDEzIDAgUgovSyAzOT4+CmVuZG9iagoyNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjU3IDAgUgovSyAyNjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI1NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNjIgMCBSCi9QZyAxMyAwIFIKL0sgNDA+PgplbmRvYmoKMjYyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1NyAwIFIKL0sgMjYzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY0IDAgUgovUGcgMTMgMCBSCi9LIDQxPj4KZW5k
b2JqCjI2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcgMCBSCi9LIDI2
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYxKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2NiAwIFIKL1BnIDEz
IDAgUgovSyA0Mj4+CmVuZG9iagoyNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjU3IDAgUgovSyAyNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNjggMCBSCi9QZyAxMyAwIFIKL0sgNDM+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI1NyAwIFIKL0sgMjY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNjUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjcwIDAgUgovUGcgMTMgMCBSCi9LIDQ0Pj4KZW5kb2JqCjI3MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcgMCBSCi9LIDI3MSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY3KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MiAwIFIKL1BnIDEzIDAgUgovSyA0
NT4+CmVuZG9iagoyNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU3IDAg
UgovSyAyNzMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzQgMCBS
Ci9QZyAxMyAwIFIKL0sgNDY+PgplbmRvYmoKMjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI1NyAwIFIKL0sgMjc1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjc2IDAgUgovUGcgMTMgMCBSCi9LIDQ3Pj4KZW5kb2JqCjI3NiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcgMCBSCi9LIDI3NyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjczKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3OCAwIFIKL1BnIDEzIDAgUgovSyA0OD4+CmVuZG9i
agoyNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU3IDAgUgovSyAyNzkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIxMCAwIFIKL0sgWzI1OCAwIFIgMjYw
IDAgUiAyNjIgMCBSIDI2NCAwIFIgMjY2IDAgUiAyNjggMCBSIDI3MCAwIFIgMjcyIDAgUiAyNzQg
MCBSIDI3NiAwIFIgMjc4IDAgUl0+PgplbmRvYmoKMjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyODEgMCBSCi9QZyAxMyAwIFIKL0sgNDk+PgplbmRvYmoKMjgx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MCAwIFIKL0sgMjgyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTUpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjgzIDAgUgovUGcgMTMgMCBSCi9L
IDUwPj4KZW5kb2JqCjI4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODAg
MCBSCi9LIDI4NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU3KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagoyODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NSAw
IFIKL1BnIDEzIDAgUgovSyA1MT4+CmVuZG9iagoyODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjgwIDAgUgovSyAyODYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI1OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyODcgMCBSCi9QZyAxMyAwIFIKL0sgNTI+PgplbmRvYmoKMjg3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MCAwIFIKL0sgMjg4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg5IDAgUgovUGcgMTMgMCBSCi9LIDUzPj4KZW5k
b2JqCjI4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODAgMCBSCi9LIDI5
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYzKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5MSAwIFIKL1BnIDEz
IDAgUgovSyA1ND4+CmVuZG9iagoyOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjgwIDAgUgovSyAyOTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyOTMgMCBSCi9QZyAxMyAwIFIKL0sgNTU+PgplbmRvYmoKMjkzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI4MCAwIFIKL0sgMjk0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNjcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjk1IDAgUgovUGcgMTMgMCBSCi9LIDU2Pj4KZW5kb2JqCjI5NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODAgMCBSCi9LIDI5NiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY5KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NyAwIFIKL1BnIDEzIDAgUgovSyA1
Nz4+CmVuZG9iagoyOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgwIDAg
UgovSyAyOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTkgMCBS
Ci9QZyAxMyAwIFIKL0sgNTg+PgplbmRvYmoKMjk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI4MCAwIFIKL0sgMzAwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzAxIDAgUgovUGcgMTMgMCBSCi9LIDU5Pj4KZW5kb2JqCjMwMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODAgMCBSCi9LIDMwMiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgMjEwIDAgUgovSyBbMjgxIDAgUiAyODMgMCBSIDI4NSAwIFIgMjg3
IDAgUiAyODkgMCBSIDI5MSAwIFIgMjkzIDAgUiAyOTUgMCBSIDI5NyAwIFIgMjk5IDAgUiAzMDEg
MCBSXT4+CmVuZG9iagozMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMwNCAwIFIKL1BnIDEzIDAgUgovSyA2MD4+CmVuZG9iagozMDQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzAzIDAgUgovSyAzMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI1NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMDYgMCBSCi9QZyAxMyAwIFIKL0sgNjE+PgplbmRvYmoKMzA2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMyAwIFIKL0sgMzA3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTcpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA4IDAgUgovUGcgMTMgMCBSCi9L
IDYyPj4KZW5kb2JqCjMwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMg
MCBSCi9LIDMwOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU5KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMCAw
IFIKL1BnIDEzIDAgUgovSyA2Mz4+CmVuZG9iagozMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzAzIDAgUgovSyAzMTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI2MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMTIgMCBSCi9QZyAxMyAwIFIKL0sgNjQ+PgplbmRvYmoKMzEyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMyAwIFIKL0sgMzEzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxNSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE0IDAgUgovUGcgMTMgMCBSCi9LIDY1Pj4KZW5k
b2JqCjMxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMgMCBSCi9LIDMx
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY1KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNiAwIFIKL1BnIDEz
IDAgUgovSyA2Nj4+CmVuZG9iagozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzAzIDAgUgovSyAzMTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMTggMCBSCi9QZyAxMyAwIFIKL0sgNjc+PgplbmRvYmoKMzE4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMwMyAwIFIKL0sgMzE5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNjkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzIwIDAgUgovUGcgMTMgMCBSCi9LIDY4Pj4KZW5kb2JqCjMyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMgMCBSCi9LIDMyMSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcxKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyMiAwIFIKL1BnIDEzIDAgUgovSyA2
OT4+CmVuZG9iagozMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAzIDAg
UgovSyAzMjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjQgMCBS
Ci9QZyAxMyAwIFIKL0sgNzA+PgplbmRvYmoKMzI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMwMyAwIFIKL0sgMzI1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCAyMTAgMCBSCi9LIFszMDQgMCBSIDMwNiAwIFIgMzA4IDAgUiAzMTAgMCBSIDMxMiAwIFIgMzE0
IDAgUiAzMTYgMCBSIDMxOCAwIFIgMzIwIDAgUiAzMjIgMCBSIDMyNCAwIFJdPj4KZW5kb2JqCjMy
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI3IDAgUgovUGcg
MTMgMCBSCi9LIDcxPj4KZW5kb2JqCjMyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMjYgMCBSCi9LIDMyOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjU1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMyOSAwIFIKL1BnIDEzIDAgUgovSyA3Mj4+CmVuZG9iagozMjkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzI2IDAgUgovSyAzMzAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI1NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMzEgMCBSCi9QZyAxMyAwIFIKL0sgNzM+PgplbmRvYmoKMzMx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNiAwIFIKL0sgMzMyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTkpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMzIDAgUgovUGcgMTMgMCBSCi9L
IDc0Pj4KZW5kb2JqCjMzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYg
MCBSCi9LIDMzNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYxKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNSAw
IFIKL1BnIDEzIDAgUgovSyA3NT4+CmVuZG9iagozMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzI2IDAgUgovSyAzMzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI2MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMzcgMCBSCi9QZyAxMyAwIFIKL0sgNzY+PgplbmRvYmoKMzM3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNiAwIFIKL0sgMzM4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM5IDAgUgovUGcgMTMgMCBSCi9LIDc3Pj4KZW5k
b2JqCjMzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYgMCBSCi9LIDM0
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY3KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0MSAwIFIKL1BnIDEz
IDAgUgovSyA3OD4+CmVuZG9iagozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzI2IDAgUgovSyAzNDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzNDMgMCBSCi9QZyAxMyAwIFIKL0sgNzk+PgplbmRvYmoKMzQzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMyNiAwIFIKL0sgMzQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzQ1IDAgUgovUGcgMTMgMCBSCi9LIDgwPj4KZW5kb2JqCjM0NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYgMCBSCi9LIDM0NiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjczKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NyAwIFIKL1BnIDEzIDAgUgovSyA4
MT4+CmVuZG9iagozNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI2IDAg
UgovSyAzNDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIxMCAwIFIKL0sgWzMy
NyAwIFIgMzI5IDAgUiAzMzEgMCBSIDMzMyAwIFIgMzM1IDAgUiAzMzcgMCBSIDMzOSAwIFIgMzQx
IDAgUiAzNDMgMCBSIDM0NSAwIFIgMzQ3IDAgUl0+PgplbmRvYmoKMzUxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTAgMCBSCi9QZyAxMyAwIFIKL0sgODI+Pgpl
bmRvYmoKMzUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sg
MzUxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNTUpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUyIDAgUgovUGcg
MTMgMCBSCi9LIDgzPj4KZW5kb2JqCjM1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzNDkgMCBSCi9LIDM1MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjU3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM1NCAwIFIKL1BnIDEzIDAgUgovSyA4ND4+CmVuZG9iagozNTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzQ5IDAgUgovSyAzNTUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI1OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNTYgMCBSCi9QZyAxMyAwIFIKL0sgODU+PgplbmRvYmoKMzU2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sgMzU3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjEpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU4IDAgUgovUGcgMTMgMCBSCi9L
IDg2Pj4KZW5kb2JqCjM1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkg
MCBSCi9LIDM1OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYzKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MCAw
IFIKL1BnIDEzIDAgUgovSyA4Nz4+CmVuZG9iagozNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzQ5IDAgUgovSyAzNjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI2NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNjIgMCBSCi9QZyAxMyAwIFIKL0sgODg+PgplbmRvYmoKMzYyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sgMzYzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY0IDAgUgovUGcgMTMgMCBSCi9LIDg5Pj4KZW5k
b2JqCjM2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkgMCBSCi9LIDM2
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY5KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNjcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2NiAwIFIKL1BnIDEz
IDAgUgovSyA5MD4+CmVuZG9iagozNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzQ5IDAgUgovSyAzNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI3MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzNjggMCBSCi9QZyAxMyAwIFIKL0sgOTE+PgplbmRvYmoKMzY4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sgMzY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzcwIDAgUgovUGcgMTMgMCBSCi9LIDkyPj4KZW5kb2JqCjM3MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkgMCBSCi9LIDM3MSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc1KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjEwIDAgUgovSyBbMzUwIDAgUiAzNTIgMCBSIDM1
NCAwIFIgMzU2IDAgUiAzNTggMCBSIDM2MCAwIFIgMzYyIDAgUiAzNjQgMCBSIDM2NiAwIFIgMzY4
IDAgUiAzNzAgMCBSXT4+CmVuZG9iagoyMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VGFibGUKL1AgMTcgMCBSCi9QZyAxMyAwIFIKL0sgWzIxMSAwIFIgMTIgMjM0IDAgUiAyNTcgMCBS
IDI4MCAwIFIgMzAzIDAgUiAzMjYgMCBSIDM0OSAwIFJdPj4KZW5kb2JqCjM3MyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcyIDAgUgovUGcgMTMgMCBSCi9LIDkz
Pj4KZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAxNyAwIFIK
L1BnIDEzIDAgUgovSyBbMTMgMzczIDAgUl0+PgplbmRvYmoKMzc1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzQgMCBSCi9QZyAxMyAwIFIKL0sgOTQ+PgplbmRv
YmoKMzc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDM3NSAw
IFI+PgplbmRvYmoKMzc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzNzYgMCBSCi9QZyAxMyAwIFIKL0sgOTU+PgplbmRvYmoKMzc4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzYgMCBSCi9QZyAxMyAwIFIKL0sgOTY+PgplbmRv
YmoKMzc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIFszNzcg
MCBSIDM3OCAwIFJdPj4KZW5kb2JqCjM4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzc5IDAgUgovUGcgMTMgMCBSCi9LIDk3Pj4KZW5kb2JqCjM3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDE3IDAgUgovSyAzODAgMCBSPj4KZW5kb2JqCjM4
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzgxIDAgUgovUGcg
MTMgMCBSCi9LIDk4Pj4KZW5kb2JqCjM4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Q
Ci9QIDE3IDAgUgovSyAzODIgMCBSPj4KZW5kb2JqCjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0RvY3VtZW50Ci9MYW5nIChlbikKL1AgMTYgMCBSCi9LIFsxOCAwIFIgMjAgMCBSIDIy
IDAgUiAyNCAwIFIgMzcgMCBSIDM5IDAgUiA0MCAwIFIgNDIgMCBSIDE0MiAwIFIgMTQ0IDAgUiAx
NDYgMCBSIDE0OCAwIFIgMTQ5IDAgUiAxNTAgMCBSIDE1MiAwIFIgMTUzIDAgUiAxNTQgMCBSIDE1
NiAwIFIgMTU3IDAgUiAxNTggMCBSIDE2MCAwIFIgMTYxIDAgUiAxNjIgMCBSIDE2NCAwIFIgMTY1
IDAgUiAxNjYgMCBSIDE4MyAwIFIgMTg1IDAgUiAyMDYgMCBSIDIwOCAwIFIgMjEwIDAgUiAzNzIg
MCBSIDM3NCAwIFIgMzc2IDAgUiAzNzkgMCBSIDM4MSAwIFJdPj4KZW5kb2JqCjM4MyAwIG9iagpb
NDAgMCBSIDQ0IDAgUiA0NiAwIFIgNDggMCBSIDUxIDAgUiA3NSAwIFIgOTkgMCBSIDQyIDAgUiAx
OSAwIFIgMjEgMCBSIDIzIDAgUiAyNiAwIFIgMjcgMCBSIDI4IDAgUiAzMCAwIFIgMzEgMCBSIDMy
IDAgUiAzMyAwIFIgMzQgMCBSIDM1IDAgUiAzNiAwIFIgMzggMCBSIDM5IDAgUiA0MSAwIFIgNDUg
MCBSIDQ3IDAgUiA0OSAwIFIgNTIgMCBSIDU1IDAgUiA1NyAwIFIgNTkgMCBSIDYyIDAgUiA2NCAw
IFIgNjYgMCBSIDY5IDAgUiA3MSAwIFIgNzMgMCBSIDc2IDAgUiA3OSAwIFIgODEgMCBSIDgzIDAg
UiA4NiAwIFIgODggMCBSIDkwIDAgUiA5MyAwIFIgOTUgMCBSIDk3IDAgUiAxMDAgMCBSIDEwMyAw
IFIgMTA1IDAgUiAxMDcgMCBSIDEwOCAwIFIgMTA5IDAgUiAxMTAgMCBSIDExMyAwIFIgMTE1IDAg
UiAxMTcgMCBSXQplbmRvYmoKMzg0IDAgb2JqClsxMzMgMCBSIDQyIDAgUiAxNDIgMCBSIDE4MyAw
IFIgMTIwIDAgUiAxMjIgMCBSIDEyNCAwIFIgMTI3IDAgUiAxMjkgMCBSIDEzMSAwIFIgMTM0IDAg
UiAxMzcgMCBSIDEzOSAwIFIgMTQxIDAgUiAxNDMgMCBSIDE0NSAwIFIgMTQ3IDAgUiAxNDggMCBS
IDE0OSAwIFIgMTUxIDAgUiAxNTIgMCBSIDE1MyAwIFIgMTU1IDAgUiAxNTYgMCBSIDE1NyAwIFIg
MTU5IDAgUiAxNjAgMCBSIDE2MSAwIFIgMTYzIDAgUiAxNjQgMCBSIDE2NSAwIFIgMTY4IDAgUiAx
NjkgMCBSIDE3MCAwIFIgMTcyIDAgUiAxNzMgMCBSIDE3NCAwIFIgMTc2IDAgUiAxNzcgMCBSIDE3
OCAwIFIgMTgwIDAgUiAxODEgMCBSIDE4MiAwIFIgMTg0IDAgUiAxODcgMCBSIDE4OCAwIFIgMTg5
IDAgUiAxOTEgMCBSIDE5MiAwIFIgMTkzIDAgUiAxOTUgMCBSIDE5NiAwIFIgMTk3IDAgUiAxOTkg
MCBSIDIwMCAwIFIgMjAxIDAgUiAyMDMgMCBSIDIwNCAwIFIgMjA1IDAgUl0KZW5kb2JqCjM4NSAw
IG9iagpbMjA2IDAgUiAyMTIgMCBSIDIxNCAwIFIgMjE2IDAgUiAyMTggMCBSIDIyMCAwIFIgMjIy
IDAgUiAyMjQgMCBSIDIyNiAwIFIgMjI4IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjEwIDAgUiAzNzIg
MCBSIDIwNyAwIFIgMjA5IDAgUiAyMTMgMCBSIDIxNSAwIFIgMjE3IDAgUiAyMTkgMCBSIDIyMSAw
IFIgMjIzIDAgUiAyMjUgMCBSIDIyNyAwIFIgMjI5IDAgUiAyMzEgMCBSIDIzMyAwIFIgMjM2IDAg
UiAyMzggMCBSIDI0MCAwIFIgMjQyIDAgUiAyNDQgMCBSIDI0NiAwIFIgMjQ4IDAgUiAyNTAgMCBS
IDI1MiAwIFIgMjU0IDAgUiAyNTYgMCBSIDI1OSAwIFIgMjYxIDAgUiAyNjMgMCBSIDI2NSAwIFIg
MjY3IDAgUiAyNjkgMCBSIDI3MSAwIFIgMjczIDAgUiAyNzUgMCBSIDI3NyAwIFIgMjc5IDAgUiAy
ODIgMCBSIDI4NCAwIFIgMjg2IDAgUiAyODggMCBSIDI5MCAwIFIgMjkyIDAgUiAyOTQgMCBSIDI5
NiAwIFIgMjk4IDAgUiAzMDAgMCBSIDMwMiAwIFIgMzA1IDAgUiAzMDcgMCBSIDMwOSAwIFIgMzEx
IDAgUiAzMTMgMCBSIDMxNSAwIFIgMzE3IDAgUiAzMTkgMCBSIDMyMSAwIFIgMzIzIDAgUiAzMjUg
MCBSIDMyOCAwIFIgMzMwIDAgUiAzMzIgMCBSIDMzNCAwIFIgMzM2IDAgUiAzMzggMCBSIDM0MCAw
IFIgMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzQ4IDAgUiAzNTEgMCBSIDM1MyAwIFIgMzU1IDAg
UiAzNTcgMCBSIDM1OSAwIFIgMzYxIDAgUiAzNjMgMCBSIDM2NSAwIFIgMzY3IDAgUiAzNjkgMCBS
IDM3MSAwIFIgMzczIDAgUiAzNzUgMCBSIDM3NyAwIFIgMzc4IDAgUiAzODAgMCBSIDM4MiAwIFJd
CmVuZG9iagozODYgMCBvYmoKPDwvVHlwZSAvUGFyZW50VHJlZQovTnVtcyBbMCAzODMgMCBSIDEg
Mzg0IDAgUiAyIDM4NSAwIFJdPj4KZW5kb2JqCjM4NyAwIG9iago8PC9MaW1pdHMgWyhub2RlMDAw
MDAwMzgpIChub2RlMDAwMDAyNzUpXQovTmFtZXMgWyhub2RlMDAwMDAwMzgpIDQ0IDAgUiAobm9k
ZTAwMDAwMDQwKSA0NiAwIFIgKG5vZGUwMDAwMDA0MikgNDggMCBSIChub2RlMDAwMDAyNTUpIDIx
MiAwIFIgKG5vZGUwMDAwMDI1NykgMjE0IDAgUiAobm9kZTAwMDAwMjU5KSAyMTYgMCBSIChub2Rl
MDAwMDAyNjEpIDIxOCAwIFIgKG5vZGUwMDAwMDI2MykgMjIwIDAgUiAobm9kZTAwMDAwMjY1KSAy
MjIgMCBSIChub2RlMDAwMDAyNjcpIDIyNCAwIFIgKG5vZGUwMDAwMDI2OSkgMjI2IDAgUiAobm9k
ZTAwMDAwMjcxKSAyMjggMCBSIChub2RlMDAwMDAyNzMpIDIzMCAwIFIgKG5vZGUwMDAwMDI3NSkg
MjMyIDAgUl0+PgplbmRvYmoKMzg4IDAgb2JqCjw8L0tpZHMgWzM4NyAwIFJdPj4KZW5kb2JqCjE2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdFRyZWVSb290Ci9LIDE3IDAgUgovUGFyZW50VHJlZU5leHRL
ZXkgMwovUGFyZW50VHJlZSAzODYgMCBSCi9JRFRyZWUgMzg4IDAgUj4+CmVuZG9iagozODkgMCBv
YmoKPDwvVHlwZSAvQ2F0YWxvZwovUGFnZXMgMTUgMCBSCi9NYXJrSW5mbyA8PC9UeXBlIC9NYXJr
SW5mbwovTWFya2VkIHRydWU+PgovU3RydWN0VHJlZVJvb3QgMTYgMCBSCi9WaWV3ZXJQcmVmZXJl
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
btQPUtN6DRr06l3DzUasktBaTbhrOFDIBeA9zSzPC2PCiZJXZTawWcgih2pL7O12Dk1p7X1jt8Om
doQTPSpNsG+ipzW+gcGzLm23bjX639gtqn8TK3KEnRdTD6TWpFalVqVWpEZSw6kKMR8Zw+uLHj+V
PU4aJcEB75Z2oUKsEdPEmpoao/ohPiVtjArI1et6/RKwI1De+m57+v4/v+9eYdCztY3boAa3wRaj
Le0xnoMEwCEwCzU4TqMAfAWM4yvgS74CNvMV8ChfAaP5Cnim9ft8BSz8d+/VZ1uM534ApI6gSV6o
5WegXNoCtfy+2L+04qd+mscVQi33Qq18GWqlXVArHYFyfjq2lnKglr8NK/k80KRFxt0oAOVDo2b/
n4OXw3C+D3awN8z1aD4DhmMlZJvtXbCDvmHkQQB8SKytDIPtxna+KPY9kyffwQ72NkzFDyGV74KN
vDP45QnQj+eAn3cGL9tmWJPrxtLCyzjiiCOOOOKII4444ogjjjjiiCOOOOKII4444ogjjjjiiCOO
OOKII4444ogjjjjiiCOOOOKII4444ogjjv9XEP+9QxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUcc
ccQRRxxxxNEKyXgf2wXI/Z/um2RRCmVuZHN0cmVhbQplbmRvYmoKMzkxIDAgb2JqCjw8L1R5cGUg
L0ZvbnREZXNjcmlwdG9yCi9Gb250TmFtZSAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRmxhZ3Mg
NAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA5MS43OTY4NzUK
L0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTA2OS4zMzU5
NCAtNDE1LjAzOTA2IDE5NzUuMDk3NyAxMTc1LjI5Mjk3XQovRm9udEZpbGUyIDM5MCAwIFI+Pgpl
bmRvYmoKMzkyIDAgb2JqCjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDM5MSAwIFIKL0Jh
c2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJ
RFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9P
cmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAz
NDguMTQ0NTNdIDggWzEwMDEuOTUzMTMgMCAwIDQ1Ny4wMzEyNSA0NTcuMDMxMjUgMCA4MzcuODkw
NjMgMCA0MTUuMDM5MDYgMzc5Ljg4MjgxIDM2NS4yMzQzOF0gMTkgMjcgNjk1LjgwMDc4IDM0IFs1
ODAuMDc4MTMgMCA3NzMuOTI1NzggNzYyLjIwNzAzIDczMy44ODY3MiA4MzAuMDc4MTMgNjgzLjEw
NTQ3IDY4My4xMDU0NyA4MjAuODAwNzggMCAwIDAgNzc0LjkwMjM0IDYzNy4yMDcwMyA5OTUuMTE3
MTkgODM2LjkxNDA2IDg1MC4wOTc2NiA3MzIuOTEwMTYgODUwLjA5NzY2IDc3MC4wMTk1MyA3MjAu
MjE0ODQgNjgyLjEyODkxIDgxMi4wMTE3MiAwIDExMDMuMDI3MzRdIDY4IFs2NzQuODA0NjkgNzE1
LjgyMDMxIDU5Mi43NzM0NCA3MTUuODIwMzEgNjc4LjIyMjY2IDQzNS4wNTg1OSA3MTUuODIwMzEg
NzExLjkxNDA2IDM0Mi43NzM0NCAwIDY2NS4wMzkwNiAzNDIuNzczNDQgMTA0MS45OTIxOSA3MTEu
OTE0MDYgNjg3LjAxMTcyIDcxNS44MjAzMSAwIDQ5My4xNjQwNiA1OTUuMjE0ODQgNDc4LjAyNzM0
IDcxMS45MTQwNiA2NTEuODU1NDcgOTIzLjgyODEzIDY0NS4wMTk1MyA2NTEuODU1NDcgNTgyLjAz
MTI1XSA5NyAzMjI5IDgzNy44OTA2MyA1MDM3IFs4MTAuMDU4NTkgNzQxLjIxMDk0XV0KL0RXIDA+
PgplbmRvYmoKMzkzIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzNDQ+PiBz
dHJlYW0KeJxdkstugzAQRff+Ci+TReQHkKQSQiIQJBZ9qDQfQPBAkYpBxlnk7ytmaCJ1AdIZ7vhe
MyOyMi9t77n4cGNTgedtb42Deby5BvgVut4ypbnpG78SvpuhnpjIyry6zx6G0rYji2POxSd0/ezd
nW9SM15hy8S7M+B62/HNJau2TFS3afqBAaznkiUJN9Aykb3W01s9ABfYtisNWN/7++6SVU/F130C
rpEVpWlGA/NUN+Bq2wGLpZQy4XFRFEXCwJp/34/UdW2b79qhOkh4LKWWCdKRKCI6E52Q1AkpOCJp
TVQgBSlSdEDaK6TDeaHsJU94rLXSmGd1fuR4xqbjZUae5KIkklpj5WQdEpFnqKh4/kuHRYockjKk
M/ekDEkZ0cX3pIwiKuaUXCcsVkG6kArSpaE4SblegCIv/3bZgcfgmptzYD0uCg5rGVNv4bFL0zgt
XcvzC7hsrTwKZW5kc3RyZWFtCmVuZG9iago0IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUg
L1R5cGUwCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRW5jb2RpbmcgL0lkZW50
aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbMzkyIDAgUl0KL1RvVW5pY29kZSAzOTMgMCBSPj4KZW5k
b2JqCjM5NCAwIG9iago8PC9MZW5ndGgxIDQ3NjgwCi9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5n
dGggMTMyNDc+PiBzdHJlYW0KeJztvQl0VFW2N77PdKcabw0ZK2NlIEwJCQECCGUEZFKjAhI0GCCE
QREUASHSYZCECMiYgBggKiBGxYiKCcQ5ihDo1obYTUM/W4niEJH24RQqJ986txIIdPf/vf7+31pv
fd+qvVP33txbde45++yzh9/dlQACACssAwL5t92Zmn7/oG8tAGgLAEyYNmfKvAljeD4AagGAymkL
H46FWVFZAEwBQLxw3ow5D/ZdOBsArwaAF2ZMmT8PZJABQLzfPOP+xYWrUi4CQMZZgP5PzJw+pSA5
d+xtAOgeAOg3c+b0KZZdkfEAaAAAJMyc8/Aju3r3KQG4736AW0/dP3falJf7v+kBMM8DSL5/zpRH
5oXFSw8CwK8AEPvAlDnT4/Ju+BaA9AVAp+bNnf9w+xmYBIDCxPV5D02fN0j+OwDICgCbCQAYFMDt
7UAAAThfJ+OgB8wEM2Cww5OgAFA3DgEFKBAwqP3Por1/QghAnsOjAKz8l09bb7fmijNdyfm6cQZP
rn26evXn99oG/wQxinHlb62fZHXuf/nUP9aaq54FED3rbJta0QZgACyDPQmAogN78icoxA4AbJII
USjGFACID8DXec+cwuEF4IPYy0RycRfaLs9B5/IBtX/W3vEGcQcxMldAAuACCmLuosEOBKwQCykw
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
agozOTUgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9CQUFBQUErRGVq
YVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9T
dGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRC
Qm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIuNDIxODhdCi9Gb250Rmls
ZTIgMzk0IDAgUj4+CmVuZG9iagozOTYgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0
b3IgMzk1IDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9TdWJ0eXBlIC9DSURGb250
VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAo
QWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5
NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYgMjc0LjkwMjM0IDM5MC4x
MzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44Mzk4NCAzMTcuODcxMDkg
MzM2LjkxNDA2XSAxOSAyOCA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAwIDAgODM3Ljg5MDYzIDAg
MCAwIDY4NC4wODIwMyA2ODYuMDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1MyA2MzEuODM1OTQgNTc1
LjE5NTMxIDc3NC45MDIzNCA3NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45MjE4OCA2NTUuNzYxNzIg
NTU3LjEyODkxIDg2Mi43OTI5NyA3NDguMDQ2ODggNzg3LjEwOTM4IDYwMy4wMjczNCAwIDY5NC44
MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45MzM1OSA2ODQuMDgyMDMgOTg4Ljc2OTUzXSA2
OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYzIDYxNS4yMzQzOCAzNTIu
MDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcuODMyMDMgMjc3LjgzMjAzIDU3OS4xMDE1NiAy
NzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0Ljc2NTYzIDYzNC43NjU2
MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYgNTkxLjc5Njg4IDgxNy44
NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45MDIzNF0gMTE1IFs4MzcuODkwNjNdIDEyMSBb
MzE3Ljg3MTA5XSAxNTMgMzIyOSA4MzcuODkwNjMgNTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSAw
IDk2Ni43OTY4OF1dCi9EVyAxMDAwPj4KZW5kb2JqCjM5NyAwIG9iago8PC9GaWx0ZXIgL0ZsYXRl
RGVjb2RlCi9MZW5ndGggMzMzPj4gc3RyZWFtCnicXZLNboMwDIDveYoc20OV8NcWCUUqMCQO+9FY
H4CCYZFGiEJ66NtP2F0r7UCsz7GTTzGiqMvaaM/Fh5u7BjwftOkdLPPVdcAvMGrDgpD3uvN3wrWb
WstEUZfNbfEw1WaYWZZxLj5h1It3N7459fMFtky8ux6cNiPfnItmy0RztfYHJjCeS6YU72Fgonht
7Vs7ARfYtqt7MF772+5cNM+Kr5sFHiIHZNPNPSy27cC1ZgSWSSml4llVVZViYPp/+0fqugzdd+uw
OlI8kzKUilFYKSqR9jnSKUU6UGUeEKVEB6SUqEQq0lLxLAyDULEsiPJ49cllhD73m/d/Hk/tIx4h
C/JJ8Fz5ghSUlMxJMiZJ8onJJ0ooecKQhJiMqTKh9n1APoHiawhJS961SGR9sXWyj3F0V+fAeBw/
jmB9fG3g8YfY2a5d6/cLLnak/wplbmRzdHJlYW0KZW5kb2JqCjUgMCBvYmoKPDwvVHlwZSAvRm9u
dAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovRW5jb2Rpbmcg
L0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbMzk2IDAgUl0KL1RvVW5pY29kZSAzOTcgMCBS
Pj4KZW5kb2JqCnhyZWYKMCAzOTgKMDAwMDAwMDAwMCA2NTUzNSBmIAowMDAwMDAwMDE1IDAwMDAw
IG4gCjAwMDAwNDk0NDMgMDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAwMCBuIAowMDAwMTA1OTg5IDAw
MDAwIG4gCjAwMDAxMjExMDUgMDAwMDAgbiAKMDAwMDAwMDY5MiAwMDAwMCBuIAowMDAwMDAwMzI0
IDAwMDAwIG4gCjAwMDAwMjIzNTYgMDAwMDAgbiAKMDAwMDA0OTcwNiAwMDAwMCBuIAowMDAwMDI5
MzQ4IDAwMDAwIG4gCjAwMDAwMjk0MjUgMDAwMDAgbiAKMDAwMDAyOTUwNCAwMDAwMCBuIAowMDAw
MDQ5OTcxIDAwMDAwIG4gCjAwMDAwNDQyMTkgMDAwMDAgbiAKMDAwMDA1MDIxMyAwMDAwMCBuIAow
MDAwMDkyNzk0IDAwMDAwIG4gCjAwMDAwOTAyMDUgMDAwMDAgbiAKMDAwMDA1MDM1OSAwMDAwMCBu
IAowMDAwMDUwMjgyIDAwMDAwIG4gCjAwMDAwNTA1MDEgMDAwMDAgbiAKMDAwMDA1MDQyNCAwMDAw
MCBuIAowMDAwMDUwNjUxIDAwMDAwIG4gCjAwMDAwNTA1NzMgMDAwMDAgbiAKMDAwMDA1MTY3MyAw
MDAwMCBuIAowMDAwMDUwOTQzIDAwMDAwIG4gCjAwMDAwNTA3MTUgMDAwMDAgbiAKMDAwMDA1MDc4
NyAwMDAwMCBuIAowMDAwMDUwODY1IDAwMDAwIG4gCjAwMDAwNTE1NjQgMDAwMDAgbiAKMDAwMDA1
MTAyNCAwMDAwMCBuIAowMDAwMDUxMDk2IDAwMDAwIG4gCjAwMDAwNTExNzQgMDAwMDAgbiAKMDAw
MDA1MTI1MiAwMDAwMCBuIAowMDAwMDUxMzMwIDAwMDAwIG4gCjAwMDAwNTE0MDggMDAwMDAgbiAK
MDAwMDA1MTQ4NiAwMDAwMCBuIAowMDAwMDUxODYzIDAwMDAwIG4gCjAwMDAwNTE3ODUgMDAwMDAg
biAKMDAwMDA1MTkyNyAwMDAwMCBuIAowMDAwMDUyMTA0IDAwMDAwIG4gCjAwMDAwNTIwMjYgMDAw
MDAgbiAKMDAwMDA2MzQyMSAwMDAwMCBuIAowMDAwMDUyOTYzIDAwMDAwIG4gCjAwMDAwNTIyNjEg
MDAwMDAgbiAKMDAwMDA1MjE4MyAwMDAwMCBuIAowMDAwMDUyNTIxIDAwMDAwIG4gCjAwMDAwNTI0
NDMgMDAwMDAgbiAKMDAwMDA1Mjc4MSAwMDAwMCBuIAowMDAwMDUyNzAzIDAwMDAwIG4gCjAwMDAw
NTMyOTYgMDAwMDAgbiAKMDAwMDA1MzEyMiAwMDAwMCBuIAowMDAwMDUzMDQ0IDAwMDAwIG4gCjAw
MDAwNTQwNzUgMDAwMDAgbiAKMDAwMDA1MzQzOSAwMDAwMCBuIAowMDAwMDUzMzYxIDAwMDAwIG4g
CjAwMDAwNTM2NzcgMDAwMDAgbiAKMDAwMDA1MzU5OSAwMDAwMCBuIAowMDAwMDUzOTE1IDAwMDAw
IG4gCjAwMDAwNTM4MzcgMDAwMDAgbiAKMDAwMDA1NDg3MCAwMDAwMCBuIAowMDAwMDU0MjM0IDAw
MDAwIG4gCjAwMDAwNTQxNTYgMDAwMDAgbiAKMDAwMDA1NDQ3MiAwMDAwMCBuIAowMDAwMDU0Mzk0
IDAwMDAwIG4gCjAwMDAwNTQ3MTAgMDAwMDAgbiAKMDAwMDA1NDYzMiAwMDAwMCBuIAowMDAwMDU1
NjY1IDAwMDAwIG4gCjAwMDAwNTUwMjkgMDAwMDAgbiAKMDAwMDA1NDk1MSAwMDAwMCBuIAowMDAw
MDU1MjY3IDAwMDAwIG4gCjAwMDAwNTUxODkgMDAwMDAgbiAKMDAwMDA1NTUwNSAwMDAwMCBuIAow
MDAwMDU1NDI3IDAwMDAwIG4gCjAwMDAwNTU5OTggMDAwMDAgbiAKMDAwMDA1NTgyNCAwMDAwMCBu
IAowMDAwMDU1NzQ2IDAwMDAwIG4gCjAwMDAwNTY3NzcgMDAwMDAgbiAKMDAwMDA1NjE0MSAwMDAw
MCBuIAowMDAwMDU2MDYzIDAwMDAwIG4gCjAwMDAwNTYzNzkgMDAwMDAgbiAKMDAwMDA1NjMwMSAw
MDAwMCBuIAowMDAwMDU2NjE3IDAwMDAwIG4gCjAwMDAwNTY1MzkgMDAwMDAgbiAKMDAwMDA1NzU3
MiAwMDAwMCBuIAowMDAwMDU2OTM2IDAwMDAwIG4gCjAwMDAwNTY4NTggMDAwMDAgbiAKMDAwMDA1
NzE3NCAwMDAwMCBuIAowMDAwMDU3MDk2IDAwMDAwIG4gCjAwMDAwNTc0MTIgMDAwMDAgbiAKMDAw
MDA1NzMzNCAwMDAwMCBuIAowMDAwMDU4MzY3IDAwMDAwIG4gCjAwMDAwNTc3MzEgMDAwMDAgbiAK
MDAwMDA1NzY1MyAwMDAwMCBuIAowMDAwMDU3OTY5IDAwMDAwIG4gCjAwMDAwNTc4OTEgMDAwMDAg
biAKMDAwMDA1ODIwNyAwMDAwMCBuIAowMDAwMDU4MTI5IDAwMDAwIG4gCjAwMDAwNTg3MDIgMDAw
MDAgbiAKMDAwMDA1ODUyNyAwMDAwMCBuIAowMDAwMDU4NDQ4IDAwMDAwIG4gCjAwMDAwNTk3NjIg
MDAwMDAgbiAKMDAwMDA1ODg0NyAwMDAwMCBuIAowMDAwMDU4NzY3IDAwMDAwIG4gCjAwMDAwNTkw
OTAgMDAwMDAgbiAKMDAwMDA1OTAxMCAwMDAwMCBuIAowMDAwMDU5NTczIDAwMDAwIG4gCjAwMDAw
NTkyNTMgMDAwMDAgbiAKMDAwMDA1OTMzMyAwMDAwMCBuIAowMDAwMDU5NDEzIDAwMDAwIG4gCjAw
MDAwNTk0OTMgMDAwMDAgbiAKMDAwMDA2MDU3NiAwMDAwMCBuIAowMDAwMDU5OTI3IDAwMDAwIG4g
CjAwMDAwNTk4NDcgMDAwMDAgbiAKMDAwMDA2MDE3MCAwMDAwMCBuIAowMDAwMDYwMDkwIDAwMDAw
IG4gCjAwMDAwNjA0MTMgMDAwMDAgbiAKMDAwMDA2MDMzMyAwMDAwMCBuIAowMDAwMDYxMzg3IDAw
MDAwIG4gCjAwMDAwNjA3NDAgMDAwMDAgbiAKMDAwMDA2MDY2MSAwMDAwMCBuIAowMDAwMDYwOTgy
IDAwMDAwIG4gCjAwMDAwNjA5MDMgMDAwMDAgbiAKMDAwMDA2MTIyNCAwMDAwMCBuIAowMDAwMDYx
MTQ1IDAwMDAwIG4gCjAwMDAwNjIxOTggMDAwMDAgbiAKMDAwMDA2MTU1MSAwMDAwMCBuIAowMDAw
MDYxNDcyIDAwMDAwIG4gCjAwMDAwNjE3OTMgMDAwMDAgbiAKMDAwMDA2MTcxNCAwMDAwMCBuIAow
MDAwMDYyMDM1IDAwMDAwIG4gCjAwMDAwNjE5NTYgMDAwMDAgbiAKMDAwMDA2MjU0MCAwMDAwMCBu
IAowMDAwMDYyMzYzIDAwMDAwIG4gCjAwMDAwNjIyODMgMDAwMDAgbiAKMDAwMDA2MzMzNiAwMDAw
MCBuIAowMDAwMDYyNjg3IDAwMDAwIG4gCjAwMDAwNjI2MDcgMDAwMDAgbiAKMDAwMDA2MjkzMCAw
MDAwMCBuIAowMDAwMDYyODUwIDAwMDAwIG4gCjAwMDAwNjMxNzMgMDAwMDAgbiAKMDAwMDA2MzA5
MyAwMDAwMCBuIAowMDAwMDYzNzI3IDAwMDAwIG4gCjAwMDAwNjM2NDcgMDAwMDAgbiAKMDAwMDA2
Mzg4OCAwMDAwMCBuIAowMDAwMDYzODA4IDAwMDAwIG4gCjAwMDAwNjQwMzQgMDAwMDAgbiAKMDAw
MDA2Mzk1NCAwMDAwMCBuIAowMDAwMDY0MTA4IDAwMDAwIG4gCjAwMDAwNjQxODcgMDAwMDAgbiAK
MDAwMDA2NDM0NiAwMDAwMCBuIAowMDAwMDY0MjY2IDAwMDAwIG4gCjAwMDAwNjQ0MjAgMDAwMDAg
biAKMDAwMDA2NDQ5OSAwMDAwMCBuIAowMDAwMDY0NjU4IDAwMDAwIG4gCjAwMDAwNjQ1NzggMDAw
MDAgbiAKMDAwMDA2NDczMiAwMDAwMCBuIAowMDAwMDY0ODExIDAwMDAwIG4gCjAwMDAwNjQ5NzAg
MDAwMDAgbiAKMDAwMDA2NDg5MCAwMDAwMCBuIAowMDAwMDY1MDQ0IDAwMDAwIG4gCjAwMDAwNjUx
MjMgMDAwMDAgbiAKMDAwMDA2NTI4MiAwMDAwMCBuIAowMDAwMDY1MjAyIDAwMDAwIG4gCjAwMDAw
NjUzNTYgMDAwMDAgbiAKMDAwMDA2NTQzNSAwMDAwMCBuIAowMDAwMDY2Nzk0IDAwMDAwIG4gCjAw
MDAwNjU3NDggMDAwMDAgbiAKMDAwMDA2NTUxNCAwMDAwMCBuIAowMDAwMDY1NTg4IDAwMDAwIG4g
CjAwMDAwNjU2NjggMDAwMDAgbiAKMDAwMDA2NjA2OCAwMDAwMCBuIAowMDAwMDY1ODM0IDAwMDAw
IG4gCjAwMDAwNjU5MDggMDAwMDAgbiAKMDAwMDA2NTk4OCAwMDAwMCBuIAowMDAwMDY2Mzg4IDAw
MDAwIG4gCjAwMDAwNjYxNTQgMDAwMDAgbiAKMDAwMDA2NjIyOCAwMDAwMCBuIAowMDAwMDY2MzA4
IDAwMDAwIG4gCjAwMDAwNjY3MDggMDAwMDAgbiAKMDAwMDA2NjQ3NCAwMDAwMCBuIAowMDAwMDY2
NTQ4IDAwMDAwIG4gCjAwMDAwNjY2MjggMDAwMDAgbiAKMDAwMDA2NzAwNSAwMDAwMCBuIAowMDAw
MDY2OTI1IDAwMDAwIG4gCjAwMDAwNjg2ODYgMDAwMDAgbiAKMDAwMDA2NzMyMCAwMDAwMCBuIAow
MDAwMDY3MDg2IDAwMDAwIG4gCjAwMDAwNjcxNjAgMDAwMDAgbiAKMDAwMDA2NzI0MCAwMDAwMCBu
IAowMDAwMDY3NjQwIDAwMDAwIG4gCjAwMDAwNjc0MDYgMDAwMDAgbiAKMDAwMDA2NzQ4MCAwMDAw
MCBuIAowMDAwMDY3NTYwIDAwMDAwIG4gCjAwMDAwNjc5NjAgMDAwMDAgbiAKMDAwMDA2NzcyNiAw
MDAwMCBuIAowMDAwMDY3ODAwIDAwMDAwIG4gCjAwMDAwNjc4ODAgMDAwMDAgbiAKMDAwMDA2ODI4
MCAwMDAwMCBuIAowMDAwMDY4MDQ2IDAwMDAwIG4gCjAwMDAwNjgxMjAgMDAwMDAgbiAKMDAwMDA2
ODIwMCAwMDAwMCBuIAowMDAwMDY4NjAwIDAwMDAwIG4gCjAwMDAwNjgzNjYgMDAwMDAgbiAKMDAw
MDA2ODQ0MCAwMDAwMCBuIAowMDAwMDY4NTIwIDAwMDAwIG4gCjAwMDAwNjg5MDYgMDAwMDAgbiAK
MDAwMDA2ODgyNSAwMDAwMCBuIAowMDAwMDY5MDY5IDAwMDAwIG4gCjAwMDAwNjg5ODggMDAwMDAg
biAKMDAwMDA4OTIyOCAwMDAwMCBuIAowMDAwMDcyMDc0IDAwMDAwIG4gCjAwMDAwNjkyMTYgMDAw
MDAgbiAKMDAwMDA2OTEzNSAwMDAwMCBuIAowMDAwMDY5NDgzIDAwMDAwIG4gCjAwMDAwNjk0MDIg
MDAwMDAgbiAKMDAwMDA2OTc1MCAwMDAwMCBuIAowMDAwMDY5NjY5IDAwMDAwIG4gCjAwMDAwNzAw
MTcgMDAwMDAgbiAKMDAwMDA2OTkzNiAwMDAwMCBuIAowMDAwMDcwMjg0IDAwMDAwIG4gCjAwMDAw
NzAyMDMgMDAwMDAgbiAKMDAwMDA3MDU1MSAwMDAwMCBuIAowMDAwMDcwNDcwIDAwMDAwIG4gCjAw
MDAwNzA4MTggMDAwMDAgbiAKMDAwMDA3MDczNyAwMDAwMCBuIAowMDAwMDcxMDg1IDAwMDAwIG4g
CjAwMDAwNzEwMDQgMDAwMDAgbiAKMDAwMDA3MTM1MiAwMDAwMCBuIAowMDAwMDcxMjcxIDAwMDAw
IG4gCjAwMDAwNzE2MTkgMDAwMDAgbiAKMDAwMDA3MTUzOCAwMDAwMCBuIAowMDAwMDcxODg3IDAw
MDAwIG4gCjAwMDAwNzE4MDYgMDAwMDAgbiAKMDAwMDA3NDkwOCAwMDAwMCBuIAowMDAwMDcyMzA1
IDAwMDAwIG4gCjAwMDAwNzIyMjQgMDAwMDAgbiAKMDAwMDA3MjU0OSAwMDAwMCBuIAowMDAwMDcy
NDY4IDAwMDAwIG4gCjAwMDAwNzI3OTMgMDAwMDAgbiAKMDAwMDA3MjcxMiAwMDAwMCBuIAowMDAw
MDczMDM3IDAwMDAwIG4gCjAwMDAwNzI5NTYgMDAwMDAgbiAKMDAwMDA3MzI4MSAwMDAwMCBuIAow
MDAwMDczMjAwIDAwMDAwIG4gCjAwMDAwNzM1MjUgMDAwMDAgbiAKMDAwMDA3MzQ0NCAwMDAwMCBu
IAowMDAwMDczNzY5IDAwMDAwIG4gCjAwMDAwNzM2ODggMDAwMDAgbiAKMDAwMDA3NDAxMyAwMDAw
MCBuIAowMDAwMDczOTMyIDAwMDAwIG4gCjAwMDAwNzQyNTcgMDAwMDAgbiAKMDAwMDA3NDE3NiAw
MDAwMCBuIAowMDAwMDc0NTAxIDAwMDAwIG4gCjAwMDAwNzQ0MjAgMDAwMDAgbiAKMDAwMDA3NDc0
NSAwMDAwMCBuIAowMDAwMDc0NjY0IDAwMDAwIG4gCjAwMDAwNzc3NDIgMDAwMDAgbiAKMDAwMDA3
NTEzOSAwMDAwMCBuIAowMDAwMDc1MDU4IDAwMDAwIG4gCjAwMDAwNzUzODMgMDAwMDAgbiAKMDAw
MDA3NTMwMiAwMDAwMCBuIAowMDAwMDc1NjI3IDAwMDAwIG4gCjAwMDAwNzU1NDYgMDAwMDAgbiAK
MDAwMDA3NTg3MSAwMDAwMCBuIAowMDAwMDc1NzkwIDAwMDAwIG4gCjAwMDAwNzYxMTUgMDAwMDAg
biAKMDAwMDA3NjAzNCAwMDAwMCBuIAowMDAwMDc2MzU5IDAwMDAwIG4gCjAwMDAwNzYyNzggMDAw
MDAgbiAKMDAwMDA3NjYwMyAwMDAwMCBuIAowMDAwMDc2NTIyIDAwMDAwIG4gCjAwMDAwNzY4NDcg
MDAwMDAgbiAKMDAwMDA3Njc2NiAwMDAwMCBuIAowMDAwMDc3MDkxIDAwMDAwIG4gCjAwMDAwNzcw
MTAgMDAwMDAgbiAKMDAwMDA3NzMzNSAwMDAwMCBuIAowMDAwMDc3MjU0IDAwMDAwIG4gCjAwMDAw
Nzc1NzkgMDAwMDAgbiAKMDAwMDA3NzQ5OCAwMDAwMCBuIAowMDAwMDgwNTc2IDAwMDAwIG4gCjAw
MDAwNzc5NzMgMDAwMDAgbiAKMDAwMDA3Nzg5MiAwMDAwMCBuIAowMDAwMDc4MjE3IDAwMDAwIG4g
CjAwMDAwNzgxMzYgMDAwMDAgbiAKMDAwMDA3ODQ2MSAwMDAwMCBuIAowMDAwMDc4MzgwIDAwMDAw
IG4gCjAwMDAwNzg3MDUgMDAwMDAgbiAKMDAwMDA3ODYyNCAwMDAwMCBuIAowMDAwMDc4OTQ5IDAw
MDAwIG4gCjAwMDAwNzg4NjggMDAwMDAgbiAKMDAwMDA3OTE5MyAwMDAwMCBuIAowMDAwMDc5MTEy
IDAwMDAwIG4gCjAwMDAwNzk0MzcgMDAwMDAgbiAKMDAwMDA3OTM1NiAwMDAwMCBuIAowMDAwMDc5
NjgxIDAwMDAwIG4gCjAwMDAwNzk2MDAgMDAwMDAgbiAKMDAwMDA3OTkyNSAwMDAwMCBuIAowMDAw
MDc5ODQ0IDAwMDAwIG4gCjAwMDAwODAxNjkgMDAwMDAgbiAKMDAwMDA4MDA4OCAwMDAwMCBuIAow
MDAwMDgwNDEzIDAwMDAwIG4gCjAwMDAwODAzMzIgMDAwMDAgbiAKMDAwMDA4MzQxMCAwMDAwMCBu
IAowMDAwMDgwODA3IDAwMDAwIG4gCjAwMDAwODA3MjYgMDAwMDAgbiAKMDAwMDA4MTA1MSAwMDAw
MCBuIAowMDAwMDgwOTcwIDAwMDAwIG4gCjAwMDAwODEyOTUgMDAwMDAgbiAKMDAwMDA4MTIxNCAw
MDAwMCBuIAowMDAwMDgxNTM5IDAwMDAwIG4gCjAwMDAwODE0NTggMDAwMDAgbiAKMDAwMDA4MTc4
MyAwMDAwMCBuIAowMDAwMDgxNzAyIDAwMDAwIG4gCjAwMDAwODIwMjcgMDAwMDAgbiAKMDAwMDA4
MTk0NiAwMDAwMCBuIAowMDAwMDgyMjcxIDAwMDAwIG4gCjAwMDAwODIxOTAgMDAwMDAgbiAKMDAw
MDA4MjUxNSAwMDAwMCBuIAowMDAwMDgyNDM0IDAwMDAwIG4gCjAwMDAwODI3NTkgMDAwMDAgbiAK
MDAwMDA4MjY3OCAwMDAwMCBuIAowMDAwMDgzMDAzIDAwMDAwIG4gCjAwMDAwODI5MjIgMDAwMDAg
biAKMDAwMDA4MzI0NyAwMDAwMCBuIAowMDAwMDgzMTY2IDAwMDAwIG4gCjAwMDAwODYyNDQgMDAw
MDAgbiAKMDAwMDA4MzY0MSAwMDAwMCBuIAowMDAwMDgzNTYwIDAwMDAwIG4gCjAwMDAwODM4ODUg
MDAwMDAgbiAKMDAwMDA4MzgwNCAwMDAwMCBuIAowMDAwMDg0MTI5IDAwMDAwIG4gCjAwMDAwODQw
NDggMDAwMDAgbiAKMDAwMDA4NDM3MyAwMDAwMCBuIAowMDAwMDg0MjkyIDAwMDAwIG4gCjAwMDAw
ODQ2MTcgMDAwMDAgbiAKMDAwMDA4NDUzNiAwMDAwMCBuIAowMDAwMDg0ODYxIDAwMDAwIG4gCjAw
MDAwODQ3ODAgMDAwMDAgbiAKMDAwMDA4NTEwNSAwMDAwMCBuIAowMDAwMDg1MDI0IDAwMDAwIG4g
CjAwMDAwODUzNDkgMDAwMDAgbiAKMDAwMDA4NTI2OCAwMDAwMCBuIAowMDAwMDg1NTkzIDAwMDAw
IG4gCjAwMDAwODU1MTIgMDAwMDAgbiAKMDAwMDA4NTgzNyAwMDAwMCBuIAowMDAwMDg1NzU2IDAw
MDAwIG4gCjAwMDAwODYwODEgMDAwMDAgbiAKMDAwMDA4NjAwMCAwMDAwMCBuIAowMDAwMDg5MDc4
IDAwMDAwIG4gCjAwMDAwODY0NzUgMDAwMDAgbiAKMDAwMDA4NjM5NCAwMDAwMCBuIAowMDAwMDg2
NzE5IDAwMDAwIG4gCjAwMDAwODY2MzggMDAwMDAgbiAKMDAwMDA4Njk2MyAwMDAwMCBuIAowMDAw
MDg2ODgyIDAwMDAwIG4gCjAwMDAwODcyMDcgMDAwMDAgbiAKMDAwMDA4NzEyNiAwMDAwMCBuIAow
MDAwMDg3NDUxIDAwMDAwIG4gCjAwMDAwODczNzAgMDAwMDAgbiAKMDAwMDA4NzY5NSAwMDAwMCBu
IAowMDAwMDg3NjE0IDAwMDAwIG4gCjAwMDAwODc5MzkgMDAwMDAgbiAKMDAwMDA4Nzg1OCAwMDAw
MCBuIAowMDAwMDg4MTgzIDAwMDAwIG4gCjAwMDAwODgxMDIgMDAwMDAgbiAKMDAwMDA4ODQyNyAw
MDAwMCBuIAowMDAwMDg4MzQ2IDAwMDAwIG4gCjAwMDAwODg2NzEgMDAwMDAgbiAKMDAwMDA4ODU5
MCAwMDAwMCBuIAowMDAwMDg4OTE1IDAwMDAwIG4gCjAwMDAwODg4MzQgMDAwMDAgbiAKMDAwMDA4
OTQ0MyAwMDAwMCBuIAowMDAwMDg5MzYyIDAwMDAwIG4gCjAwMDAwODk2MDcgMDAwMDAgbiAKMDAw
MDA4OTUyNiAwMDAwMCBuIAowMDAwMDg5ODM1IDAwMDAwIG4gCjAwMDAwODk2NzMgMDAwMDAgbiAK
MDAwMDA4OTc1NCAwMDAwMCBuIAowMDAwMDg5OTkyIDAwMDAwIG4gCjAwMDAwODk5MTEgMDAwMDAg
biAKMDAwMDA5MDEzOSAwMDAwMCBuIAowMDAwMDkwMDU4IDAwMDAwIG4gCjAwMDAwOTA1NjIgMDAw
MDAgbiAKMDAwMDA5MDk5MCAwMDAwMCBuIAowMDAwMDkxNDgwIDAwMDAwIG4gCjAwMDAwOTIyOTEg
MDAwMDAgbiAKMDAwMDA5MjM2OCAwMDAwMCBuIAowMDAwMDkyNzU3IDAwMDAwIG4gCjAwMDAwOTI5
MDMgMDAwMDAgbiAKMDAwMDA5MzEwMCAwMDAwMCBuIAowMDAwMTA0NDYzIDAwMDAwIG4gCjAwMDAx
MDQ3MTUgMDAwMDAgbiAKMDAwMDEwNTU3MyAwMDAwMCBuIAowMDAwMTA2MTM4IDAwMDAwIG4gCjAw
MDAxMTk0NzQgMDAwMDAgbiAKMDAwMDExOTcyMCAwMDAwMCBuIAowMDAwMTIwNzAwIDAwMDAwIG4g
CnRyYWlsZXIKPDwvU2l6ZSAzOTgKL1Jvb3QgMzg5IDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJl
ZgoxMjEyNDkKJSVFT0YK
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
