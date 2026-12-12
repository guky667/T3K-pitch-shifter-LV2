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
  lv2:minorVersion 4 ; lv2:microVersion 0 ;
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
  <svg class="r3k-svg" viewBox="0 0 320 580" width="320" height="580" aria-hidden="true">
    <rect x="8" y="8" width="304" height="564" rx="6" fill="none" stroke="#cfb47e" stroke-opacity=".3"/>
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
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:580px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:245px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:580px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
.mod-pedal.r3k{{{cns}}} .r3k-hd{display:flex;justify-content:space-between;align-items:baseline;padding:0 4px;margin-bottom:10px}
.mod-pedal.r3k{{{cns}}} .r3k-hd b{font-size:15px;letter-spacing:2px;color:#dcc08c}
.mod-pedal.r3k{{{cns}}} .r3k-hd span{font-size:9px;letter-spacing:1.4px;color:rgba(200,206,216,.65);text-transform:uppercase}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin:10px 2px 0;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-r4{margin:12px 50px 0;justify-content:space-between}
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
.mod-pedal.r3k{{{cns}}} .r3k-scr{position:relative;margin:14px 4px 0;width:288px;height:88px;flex:none;padding:5px 6px 0;border-radius:6px;background:#0b0c0f;border:1px solid rgba(207,180,126,.28);box-shadow:inset 0 1px 6px rgba(0,0,0,.8)}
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJECAMAAABQNw0TAAADAFBMVEXYxrHDtJuopKCUkY20dHFy
cmpmanNkZVPSV1hiXlVcVEBZXGFXV09TVVlQUVRNT1M3Ul9lSERKS01ISUtGSExFRUZDRUtDRENC
PztBOi9BOi08QUY7PUQ6PUQ+PTo0PUU/Ozc5Oz1NLzI6MzE4NTM3Nzk3NDA2MS41NDM1Mi81MC4z
NDcxMjQyMTAxLy0zLiMxLikwLiowLSkvLSkwKikrLzQrLC8rKywrKiorKSUoKSwmKC4mKC0kKC4o
JyglJy4lJy0lJywlJysjJywwJSoqJSclJiwmJSgkJi0kJiwkJSwkJiskJiokJSskJSkjJisjJSsj
JSojJCojJCgiJSoiJCoiJCkiJCgfJComIyciIykiIychIykhIyghIychIighIicgIyggIikgIigg
IicgIiYeIicjISUgIScgISYgISQgICQfIScfISYfISUfICYfICUfICMfHyIeISUeICYeICUeICQe
HyUeHyQeHyMeHiMdICQdHyUdHyQdHyMdHiQdHiMdHiIdHSIYICUcHiQcHiMcHiIbHiIcHiAcHSMc
HSIcHSEbHSIbHSEbHSAWHSMdHCEbHCIbHCEbHB8aHCEaHCAaHB8aGyEaGyAaGx8aGx4ZHCAZGyAZ
Gx8ZGx4YGx8aGh4ZGh8ZGh4ZGh0ZGR0YGh8YGh4YGh0YGR4YGR0YGRwYGBwVGyAXGR4XGR0XGRwU
GR4XGB0XGBwXGBsWGBwWGBsTGB0XFxwWFxwWFxsWFxoVFxsVFxoSFx0WFhoVFhsVFhoVFhkVFRkU
FhoUFhkUFhgUFRoUFRkUFRgUFBgTFRgTFBkTFBgTFBcSFBcTExcSExcSExYSExURExYSEhUREhUR
ERQQEhUQERUQERQQERMPERQQEBMPEBQPEBMPEBIOEBIPDxIODxMODxIODxANDhAMDhAMDRAMDQ8L
DQ8MDA4LDA8LDA0LCw4KCw4KCwwKCgsJCg0JCgsJCQwICQwJCQoICAsICAgHCAkHBwkHBwgHBwcG
BwkGBggGBgYFBgcl9/QLAAC8IUlEQVR42u39D3xTR5rnCwOOTcb+EG8cx4HYbLdJTD5gT8iftrv5
03lDNk2WS0PbMHZPjBUz12Kw0wg72chWcke2yLS0QVg907KVkTKINxK0sGCvPBbmxsK8YIMndggm
OEAypLNhMg073JAb2OywZOJZ9n3q3zlV59SRZEKS3rmpSlnElurUefQ733qeqjp1ph0bGRkdPT7Y
FwuFAqFgyI+LkoO4QPaR4vcFfX6Uvbh0QxGyTyg+b7eHFC8u3R5vJ1+8Hq/bi1474XWqhX2O1MPX
i47jUY9Nstg2JXfTMyFnhc8OnyU5a8UCyBY94Z5QTwR+Qon1DR45OT5+8uTJach8Qz3BUChECuQg
2BB+4Br8uAT8XPIpxefv9sHRfT4fKZC9uHTTokseaaE2QMXDvWoL/3f8KY+0Pk1ibfEppRu1FLcb
Wc7n485ISAF89gFkB7BIBOwGheSenui+/rdOnzp1ctro8eP9kWAYWw7sHBD1F2T6w5l9T1rdqfoT
c7eHZC8rnZqs6snNvabK/PvVetRM7UuOKerQp9cgy5wOkRLpVUd1CDnUQ3IYa3DPvlhf7M3Tpyem
gf1CIaY9oj/4TIDpL+DXJB+XQX++bshK25Joz0u1xmemo04PPW8Pzum8KnrUZ6kOVT12Mw2ijK6g
bh9/TjodUg0GIqGIqsA9+/ogxUdOn552/FgY6S8g6i/I8S+Qgn0880TuMd1xvNOz7KvkZHzkmEgY
rGrRL9ehT9UhYWGAZyFTINJgKBrri8Z73+g/eXba8R6efQGmv4DCPw37fJgaKvu6yfepsi8J85je
+NKpFHdnpyfN4nV7SJFyMjkXu0UWUoJjIhpqEEooHAYNUg6C/WJ98Tf6Bw69P+0Ysl1AZJ+Wfxz7
DPpdGfeUvkHGu68z80xMyUNd7oaskFDVIFhP0WC0p6+nb288PnAgcXpaP6e/px9daJgWsLwAl3+d
ST1LvQEeJPnBBx/dtAf0F4v3g/0GT0yLMf0Fnpr9/fs4e7FimBf8K7HmQtFyYlYs8aBiwfnfn/00
ELBvYH9iYGhsGtEfsO+x2b9C7AsYsI/wj9ACcU9hXxLu6XmH+aVjGsr01U3+L+Ureb+Uj50aNmr9
RcE/pDTsJjRnfbJPx8IwXKgRXCLhPV1zNsXj/QcSiSNDo9MY/56anZR93mTsE7jnEbiXNHtwZq9q
7kzxKmYvLmkwMSkPk/mFYIsgYiDh4B4g4JxNA32JN44cHBqexnw/rD/stRj7forPR3ypJLEG59+p
/ptGc5LM64wUN/dviQ6FTOpFx9H6i4KXKI1UFM+Q9Mm8X4hTiKYwKDDWE3ttTn9i/+ChoRGsQKS8
p74vxL3UE/Jx3pFee9I419jP82hKJy70SnQZlc4kf6OfldRt6C9q/MNuXbSs0yDuk8HVQxrEOtzX
E+uJz3k+fjgxdGT06DTMv5D/0fuY7xfQsU/w+1L5fNpYVsY7jabkRZZSf07hIy06Hkp8QzVa7jb0
C1UFhsF+0X0LFx8YHDo8MvLWNOr3LVzIsS+QhH9an8+r+nxJuadlnXLluZQylax+Trl60+Kizj8k
NEzKQsjE08MURFdwNP7IowNHEm8OjY5OC5C4d+FCxr5slGZvwhr8fsZtNPbgrKbTHrzLK8S3SHff
z6bpR3Buz2Zn/sEP0Zn+KPtupJPvo5dbmjQaFLWoxNCamNkgUqZRcjenwWBISeGenp7evkd/MJgY
Gh4ZO04VGKQKBO1NJ+m2B8H6YBp5zNvNc2/29Ol67mXSeqZne9zz8T/+AFSRPX066CYb/xbrx4mL
yz31wj6n56SEixIeKn0LP3qoi5LpeCEbaYmEdkViPb37Bh59FAg4cvTEW9PouN/Chcz3mz59Znb2
H9w2/TZhvM/A78M8AQN6dNwDBc4EO2EFQmXZt4Hp3J1guk5kxWyNgFw3UVLyUcJDt9JGldmSSJnz
C7FPqIyWEgFG+/oeffTg4ZGhsePvTKO+H1EgYt/06d8Hy8FJgu1n45/ep0BOt2Vj7c1E4pyNyZGd
Af98GL5HeBf8+rb56Pt9DCkvm3zXUAchUmbmj9wPMu1h/RGSgX5wduPMXlNl/v3481iTOj4qXEzB
Q46Ghiz0h3YwDe6JRCO9ff0/AAUCAcdPTKPjfmBARYHfB5vDWcJPMA1iwW3TM8BCfwDfDrxkgonm
w/d0D/wTZPUsVuB0+NdtSHsgNnjP9/G3j69X2ufOhz/ACzLe9On36PTnoroi2Zn0lX9/GlzU89DL
83Bp8c/hZJ4o93rdJV7v6nJvd3mFt6ICrra5YMemEiu6CssrQkH/XEj+EAiwZ19f/NEfgBM9evzE
yWnU91uwkI35gSUykWUymQKRGdd5s2+bCd8LmNHrzZyeCey7DX56brttPlbgg9haXjf80+3Jnp6J
/Tx8vRIugdEzEe+yMQ3vdzH9SHXnSFJ0WsRFz0eei3IeYhauysrKyZzl7SzI8Xa+AOdTlNVdmtXk
q8h0+/KzvL7SrPysFr83a1ZOXsidk5OT4Q72AAP7YgceXZyAK/itU+9Mo74fVaAPKRCnzO1AAKxA
dClSOjyMxTdzegaQA9sSsw/e1emBSxS+3z+YPj0DXdmKAqlPhxCYSRSYAf98GmnHKRSXWlxJCv8+
7vMGbNQwUe8f5uR3em35Hm9BjsfbnOn1FuWUZ9XCmc6atTZzg8+bVYo4WJEVJKNVubkQDGMExh9d
fBiu4LdOTEyj3t/CheD9+YkCv+9/bPr02V6FgehyJn0vGPApT/dMuFo92IDke8S98GNYgdnoEs/M
nIn5gxXIyPQjdGE74VfPrkcGTkd3Ds1rEi2KukRc7HSmw8OsckJCUKCnObPbU5iVUY5ZmJVVABzM
ysnKcvvnZuZkFUFf0ZbpC+1E4/l9MTAg9MFwBZ+aRsmnMNCHGQgcexa0h0zTjX5u8s5Gzh5Y7W6v
F128cPXCherNzLjbQxT4I2wt9E/3w99fj79zokC3+2n4Otxu+Cj5lWs+UiPREJdduuLSvIpFyDwf
0+Qh9g2zyjsLczKewArcCGdVmFmY5UC9cVEW+plV2p1T5J2bFVyVBRrMyw0Fw2g8GhT4g8WoDzkx
fmoajX0XLGRxB1Ig+qkyECyWAdfgTOinwLAz4RJcAN/e3fAW+N9NWIEeqkDoRDKhd87G7EHWwkzK
IP3NY1iBTvwzO6XmtDlNTeq4qPJQ4x+inJsDP7OecJdmed3FWd5OsFteFvILS7OQDnNKvDmF/hVZ
/rWZoMCsKj8oMAQK7E08uvjQyOhbxycmptH4AxRIx/ywApFRZhMFgu/3GJz99JnY78NuzPcxP1CH
gPoQ3HN0EgW68Vv/gMSyVIEu94IM7FHTX4FWoE9ZQHTkFIrLob66DF7x34XPYU0ac1Eeq1AWQieS
NQvOBq7VrHKPtxCslzMLThQsCtfeUvit1evLzcos9AeDmVDCiIGx+BtYgW+deOf0NDruRxRoEPd2
e56d7WLzut9/TIl37/+hGOfi7/jp7yvcU/Xw2D3zRd59HdmAjXoeSuNlYdQQvEJ+nEadKwr0/Kan
p6/3DVDg0ZFxrEDKwAVs9ICPew3mdTF3lTE+YTxPl1xCH6vwjmSS2KvTwb2S4tC8iu/jPu/Ss5F5
i8l5yGjIIjvpLB7taXdgBUb2xeL9ixcPHQUFnjozjY79IQVyc276MT9lblcY51PH9rjxO5U/Rn2s
kF20OKdQXFzRaVDPxSQ89EijZDzKpM4kK+tjQIEhcGOiA48uHjw6cmJ84sw0OuaHGEjG/fi53m7p
eJ8wzicfx3NptSfyjvHMaVxk2fD9LofKRw0XU/OQeYZsZlkye4JmiXbsQGtkwqEI8mKIAo+PgwLp
lbtgoSH/uPE+6RgzG1OmWR5bGGaiIzh7paSTyXslGhT1KOMhi5eF0UPpiKEaH6trZAJ4Vjg68KPF
h7AXQxgIFsQM5OY8ug35lwb7WLwqME/DOsctzRIu6nhoEKcoLOykLJSMFiIj7YAcDER+E4nEiAJH
Rk+8M3F2Gh355xSI+Tcl9gnjekmZJ/LORV8ht1Pt2dG/6au2tHOv7P0SPhoyUcdDOgsljZKV2RNk
CWV9QjikKPAwKPDExOlpdM5twQJ13E+zxkrDPjavy89t6Ptcl8A9xih93+q4BUXOR5eRn8hpUT0D
blZZnD2hCtyBNehHa7TQiCpR4HGqQNT3KgpMj33cvAblXqe8z9XwzkV5p8mqvlBuT/HqwP9up59J
j4v6eFlDQ6+chWTWx7eDanAnr8CjWIHU91uwwIB/Wt9P0Z6UfVyfS/Qn8eu4TBJ7nWriP5+Mi0SL
Cg0l8TI3t8zmTwQWsrHSHYHfoFmlaG+cKvAkZSBWoMb3087zCn2v4vdpfT4D7qmMMmQc05fdkaRw
WmyXMlLhquov6nioxsxgSdUzlI4YEiv4duB10ztAgRFQYIxnIJ33AAVqfT85+1L4fCL3RO3JGaak
dij2NItEi8m4yPFQZKGuRxZZyGITddn0b0IhUGAMM/Ct4+OIgV6mQEP+6dazKOzD8a5uTE/HPQ3v
2nm9GevOoXmVapHPEi6m4qE+SpauqgHK7cAcRArcAwzsZwqcmEZj3wULDHw/lX1yv0/w+VxKnKFn
XhLWidpLlduNdOgwZqLMP3QZs1BdXUM0qKyRCeB5OcJANCeH3BjS92IGauZ7Jb4f7/dJ2GfMPZFX
BozjNafNaWtSPY7GT3RJWaiPkiU+IV4jswN0uDP0m+AenoGgQLLeDzEw/bhXSU6RfXp/z4B3dp3m
6Kvdnt6rhIvttOi4KPJQw0JplKyNj5WVQliB/2c0Cgo8MjQ2yhgI2luwgF/nJ1nnwrHPzfl9m+bN
m/c0fJ/z8L/mzdvkdmya9zR82/PmOXFB+SfzfqHhXTKtQbbBR+2OJ+c9CcUO9dmenreJ/D7JtS3o
ELcLXuc5abucuF1uqJgUpMFN9+miZG72hMtk3TSUYPA3yJPGDBwhCqS+HxgwjbhX7/ctvB3SnfBy
35PoX7c/6bgTvWxy3n67AxWU5qFfi/ozyHalwEeg3Gm/83b0b/Qf+1sHr0M+C1x8ALcLXvTtcqKC
WIh+8zRToTRCprPIHmWNDGVgNP4jPCcy/g5iIPb/wICS2Fccc6HjfQL7Hrh9nvvO251gQIdr3u0P
OB0Lodm/uH2eAxppRwUUeOc8sIaMd1RTsoLOHhUwIKoSqjd+r82h5+J9t88DAzlQu5yoXe1qu1xQ
sALvnPf07fMIDTudYoSsYSFbI9ON5jcRA0kvfJwq0It7YYF/dI1VUt8PM+SB28E8t7uhoXDF3v6A
A7Uaswd/70SB8IcnZf2sXVpIgs/OYwqEH7eT33bQIv8sz0bSLqRA0i4HbZeTtov4Cnfe/rR21FAy
k+ztRCOllIFBpsDDwEA0J0J9vwUL0vX9xJgXXyoL8TfthoYC+24n/S4YYB5WIGSkQAnnWJFlMN+d
d2IF2hwvwSF+YfA+jQYVLd6H22WHdgEHiRX5dmEFboJ/C55hJ2OhMHOCFUjvIAnsQDObjIFEgcT/
UxTI888o7uX8PriEkXulKvDJ2+90Po0vFYeDV6CEdckS0t88qsA7b/8J/Ct50nIR2oX8RVCggyiQ
touxGfXHQEZltEbvFfI+IVotiCnIMRCtTDhBGQi9CDKg6vu5DXw/vd/3AKaIyhr0fd/O+AcNRTzC
PHfKmGfroMWuLbfPA+1hA9oW3j7PNu/2hbr30M/ZpVoEBqJjgwHtYEAgKNcuxGfkF+J2JR8tpD2A
slYwEAztCEeiPaDAhKpAr6pAzD/wfNxMf0bsS+73aeILA85Bst2CImjQiIk635C2WY2SZaOFLD7u
7vaT+zoJA/fwCqSxLzBQzz9l3E8b92qiSyViahdjXAn3hKzq6GZyBy5Mwzouyv1Duxoru8Txa2Gk
RhMfK6P1AT8o8Df4Ek4cGyEK9KoKFPlnxD6XMMchGd/j9Ccwr0MLLlVHN5Pt3KsudWjjZ6NYmY4a
ugxYSGzQjUbqEQf9WgVCKEd8P6RAGf+0vp9mvE+Z22iXxbn6/lbPO9BRm50U6xQK+wzWoY6NGh9R
8EHVcUQ6TqSJkoX4mMYlyrpp6IX9oMAerEBwBBUFekCBLPZNGfcCMTpx/9wpu6/IC18w/A+93tW5
WmVs2qbRnma8hi+dXV1dPrfheJ/DyWsQFW4cepuwfkZpl2RemPp7qgZ1PiHyVPC6abiCgxoF0rG/
BQuMY1+t7wdZHh93x96/dHVyxrRp085fu3Q23qnl5TasV82V2AZn3AHZrhScOyPjF65OonTj2qWJ
mJP+vkMoHUyHLG+Tzst5Y2e5dvV30vWDCqXI2UhGC5lPqKyZBgb6wyGiwKGR48dP8QxMHvtyvh+w
r7NTc88RpNDYpWufvDu8FzX0gwtXrn/5yYmgS5isJfrQskw2VugfhrreG977Ste7H3xw6er1Ly+9
Fdgq4ZikLqc27dC1azy8XTcbAlZVRgt18TFWINIgWh8TAgX2ggIPMQXiuA0pMF3fD7JynxudD+50
/mb0ytW/fSw/KzNjOjQ0t3jJ/ktXv7zyToBnJeijY5tDyztOWzTvGP4U1ZWTmZGZlXNHbskaVNen
435h/BlrUMtFVD8+jnLMkLxdQTqXrWjQ48Ys5EYLcVxCrIDvqkMcpArcTRQ4ShTooQw0GveT+H5O
7byw5/Cla0fLcjKzCisGM6ZNyxj0PfPEmq53r05ePNSpnZPDWrGR0gYFCaoD9NRB/TVn4qJS1we/
PTk46GF1HXTbyXvR+9D7nW02tS6iQHF+2M3VJbTr0pCXpyE6G+1oITdOqNzTieY2Qz0RrEDKQOz9
uUGBMv7p53rpeLNmTrjz5LVPn8rNKdh4fHCQNBRSf/szey9cvzbuV5nfgQrWC5c1MxvOE1xdLLG6
ujXzIEJNbVBXh+pTgQ7dJ5K1i4xqKv6eUzpvgs/Rw/ZKURT4KCjwGJpZn0bjX3BjjMf9uPkOyjLx
ff4z1y9U5BW0k1NmDYWmurvOXLt+tlucn8B6wakNF6SnDpyRz9M5wdfFmRDXNeG14/ex97fROnCC
esUjeSeStssvenvUL3RRr5D3CZV7OtEardcjkWiMMnAcKxD5f1SBPP9kvh+b66D6JBrt/vDGhbKi
NexU1YZCU189eOXG+W5+PqRD1J/dKvhpnR9M8nUJJkR1ne0W/DobfN7GaZCykRzr1x+kaNcOEnVQ
GrqMfcJOulbQG8DrYxQFjmEF4rE/UKAh/1wuxZdjLOPf03nu+pUl5Z5BWUMH+4P7P58828n7cEgv
VqW02bCmOshYs/M9qKvMMyhNuK533eS9Hbigz6t12ewd3HHcKdv1nhf3tvSMHfxqQ8EndCtrVdEa
rVAk3AMKTNBemHIPK1CIfXW+Hx/38vMiY9ev/fynMfU8Z/ANHRwM7p+8Psz3sar2iH74mOvoNbEu
TYK6rg0L42JWUYN8Hz2aul0j7CyQBlmE7NKRsLOzuxPPFuGVlooCh4CBp6bR2BfcmFS+Hxf3Ojg+
hj+58epP+weFhmbyZx0Zu3EloPh5HY42G9ENzW1YeyT7oa41/YPGCdXlY++Gz1nVenCdHbiPxhoM
pNGuqzu5s+Vn8Hif0MUUiBjo9+94/TfhaBQUODhCGNjJFMjFvnRUTNv30rgX+EJ9efTtnJ18b52g
GW1DB32Xrp/n1h/YFO3Z8CsXL5/5UlOXLqG6uPEWtS47rUvR4Jm02qX6e04WIQurDIkGyS4LwMEA
XMPh0B6mwDGsQOz/YQaq/FPWG7j4dS5qzKDGxgevTj4XHNQ0NEs860OTn+9n43KIW0h3tFitNnWu
I35FW5c+QV1xZW6kA31eKVCfOv63/0pa7TrI5kMwA8VZZJcyTqisFURrBEGBmIGDI0ePj/MMVH07
GfuUNS54zE+ZF+78eHKsS2hVTN/QwUuTFzqVvtNmFbMyTujU1SVLUNc2ZdxPUhc5jjPNdl30KvfX
iWOFggY7QX+oePy+Hf4QKLCXKfCdaTT2JQzU8k/HPpYU/zB65cZzsZQNPXnjai/18zC3rKAWUiAp
Y3jhKze29qc0IKpL+QiugNTVRnlK8q5023WAagUz0KFdyUA9QmW9KmYgmhUBBSaOoTF9qkBwpHn+
CbGHss6FG/Nj7/G+c+28WzzpoKShxz//4ryTjRHaWkArUNpoQeN3aBzPOa6rS5ZQXQ469mdv4+pB
dbIxaPd4mu368mM3i3u5lTUOjU+I12h14zUeO3zhUERUIPb/kAI5/jmT8K8dO1nwnm1O919fmhzW
nLMHGnqHpqEjlyY/P8rGpVXtiQrsuqirS5ZQXUM2XoFWVYdsPsR3Md12XRtVeMXGrflZE8JB5f4R
tEILGLg7ShlIFeghCjTkH7e2j/al9D0vH70yuVPbbcZiuo702EeTNy546fg01kpLG83WFjK3YXcM
SeqSJKhr8sKv6Vg0qwXVh+plM0lD6bfrop+esbDCi45V06zsSIjWaIWCkd0xUOAhokDq/YEB0+Uf
6uPoMf/69Odf7E1DNcf+fnLy80SHTjWcAm3dU6qLzoNI6+qwT6muIbqC2i6dNcFJufemCykwBAp8
FDEQFHhqGh17mb8gCf9cmvkOUCD5e/jctUuHBtNo6IXJycn3wPIdhFugO1RAf81tLXR+4/Wp1HWW
jkWjz+N6aJ2Ii3CMqbTrxgedpK8VZvDEFa7KWlW0PiYUDId6VQXS+JcwUOWfJvZl/GPzvOTvntiF
Ly6OpNPQs3DSlyKqAlu4QuYz/uOU60Kf4+tR1TzFumLkbOz6GWRmAbYroRetj8EK/BFV4MQ0Ova3
YIGEf6Lvx8+1kfcEDlyc/OR4uqq5PtyB53GRXmhuRhmN49nbvP1Tqws+BRnX0IIL5SnK3qm1a4z0
tZpZZLraGmtQWauK1se8viMSRgwcBAWOUwa6CQPZ7ixG/FNjeBIt/mbw4uSn6TQUeju4Vs53UwW2
CBmPJbcHp1iXF49A8/WgevEBplrXxzvQ2bj51QwanxBNQmINevH6GMrAIcpA7P/NX2DAP6eOfygG
wH2zOwoNvXoy3YZOftoH3OqwUc00Wy2k4LHk9oiuriWljiR1xbBuWR1QsA5R/fatkSm2qx9fb+Is
suoTojNl66WRAkM7wiFQ4AFVgW6iQCn/HLz+1HUu+O/dB05+OvnF6TQaevwKaui1BMctON8WUtC8
Rpu7X1NXf2nGjPxgsrrQ51gdTIOYp539U2zXYXxBsRU1yoprdRaazB2jHbfAgq+HdrJeeAwUSOPf
+QuM+Kdd54LjUDTHu8174Ny1ycmPjqXR0C9QQ6+PdyjcQpqhGY/k/UdNXbGCjGnTZpT2G9eFxxWV
WogOmzEZO6fYri8m8HyIdkWNcueJw6WsVUVrtF4HBUaRAg+Njp0ABZK0YL7h2J+Wfyhhff718f+C
vr/U18qx98kM+QfdKreIdlBG8xpt3jeFuny5aBY3ozxJXV70OVwDqUvlafebU2zXh350SSmrvPQc
xPPGkDxevD5m5+49hIHIgPR+N6ZAyj9nEv4hBeK/B09fQ8f/bcqv+thF3NDJC36OW4ICwY3m63om
C9uvJJKkLp+gQJ6n3VNt18UwHstSV9Wosy7EAnTHV8xA7+uEgf2DaN8OxkAXMJBbyyLnH7fGCjuC
sd/iw19J2d+NfElPOsJzywLqsTQ3AwTbbPYevq4KuHwh8l/en6yuMPoc+jyuh+OpY8rtuhjFo6mI
0NzqQjL7jK3gZmto4Ar2+UNBYOCjRIHAQOL/EQWmxT80DoJ1PfQpOX7Kr5pcKdDQeFBUDVWgzepM
qHX1lyD5zcj1pKzLJqnLbnUenmq7Lh2M4DU72tWFyp2hyrp9tD7mdT9mYH9icPRvT4xPo7EvMBDz
z5maf3a2omqYHv/zVA2l75u8cNCNuUU0g/SHMh7LS6h15SH5zShOVVfCBZ/DNaB6WlSe2g5NtV0X
R7rwfDW32lVcVaisASHrY4K7I6DAA4SBNP5FChTW/Kn38GIa0G+mg67pwysARm6wBhxLhzSTNy4m
PFSBLVxBcxltQ6yus1nIfhllqeq6kHDD51o0deEefWjK7Trkczg7lJWG2jtPkCdNd73GCiS9MPAF
7Rwzjca/SIGANdnYH7+uXlmHh/5+kH2DyS+W9ydV1fhepNwiumm2WECBaCwvTt/ybg6yX+aGdOpq
BQVamAZVnlrfmHK7Dofpmh1ltavgEzqU1YR4fQy60+HRHwEDh7EbQ3rf+QvS5h9e04fmeWPXlCac
S9LQK+xN188PEQYSvZDcbMGzQXtIXQdzMjKmzcgJpq7rw6EAfK7FombFp9wz5XaNROxs3WKHutJa
5SBZvwAc7BIYCAo8MY3ObSyYn8z/E9Y1K2v69ilNmPz8pOHgx8kv2ZuufXDU/yLlVjPTn8WCh1Ei
GPxXZmVkZGQWpVXXsB/1Ic1UgzTjubnop1Ns1/mx8FZ1tau4yrqdTQExBnb7dxAF9oMCjwMDmQKd
KfhnY/yja1DsTt+FSbWlfy9vaeiQauUr5w6F7XYr0R0tTS2WtpY2q9X9MXrH81mZGVmvpFlXyAZB
TZNaF+OpzTPVdn04FN2GvRi0ypDnIPMJlfUzfriGqQLjCcZAHP/On+92GvOvw86vpydrUBz27WfU
hk5ev3BKMg2+8RXuZC5NDIXtlFuk4IQV2D6B3lGSlZn5wynUZeXqYjy1WR0TU2vXJxNj0c4OB1tl
KOGgsl4aM3BHIAQKPNA/NKQw0EEYmB7/8Do8/Pehz7mWTl49r/Fc3UsqNp5X/37twngiYLdZW9Qr
rgllMi6duAo13JGZmZN2XXAJN+MaLLhQnqJ8cErtun5hYijixGt22tiK6w6Bgw5l/YwX7yZIFZjA
DKTzH/Pnp80/vA4Pr88LXeIbOnn90/OnlG4vuKa0pKLrE+7PV84dT3jasGqERMaSA+BU7M3JzCxM
vy6rtC7wDgNTa9dH40M+ONs2G38PiuARKgvROAUm+g/hncxp/AsK5PmnjX0xGcja5ja2Csph7zx7
fVJs6tVzx4K+LRuWlZcUF1c8d57/85eXTr91wN0CsqGasTQ2N6GC5zWa7WeuT5aRKziduibG4i74
HK0D1UV5inoRx5Ta9cnZ8YQPr/RSVlvTu08UDirrZ7yYgUHGwGGsQBz/ggJlcx8y/qH1fXRN38FP
b4gtnbz26fn9rzy7ZM3zXfsvCGdx49q5ibE+p0Y1TVDonEb8k+t3ZWZmjevqWqev6/P3JsZiDvhc
E61DUKDV+sZU2vXB2fGBX+P5VmXFtZaDyvoZskYQKfDRfmDg3yIFEv9v/vwk/OvA3wi/tpn+3f+B
5qtG3+jVK59c+FT3+y8vnhkfCm+ztrWA+rBuWKbjg56zw3AF53yqq+uKpK6Jtw6FnfAppRasZeCp
FfXpbd730m7X5KWzJ4/GvPy6ReXOE4WDbHdqJ1qj5ffvDO0hDEQKpON/TIHJ+YfXI6N1eHRNn6v/
k8n00o2rIMB40C4okOiHjOU1t0eXwBWcfzWtut4Z6wuiuYEmi6hBOjnX3nsp7XZ9cPpEoscJXp/V
RlZc60jYYVd23SLrpAOh8KM/6u8fBAaOT6Pjf5iBvP/H86+D8U9ZV0r9Q6d/4lp6Db3+8cTE0fh2
K+GWoj6LGRRIxvLaPDvzMjPLrqdR1/mJieG4G30OfZ5khafAgza795102/W7M2ePJ7zqaldKeZGD
yn0jYL9OP2bgjxQFEv8PKVDv/6n3VBI60LXIeOoB/70zcf56Wu28eHriOARMLZRbjbg04YKv4JZm
qyPaNStrfxp1XZiYGBsK2dHnGpuaaD0qT1FyxtNt19nT46MxJ1vtynPQpnKQ3G0HhawRRAp8FClw
hDIQ/D9gYFL+tfHr6tkqKPCWAkMfp9PSCxNnJk4kfNhWFl5/kNlYXqs3uv2u8+nUNTFx/IAPfwbX
0KjqENWP+nRbV3rf7MUzZ8+8c/h1utqVX+8vcFBZLY7XCHYHUScSP0AVSPw/wsC0+IfX4bF7fzvj
oxe/vJGqnZfgnMdBgLi/tXAWRBnOuRkU2Nzs8MUvpFXX+ImhcBueC+HrQTpsYWsUnLHhNNr1ydmz
p6E/x9MhHXiFoZyDyv6DZDNBosA4UuCJaXT+FylQyj+Hjn94JSgbG2zzx8cvXE/a0htfIs1MjB1w
k3kLRTNmUYFWiyswfD7NulxWVYFqfYSnWIPevcc/TlUX0t/EicNdZEWNjV/xL3JQuW8Er4/xB3dE
MAOHiAIdKgPl8S/PP7KuuU3Vpit0cOLCtSQtvXHtIpzyqVEI46y4v8VaaQLNNMI5Q6FjeeAJN28L
j6aoC9nvnaNvBNrwZ6xmWgeur6kJB8PNWOeOwBvjqdqF7Dd2KELn47AHSVf7a/xB5a5jL14fgxUY
xwocn0bX/82fL+WfXcI/vA5P9Q3d0aGTH31u9GXfuH7lQ6QZZD+6hoApT69Aa7svPvrB1SR1fcDq
sggKVOui88OQX44kxj9MVtdHYL/TJ8CfpDsvqCutlbNlHFTW66O10mj/IqTA/sTwMFzC1PuDS1jP
PzX25fjHr+lD2dkVHZ44e+FzGXFuXP/84ll0zscPRTvpWiIr1ksT6K/RjAs/nrfFn3hn4sJVg7ou
nEH6G0tEtrH3mxtJxvURntL1Ri12T/iQcbuuXTyL7Dc+Eu/mVru2CRxU+2IyVYRXm3sEBo4hBjqJ
Ah3a8T869ifyj65F5nzDNqctPjYx8cHFKzrX6/rVS+ew/caGIj5lLphXTCOUZgsaF6VlS2xofOI9
WV1XLp6bwHUdjviU9zfq1ayuuWmJHR2fOCdv1wdnJ85OnD4x0hfEqxPR1URXWqsabFM0qNw/R1ap
BhADY/0qA1UFpsM/q7Kmz05j43Dv0Pg7Z9//+NKnV69P4i/8xuT1z69c+t25d8k5Hwp7bNjXo9xq
ItqDbDY3imN6gdDBsRMTZ89f5Ou6euXi+fdwVeMjiTB0Ruz96PNMg5SnVrJWAbEwGD08Pn76/fP6
dp0+g/j31lCPz6H0tcpKaxueWaF3M5OrjCrQSdcIqgwEAxL/DzNQ5/+1yfiH1iOLvqGrvX94bPz0
xNlz56Gxn0C6dOnj8x8S602MHx0KwvVr0Suw0QxnbW7mr2GLrTV6aGjsnYmJsx+ev/gJruvixx8S
8U2cemv4cHBbi/ruRqzhRhlPQYPttt6hkRMTE6ffg3Z9orTr9JkJpL+TYyMRLznHNnRFWVtUBWo4
yNZLk164m/TC/QeGFAY6iAKJd5zE/+PWIit7RuC/uaKHRo+Pn0QneRanCZbGTwwnwi7KP9zXUu1R
/ZnN6tg0Se3hA0NjY2plE2pdY4cOhNtb2Bvhc+ZGMSOr4uNQFm7dcxB6ynGxXWdQHh8/eji6nY85
uNX+rC9mHFR2YkAK7Pa/ShSYwAyk659BgSL/5P5fG13bzI8N4r+3R/YcBhWeIa3DrSSnPJLoddmF
tTBMM6SAAtFYHh3Tw6UlEAYv//jJdyZOTZAygcrxo0OJqKONjP3RQuym1tcirlRotrYGw4mh0RMT
tE0kn5145/jYobjHybOuDa+0phzU+IMOthsIWSOIGPgoZiBRoIMoUD//K+cfWYdHCIH1h4jRZt+2
58DQ6PGTnF7Gx8eGEl1BWwvRBPH1KLfUYrboktUejh8cGh0/iaVzauIkVHViZCju8bVq3qmpi/bo
hLVEhzYnCHpkTG0XaG/8rZGEL9yO2k3OgozVsShG4CDWoLIbDSiws1tl4DAokK5/xgo0Gv9TyEDv
76DrmjX3/W73hPoPHzo6PDqMTDdydGyov7fXZXWIq1eaLU3iVVffvLkZj8+wgnK7wxc98Mahw0OH
x94aOzp0eDjRG406LC8pYy+obMY0aOBrs1o0GkTxjTsIUcPw0MgQatfo0bHhgf64x+YSdlsg6xbx
1WVr0XFQWbNP1kkHdoRRL0wZ6NAoMCX/rGwdHtUfzYiMTk8wEo8mErGhxMHeaMTvspE1gFR7ZC6Y
6E5NoqY20/KC3e0LRcPxeOTggf5wJNjtaMW/1ylQTYSnSqZrByG3ObcHw7Rdh3pjkaCrnba6jfh8
dL01d9eT6A8q94ygtdJIgUHCQKxA4v8xBRrxr0XlH14JyvMPrW3BfwcrtjleDnaE3b0+V5vL2q6s
nmrhfD2iO1LMUATtmdVxQoultcNnDTii3vbmdktrs/B3+hkzrQMVzFPuOMLaVWs7atf2Xr/b7qb3
2An3urfhK7iZ5yDnD9rpLiAiAw8MDSkMtCMFpsk/fn0pXecizPM2sbG+JhKn8j4f45421QulgXtt
0Py/+r4GWjSJHqNR8Q1xnEzHILn5E9JmcgbKClcDDir3jKBlqqDAHUSBh7ACif9HFMjP/0r8P+Xe
Do4wLXSVEJqREMf5xEx8PsY9ks3abFKKyeBVfZ+SG3Fhmma5Sd8GdeyaziO38MRkUbSMg3a2H82v
8RpBxMBHY3GkwOPTaPxBGJgW/yBDalbW9/F+XEUR0R+1Y6PW5xMT05DOkg34Z2lJQ/0TJfCvoga9
rZk2G8zSxPUsSIMVRWz82yLVYLORBok/qNwxghXYLTKQ+H9IgWz9C+fjaf0/7v4OZU0eXp+C9dec
m5GTwcbmcou4eFfDvQYz059JV5ScBWlFRtYsc24O91vJZ1QdEhbWi74haovQLjqXzNbVKD03vdtE
4g+y3WgceI1gd8AfZgxECrSrDBTmf9Pin8i+jHJLVkFj0xNw6mUZmRXG7GvgedfQQDRXT4qJlOqM
+vqM4qylmRWZyu+U9+D3NzQIXGyQsZBoMKO8EbXrp6RdSzkNotarHGwx0KBy7xxaJw0KpAwcFBiY
gn9tqv6M+ZdhacyZZTHnZ1nyyzMLqP5obiDskzBPnkszTOaMoszirKxZmZkmo3dpeIi12KCykGow
w2Lm2kXG//GqGg0HLQYcZHvRODrdv0YM9IcfIQwcQwpsJwz8yvwDDWY0WbJmNVpqMzOylmfmM/2Z
9exrEHnXALmeFNBZPS6lGfWmjNKsjFlZmWVZxfX09+jv5L0kp+IhaUOGuZG1a0VmgZaEgteozKrw
/iDZjQbvGdYpKHCEMNChMJCt/+P5ZzPkH1nfR9YZNCO+ZJSaM4ot5mUVZpBNAcc/yqd6Dft0uUEt
VRlVVWDDFRkNWRVZpdzfzNyrnof4GA0aFmaUiO1i88jKGnWBg806DjIFtpM1gj7EwGhcZSBWoDAG
2Ebnf6fAP3RdFGdmZkGLCzKyMkpmZZTp2aflHmVbg4nXHs13ZGbmmkxZc02FWZkm5bf1ghZNEh5K
WIja1aS0q5zMIwu9cXIO0h0O8SasoMAupMAYZSCNPzAD1fV/Wv4Z+H9NJBv5f7zfp2GfSa4/kuuT
vgr6S8JD3i/U+INmbj2NsrpV0GALuROeUlDZS4HsieznGUgjYMxAdQ7EiH/NUv410azOdZil/OO4
h7NWc0o2ca8mzf/rMuWiwEPD/riJxCWNUg5ajDhIdywk+yZ6CQP74gcYA22kFzbgnzUZ/yxsnZVZ
1B/v+0l8Ph3z6qm+cKlLUfD7zLg0GPGQalDrF4oabMbfOvMIk/iD7B5ixEBXN2LgI4SBRIF20guL
/Guz8fu7iPwziH31ca+EfYqv16Boz5S0mJL+ndOgwkPONxTjYxKX4NiEW0+TkoM2awdZK93hIOuk
FQYOjfAMNOJfW2r+pcO+FMzDlqjDJVkm78FZZWODjIc8C80GLMSW5Dko+IN0Rxqymo/cN4fWSSMF
BpEC9xMFkjkQrEB1DMZqY2N8Cv+snP6a+TV+tA9pamwyYp/i9xF/T8+7m0sSJoosbJDGx42NyTgo
9QfJboXkhpFOpMAAHkzADKRjgEiBkjHAqfJPzz6531fPuIe5pmrPVJu64FzLPqMyUcpDPkbG40G6
vljxCJNwkN0v0t65DTPwr8JEgYcZA+02pkCVfzY5/2T+X6PKv+Tso6yScg6nujSKVIciD0m8bNgf
03FC7fiMyEFeg+xpYiIDDxAG4gi4gzBQMwfSxjzANPnXpOqvPhn/FO5pCGeqRbm+1pQ0czpkXFRo
aOQXNtarcydpcpCuEcEcZPfNIQa6ujsVBmIF2jkGshg4Of+adfwz8P007GtIxb26tLJUhyZNrMKx
UBObqCSkHGySclDdCYQuBcIa3IbXSRMG7kMKhFCOrPNDCuR9QDYHgpTM7XEwNf6J7FN8Po57Gr4R
jdUkKZwGucL5iEZ+IY2PqQab9B4h9Qdl44Nt7H4RosBf+7qJAgdVBWIGMh+wjeefFY2/pME/A99P
8Pv03BP5hq5hKHVJCn2PhIscC+vrRb9Q4hMqHJTMlOg5yJ5mBwp0Igb6SS+cYAy0IwXK+ScQUDf+
J/CvKanvp/p8qq8n5Z2qtxrNq0aHqh55FtbLWKjzCafAQRQTk/08QIFuwsC/Uhg4No2OAcIlTAiI
PUBNDHwz/FPazLOvXtbnqpnoLGlWdMgz0ZiGjIWGPmGTlIMtZA8GhYPKHcRO9zb3rzUMJP7z/ZiB
Sgz8/e+SkO6HTBjoRgpEDOzBDEQKtBEFEh+wrU0yBmjMP7Mh/5TxviTs0zJOzTW16isrJOP3CZ/T
9M1aFgocbBA5iGb1G2UcJCuwlZiYKbCdrJP2+IkCE0SBeB3g/QID2f6mzZr+14B/qWJfPft0zBNy
Hfdap/l/Lmt4qPiHuH/X+YVfhYPsaWGYgV6kwIdJLzwiMlAaA6fDP9m4Hx/36uKN5MyrqUVZ9iqj
otgvS0jYwI/RSCiYjIPEBsrdw2jnYrSLYOARosBhzMA2zEB+DIaPgdW1Lcr8h9z/I76W3vejMYep
Xu7v6bRGiizr3yf2zRq/0CT4hUJszMYIJf5gU4tWgy1WvIYaPOYX3ZiBXUiBEaTAUY6BhmOA3PqX
lP5fA+Of3vczYJ/IObXIsv59Ag9lfiEfHzc0SDiojhAqHKQ7geDdlQgH2f0imIG/JgyMUgbSeWCs
wORjgML6F87/0/AvScyrYV+NqD+DXF1nqEcDHsI3xPxCI59QwkFl5YyEg3QVNWKgmzEwEo9jBtIx
mPn3y2PgFm4MWkl0/E86+sf4J/f79Owz1FsNV+RZw0Spb6hysF6NjbUkTMpBvLMovZekHT/QDBTo
e4QoEBhI50FAgWoM3MZiYG5tn7L+ZWr8I3EvZZMuzlC1V01KrViqa/W/U96r4aKOhep4oSY+Zhps
0KgQnRXZgUE7R2Kl95K8SBTYxRSYwL0wXgeDGKhdB6Ps8afOgYjzHxL+NTSY6/XzHRr2QdbyrkZa
ajSvEl0q9ej8QnHc2oCD3AouIw6iu2cVBm5zukCBfxUgCjwMCqTzIBwD29g9Wc3aMUDt/G9q/rFx
ZrnPJ3AO6yudjHVZbchDbYxMOWzMwUYZB8VVM/T+4Y4XtzkEBaoMbAMGimPQQgxs0cyBqPMfafFP
ZZ8Ya3C8E1K1wasmCTzkWVhrrMEGHQd1GhRXD+I5EnYvCWHgrykD92MG0nFozEA2BtgmGQPE93BM
gX90fK5Wxz/R1xN5hxVWszZJ4TQoMFHrF6qxSXIO6meMZWODbE8jYOC2rRoG0nkQpEBpDCzOAQvz
vzr+1av8M/T9DLmHdaYv1Qa/13CRsVCJlyXxsZyDggabtBwkMTG7dxgp0AUK/CuiwAHMQCunQMk6
GCUGlqx/4fk3f/78BfDd/nA+fMM/n/9D+N7n3w+5Tu73KezTEe7BBWCdJXOeqHlizpKaBXPmzF9T
s3bB/Jpq+NUTcyDN1/NQxkKmwT+cP2f+fCDh/PmgwJ/Ofwrp78EH+bkSPFvXJHKQW0VNGUg0+KLT
QRQYYAocmUbnQebf36aNQZoV22liYKkHmI3Sg/VzZtabZs+Ef5pM6Ge2jn8aX4/jHsoPZsOn5lTP
n/nD6h/OnF+N/m/mnJrZM6uhVD2Ia6TvrJaykGmwlnEwm7RlycyZj5nqH5z5INJhdrYxB7XzdMQX
pPeS2IkCO4kCo/uhFx6bRudBkAINY+Bmfg5EmH8jc66IfdmzzT+fOds8e6apYeZs04NzGuA3+riX
sc+Ie9nZS6rnzK6ZP/PhGjBgTXZ2FZS18M8qsNyDMxdoeVjDs7BGwsLsbMzg2fC11JvAgEiBYFGF
g9qomIuJEQc5BuKeeJvDuRU9HSjAMxDPw91/v00aA2vHAJuM+JedPX/OzPkmpED41mcvYQo0Mf+M
8/1k3CM5ezb8rFYVmD1nTnZ2Nbw+Af+HFTgH/V3OQt4vZPExNOv++SDE2bOhKUiBwEGkQAkHGxv5
VTOCBtvovcNMgd2Egf2MgTaiQN08sLLPaVNzUv6hng3ODZSHFWj60ZzsmY/VZWfPzp4j8I+ppFbD
vpq1LGfPxq/zZz4IegMFzoS8Zm3NnOw5oEVswPnKe2uwDjkeyvpjcgk/jFDwKFZgA1OgSVxFqB0d
bObXUCv3bSIG/tpNGLhPZaAVKVCyElAaA0vGAFFL4ILNzl6PFLgk+8E1s2f+yDRztiH/BO7RjHQF
Uvth9Wx0zc5ZO3vmE2tBfXNmPli99qeg6WpQ4B9WV5P38Z/U6ZAfvyYUno0UOFtloD4uTj5HYqP3
dLY7OAVGUS8MDCQxMChQ6wO2aGMQwQdk87/M/wMGPjFzdgMosD575kzEv5koLRDZV1et6k/lGeQq
Up6Az4LywHozZ86uogysqqnKnvlwVfUf4hqV9zINcv4hZSGnwexs1Bdnz66tn51d9yD6/OwGdIyZ
6roFnQYZB9V1g+yeuVanwMAEUaCVMLBNPw8sXQPYpNdfg4H/Z+j7qQyjeloLP8SytrpKUzTvQZ/R
8lDQYI0yh5fMH9TMksjGBoGB9J45YKCDKTASRQwcUxkoGQfUxMDaORDd/EeDbOyP5x/HPqIfmomm
cK5OmmtwoVmloRijGPmE+jFCo9FBTUxsVfZPcHY4t6KdVDkG0plghYFG6wCFNYDpxr+o7yVjL8nY
p2iOZUF7a6s4DfJZSQZ+oXacUNQgW78lGRu0NGr74TZ673C7gynw4Ud7kAKHCANtlIEy/bXIY2C2
/sU4/tX5fnU6v0/VXrVQIFdKCqdBKGurVRauVVnIjRvy44TKGKFmniSZBpV1gy1Mga3kjk0PVSBj
YJvaCyMGgg+omwduNPAB6foXfvwP34HewPjH/DKBfazPVZmm6o1qjrzW1ZCi+b3ARC0LGWfFcUJo
F7rf3azloGy2WB8TW/FTue1tLxIFbpczUD8PQnd6TukDUv2ZG5vd/nA0HuuN9oZ9Dmu92Zh/jH1y
7lVWV9c1ODoD4VlZWVmdfq99c3WdoEOBh0KfrPiEKgdN5iYXtKsX2hWP+J1t5kbdyExjvXyOhM6P
sPuGWxkD/aoC6f0gWIFG44BsHli7Bobd9YG112hxBKKvbd/64pYt27u6AuG9Ub9tc31drcz3o0lk
HtIXzbWmFk+4a2vrc2DAnFe6Xg2Hvdb6GvZXhYtrub65WoyR1XHChsYOf09gu4O2a9fevYH2ZrOw
hlAWEwu+YBu5d70NM9DNGBjnGNgGCtT6gHgexCAG1unPbG0PRVzryosLC4qKSkrLKn7+YmBnb8Bp
Nkt8Py37BNaB+hos/kD7mrLiwvwcMGBpRZW1KxDpstXVGTFR9At5n9BkaQ2Gt3LtWt/+ejge3max
EBVqVg8qY4PiPDG7b7iV3C+HGRimCqRzwaBAyTigdh2MRn9mZf2L2RaIbl1SUlhcvsbp9XU6Oyym
mtqW7eFoV0u9jH8C+xjfquAnlOqm7a/bcF1P2ApycvKslpqqqqatgfB2Sy19j4aHHAt5DUIxtfij
W5ehulbjdv0S2rX+Oc/uXl9rI2VgQ4NGg2zlIM9AssOHFRjYQRgIlzBVIJ0Lvv9+2Tig0ToY7RyI
2bkn/POy4vJG9y/hOyLZ3m5+ptW3J9LeoPDPkH2Val5b3RYIgPrKatCusPk5ObmohX9mWm/xhgPW
Ou6dIg/5/ljhoKkjvHMdtMvsIndbdjihfY7NG2yBvVGnJW0KcgxE98tt83h9VIHDwEAyDqgwMP0Y
uIGt/6vf6I4Gnigrt6ANqX9J8i87INubtmwP725vFLw/Lf8Y2Yi2qmpbd/5qWWnZM/ZWK+R8pED8
L6u5cWtwp+3nlVU4qTwU/UJBg884dvlRu5y4NbRl0MZ2yxZvNOpqZnMkwupBbp6YZyDyVdpe7HAo
DIyoDETjgEiBRuOAeh+wQfABzV29gWUV63HrsPZwsf8S7Q5usb8WdTWo/JOzr3ItKzXO8F8uqahq
he+8lSgwn/wbPfvC9uouR53yXg0LmV+oxMe1dZ3RrqUVNb8kbelQNQgBmdUZjnss4qoZs1k3Nkjn
R+h9w5SBoEC/ykA6F4cZKB8HlM0DK3ttIP795d7wT5dvwXtLoe8XfddYfx0dHXb7FtvOPVtNWv5p
2VdJSlV1e/jVJ5aYW6FFuOSBAdm/rdbNLcFwew16X2WVolmFhcwvZD5hnWtP+Illlg5oB2oLaRdt
o7Pd6tizzw3+DIlIZL4gp0Hl3nVg4Fa3ysAEZSDEIESBwjigfh5E8WKEGNgVjT6zrl3RH9GgnWgQ
8gv2aNgq8k/LPqIplMFCNWtfaLWynJuTU8D+DTq0tIRft6yl79WykPqFdKywttoW3l2z9s9wG9gd
50yDKLc6eqPtacTEaGyaWI8x0EkZuE/GwBapD9hE50HMGgLC92dq3hl/zmSn+iMZ6a8D6Q9lu9UR
DTRwca/CvmrKPtATzSbvLksV1puVaO4OMCD//xZQaB19N9WhhoXKeKH51eiWmla7nbQCU5BwkKVW
d2/YoniDSedH2H3DlIHbu7sYA0en2VQGascBNT4gNw/M6c+yfd+v6u1Uf4yB9l9S/XWgYglEXLU1
Iv+07INctbrWDi4bp79WZMBC/v9bG7uCW9fCe6kGRRbyPmG9c4+71tpB2yDRoNNpDe/1mtWo2NAX
tFjwU0qgt2jFd2wqvfAAVaDAQIkPKI2B2RpAWzi6sVXh3y9V/v2S7cVqt7dHAxbO9xPZR7UEubLx
1TA4vvw9AsiA3P+iv+3ym9F7VQ1SHQo+YXW1JRDeYLXTNhAO4rbxGnTGwzZ+ptjQF1T2kOlwyBjY
ghl4cz6g2be3s8WQf/j7hzPoim43GfJvLdVfVbXr9fYNgt4ss3JyioTfWFv/cpe7ZnUV1aCchZBr
t4e3Wsj1y1riZL6gqsFA3Md7g3QHLv24YAvHwHYtA62cAo3GAeU+IOrBWsLxjR3sC9XzjyYn9CPK
OLPKPoF/lZUNvojpBV5/1heQAa1iskd85kqmQaJDxS9UfcKmwN76VuV5IB1Eg5AV25ENKePR9no2
KqPxBZX5EZ6BdlDgNpWBiaGRaXQujjBQWA+tHwfUzoOYTZtde33NqAfp0PqAlH/IijZ7x85dntoa
ie9XhbWH9VdZ89xr7oYtrarXYrVuBAPOVa9eXGzB11xrq1bRz6kcFThosoW3N7WhY3fYdRwkGX3f
rmiv3yz6ghINNlmaqRfDGOghCuxXGdiCFChZD03HAZsoA9VxaLIOpt4S6HW0C/r7JdLfLwX9AQS7
okHrWtX3W6vwj2kJkskTtrWIajMDA0u1CoSQzsJ9ju+PFQ5u8Ebb/4x/SqHd/kuFg6oG3cH4Hgcb
GVTuqFPnR9i4INu/Axho34qeU6owEHphsi+ghoGy+0GazHhXKjEGDsdbO5wKAWX8w2siPLuAggL9
lL4X5dWQq1q6whtf0FjrBYv2N1arOxzeWoM+gXVbJZKQHKHG9mrU0oqP3GHEQWxFf2/ctzm1L9iC
n9TEFEgZGN03oGXglMYB0Th0syu6t71d5N8vdfqD5InuDjbzcS/PPpLq7MFwS4s1ZfqzznDYb1E+
xpFQ5WCDIxi2/hnfAHolE1+wQ6GgL96728bdSWIwLsiODTACBro1DLQSBibtg5t4H1CZB7G0rlu2
pLwC0lJIy5etWFVj1eoPCsDctyu6y1mj4R9lX9WqqtWVq2qecQa6thDZJS+dO3fttFehz1ANciwk
GjRtXLOkgrQLWrZs2YqVa1/4JfVNndy4jNMV6I33Cr5gvdQXRAxEvmAr3jfBiRkYYgy0MgbSOFiz
Hlo2DsjmgZvWFwLlc2ZBuuOO3Ly8/PzCpYr+BA26o7ujv2rk+aeyD6XVlTUWV9hjt6ahwPZwOLy9
AX2GKpDnII6N66twu1DLoF2oYYVL7Swm/iUfE4MCewNtKX1BxsBWfM8wMLBLZSCdi7v/fnE9oHwu
WOMDvlCemyOmWeW8/jqUfda7QIHhljrO91PYt6pqVeWqyqo6i2dnF9FfsmxFCgzvDDZVo0+tqlpd
pfcJa8xl+nZx/bBKQac/Fu+NtWtGBht0DET7uWEGkn0TiAIRA4eGOQXK4mBuNaA+Cm6sKZqVA9/x
HXcgDc4iDbV36AloA08aLOg28fzj0urK1dX11u3hX0kUqOtE7J7wznDYWYs+pSchnlH5KW2X0izU
LsWr5mJiV7AXruEui5EvyMYFOQbagYFuYwayuRCLLA5WxwHJPMjGiryCEkBNeXl5WVlZaUlJSXFp
leoDUv7ZGAOjXgsX92L+IY6trsQK3Gz1BAP2FPpDudUbBAt6zFiBWIOrBA5WVdeWo3aV02bhdpVU
6mJifB2HwH7xnW0G44KKBvH+MW0aBkb1DDSKg/XjgHhedW1xbvmuXo9THAP8pZZ/cA3/8tXdu6O7
ApbaSg3/VhP9Va6qtdi7wjudL6TuQ9D7wju70DVcKdfg8uLcskDYyT0hU4iJcTxCNOgKAwN7o7ZG
1RdskPTDjUosTvZNYAxEz3OQM1DnA8rGAc0V+QXrY/Hubb/U+oAd7Dq2Yf212tsjSIEhezXTH8mV
VEWVKyurX3AEg2Hnn6VWoDUchBywVlbyGlyNYxrCwfL8gnW7om58ZLo63MAXdMaBgfG9neYU44J4
T0vIGgb2Mwa2IAWmGQc30HkQU72pNLd0J3x/nVwMLCegvRPst3vX7nZTjcA/RX+VVSarZ2c4nWvY
2r4TKTD8Yl0VfE7KwdI7Srp274o4xCcFa2JirEBPL06eZrPBuCCNh1UFAgOdaOsYjoHkvjiqQG4u
RBcHmzVzcfWlBcvhG4z5HIYxMNFfa7snGgYFhjtNtYx/mH1VTH+rquucfqQsV6pe+IU/c2MFBl01
1SvJZwlHOQ6W5i9Bx+u0Mw12GGhwm783hjToZ7PEmnFBZW4EPz0VGPicQ2VgUFFgC2WgPg7WrwfE
ESO5F7i+prSoC31/YZfTKAbGCoCQqgfpb9cuV2O1hn9IQ6tWgwLNrnBw585wVyvY6IUkxWrdid4X
3Lm1oWr1avL5Ss4nhLyypPBlOFr01Q7hScGSeMTVG0MnEPdZzfUaX5BbL0gY2MIUqGegVcPAZt2a
aPlamLrycvT9RXu96ji0JgZuJRldwaCJ8HbLhmrm/3H8g1zd6MO6CjvbUijQQd4XdDeYKon+OA6u
RgxcXV4WRkeLuujx6ZWsapB5g55oPIoUuMNuNfNrZXT3cbJdtFo7NL2wjIGae0K0d4TQcUB0B//a
FzFBYnucTtYHa/lH7Ej0t2uXe0ttDef7Ef6tRrmqKbgT51eR0JIkK33fTsfGdWuRdvUc/N+Wt+zC
RwzatRTU+IIxgsBeX8fGRnWOWBIPsz20Wsm+CXoGNqsMNIiDNesBETEa7eAD4LVYAYc4D9LB+4Ct
dg/R3+7w9s2mtYr/x+mvcuXaxgjW1c7gdkzBF5ppsaj/tqLiRu+Bd4bd5rpK/FkdB2ua0bHQMX2s
DYSDigbpPLGvl6zY6vW3tZgbdP1wkxoPk72lrVbKwO1aBoINGQPTjoNN9eb2vUSBvbFuhzIPrPMB
7S6iv93hXW6LqVrPv5WrVq1euTGwMxgMouJMpkE7ec/OYMDRVFMFn1u1SsfB6i3hXWGswd2ddptd
okEyLtgZixEG9vrsWxrVFYO8L0jXTAsMdBIGhikDsf0sRIHs3i6LbD5Yvx7QGkUExNkr+oAsBsYM
CmL9QQ5uBQPq+YezKYD1h7ID6a0ZFwvOzbhgHXZh/UHxOxpNlfSzigapP2h+HSkQaXBXZyuvQZGC
YdxyRHFve7PZLImHm3gGIg1iBrqnwECZD6iuh7buJPrrjcbCnY5fyvpgm73NCWeCUzjgaAYFavkH
aeWqlSZPkCWf3ZpEgDR12UCB8LnVEg6au5ACsQaDTrvUG4S2OmP4Coa0x9OOFCi5m5itUTBgIOuF
LYSBSeeD1XuC1fXQm/2IIESDO33tig9o4/pgiNAI/6LhXT6HxbyW8m+lqr/VUFZVbw3uRFcxKl2u
Fqo7i6BB85Yu/PcAaNBjMyMFrl4p4WCtGx8PczDoUeJxdX4ErhVru6+XXj3xsNeO/JgkcyNsf31g
YIchA1POBzeo6wHJOmOzey/6BqMxpMGoz6X3AS0/N3ujhH+gQI+tpaFax79VK1eCkiqtAUVdwYDL
BnJrpsVCXs1rTS71LS5rUx18GvOT4yDuh6vt4TA5JsQ/Ya9D5wt2WE1NXbEoZiCcQcDVbhUYqPUF
G7GnRxnYTiMRhYFkLkRloMF8sPaOkPq6+gZHmDEQWTDscYo+oHn1ctN2yj/QQ9jd2vTM2ioN/1aT
XLmxa2cgqOSudqvlBT6bli9d187+ujPwqmOLeX3lapWhqj+4GnqRwG5CQczB4Han6As2VT2x4Ve9
Ssuj3e521As3SOLhJk6BoMHnOAYGo1GsQLoumimwOVkcXK/Gwfh+kJYAYyBkSAGvq5190S9UL61Y
8WxXlPmAcAVvtVrqFAYi/iEF4QyplpMXiDGw3WmzKtduZUXFsg2eoCpSj81irq6kn9ZxsMHD+mHk
we+OBDxORYDWmqUVT/wiEMNtxq1HX7zFzO+ypYuHcbQrY+BhLQON5oPNGgaS/WAa3XsV/WEr7gl3
Ol/YYqpfvawCTnn9dqIBrL/dcAW3NtWy8T+ef/Bz5fIqa4BTIORXu+zWBnPV2seXlpeXL1u39VX1
bzsDri1bzOtWom+A0yDri1fXwDUc5TQYhdC5HbWrErVr+TPePbGoqsCA2/FnFs3dI5oxQWUvS1Aw
KFBh4AFDBqrzwXwfzNbDsP1gzLagqj+swWg44LFtXL9m3YYmW1dkdxRrAOsP+mC7tXGdqj+VfziB
bHZi7REbIWv6tzub1q97YtX6Z7ZsVayL/r6zC9RZX0U+Szm4mtNgtcUb3sV8QaTB6G7arpoNz77Y
tQe3FDMQNBjxuB2tZrbDkTQebmwRGLhtigyU+oD4njhzo2e3ykBiwWhPOPBq12vkm9+l6i/c2W7d
8sz6Kj3/wAIrVq2orGrtCgY02d+13bP1Vz7t7wPt1ibz+nWV+PqVcLCmtj24m2mQtWM3kLPr9Qi2
HLl+cd7rdzscLzSZGzT3jghjgnQfQcbA7VoGNrdQBVqE2RDZfDC/J6CpzmwNAEViqvXUBN864d9u
rD/wYWzWzdAJa/w/qj8kwXq3aiGlBJR/B1UN/iUIsAE6YZxWEQ0yDhIJNmIKMg2irEsxosGQx+mw
tZhNyh5bsniY7ecrMLBnH2agVcPAJGOBXBxM9oBubLA49nD6i3G24/UHPmDAbbdtsdRW0/E/kX9g
xeWVq6otXYFgOrnLvsW6sWFt5XKiQIGDZI65Gvo3sB/1BakCsRV3M9sRbvfu7nrZ3WFrbJTcQcfN
D7M9pREDX9QzsEXGQNlYoBoHs3syzTZvVK6/aBTzh/qAIbCftdlcjX3A1atJ/LuS0x+kqgZ7gNOf
Nim6fNVptTZtNlEB4jqIL7hajYlrNzt3Yv1hX5CznajA3qjP7XK2v2Dm7uJs0MciZryHG+2FKQMf
TsLAdOJguieWucnu2SsycLdWgXgcxt4OfbCpSoh/CQGBfyuXQ368sspsC6TW36sO9Jz2Z2pWrVyx
cgXRoMhBFBHXmLY4w3w/rGqQs17vHp/D/bLT1txA7iQ2i2sFdQy0PgdRlsjAIZWBzToGNsnmg/m7
gutMdRtb7P7ovpgeMQoDUR/8K7Cf1WqurqQzQcwH5BJYY+36xvZAihR81b3FuqW5ybRa/egqhYOq
L1hrbukMR1RfUE5B/7ZtTleH1czvNMjfNyJjoNIL8wy0EAayPbLU/REaRQby+jORe4ItLU5PVGXg
bhkDkf6A+zU1Ov6twvxD+kOlus5iC2h6kaDQi+z0If1ZzebKSvSpFStFDnLjMvWNra4wHRek+tul
MjCKrhmsP5fD3mjmdtgS4mGRgc0aBkY5BlrkDNSsixb2RcWptqFhS5vTG5EzkIwDBsB+9jboN6uV
GFinv+WorF5Va2qy+5IJ0Nu+BUiz0VxTiTTLa5DGxKvpuGB19QZLq/s11RfUMzDsfXnby66X7C+Y
lbvZuXhYWCPTTBjYkoqB3P3BSe+NYztC470IzNbWju2hXTGDPjjsexnpr2VLfY0uBlb5R3OlyWSx
ertek1+9gS63neivuvJxrFnQ4KoVMm8QNFjXaLE5A0EjBkZ3ehxuB4SezeZak7KbglmyTotjYAti
4LbUDGwyYmCDqD+8L0dD4wutDlfXTg3/CAN3Bra3g/7g+kUj8GQOWImBef4RO66qrKm3WOweqQq7
PO0WyxbLFnNj7drlWLNaDQoxcXWd2WKzbwd3Zjfrh9W0K9zlBv05ITqyaHZTMOs9wUb6rHbKQKfI
wGYNA2VjgWZ5H4z3Ragxm1rR/Ttdr4fZtUs1GA6/6nU4wX4vWbdsMK3VxcArMP9WEP6RXLnSZG6y
2Nrd3lfBYgG1vNq1HT2xfQvor7G2ZiV9/3LsQ64gDFwt+IJVlTVrm9AT4dyBQETUYKQn6He7HdtA
f+0tFhPb0UPGwMZkDGR+YDNjoGw+hGcgPxZI92Ihe2I1W1shwnF5wBHeRXEYCQdf9boc7ZBAf1vM
ddVkHJDNgXA+INLR8hVgw+WPr3j88eqaevC8WmwOqI4K8dUuCFdtLeTqMD+D+Pf4CkGDLCbmfcGq
ysqGjZZWaJnL4w+Ew0SDe8I7QcpulwPs5+iwN1vq67gdPeTzIkkYiBRoURXI7RMoY6A6FmjCz9VS
9oVpMCFxOxxup7ezq+tVyD5Pp8vdTp5EZMP6q9LMguCrWCQgzqtWos0XtlgsLa229nbXVle740Xb
c+D5oavX0mTeUFO9knv/ctYPa3xBvG6wprqpucXagdazuLykXV5P5186XwbrbUPXhoXoD+88ze8o
I8zN8Qy0UwZ2pcHApiTzIcLeRGhvjGfw6bbjp/A60d4gjnaS262tzS3m2upK3TggR0BsxeWQcaqs
McE3b5GkxsYGE+gPvZP2IRpfUBwXRKP7G9EXYaNPB0ZNo+nldkervcVcXyfst2oUi0yBgfL5EH0c
ou6LSvblqHthi836EqjwZcV2RH1tlqbamuoqzTjgKtYHPy4qEFnm8RU1aKcN1IaNeGdnUiyNGzaa
0FzwCl5/jzNfkGcg1iBZK1O92Yxm02iLHLh9qNg7WtFqBHVXGY6B+jFBDQPdoh+I94khDEx/PkTd
G4vuC2Oq32JttaELGSXU1lZbq615i2lDdXUlr79KXn+Yf1h/UJS0clUNXMdoA5qNrD2oKaYqdPWi
tBy/H2tX6wtq18rUIBG2tdrIQ6pRsiMst5otoAK6u5baD7NdtTTrBJvpeCpjoAcxsCeuU6DeCzSc
D2EMVPeFqatvaGpubWlts7W12+ytbVZ7ywubLXCBr1XXwvA+4EolBuH0R69iNDYDysDrH8yN+Kim
n9fBBx/HGhU0uJzFxDpPkKwXrK6rM2+2bkH3CrbbwCNt67C2vdDS0GCm+8rQ/fdlu2opa7SMGHjA
gIGNkrXRDZr5EKpBdV9AEGGdqaFpc7PFijZL2tK0sdFsWl9TXaOuB1xFRwI1MTCyiGI7JsKVqyqr
19StM/0czLi+DihQifsOlpaTfngFX5USD68S1wtC60yNwCZol7XVugV1Rc/AWdTg/VbJrtPJGUgU
mJKBzVIGNurmhOs1DMR7VLF9OWpN9U01FpPF3FBjgt/R9aiVVdxcMDcOuELHv2Vgx6WPL4OyFFmx
enn1SuDe4xB5LEe/wX/XaVD1BcV+mFs3XVNnaqyx1G9pNNc9A21ne2ux3d3gbHS7agkMpM97pfvp
qwxECqR+oHh/SNoMVPfGYvsBKvcEq+uhqf70fTBS0OMr+D6YpGWPMzsuw3ZbSn+n6A9ZcbnOF1TG
BVUG4nvy2J4Kyn4KbO9ptrubNhbRzIto/UDEwFCP1A+UzQk3yOMQk8BAblcsclemck9IlZyBK/Re
ILbiMqo/WV5GexDBc8QRMe8LqnPE6r0j3N4ytdxe/MLugib53DCvQHtbWgxsSmNOmO0QWFteW7e8
rKzs8Zqq8kq8L8LSCvi24YdyT4jaB1fKxmH0+nu8nNirAr1WlMG/UCnn36H4gvJ4GFJ5ZeXSstKy
pVWrylfhPRUqoF3QOKJAdQd+fud9bl5E8AObyTOHeQY+LDKwhfqBFjkDxfkQnoGrCnNX1pTmFxUt
XZpfkr8UvuEiSFXoh3JP0mplPYw2DpbpD67X/Ln5JWCxEnhdWpJfnPd4QXHh4+UF7HrGfY62H9bE
w8sKcpetRu2qqIB2VUBbUJPWoh9Ug+peq9zulmb5WmmBgdv0DGw28APV+0OEfQL5OOTfL81fXltS
DN/p3NKa0rnAmLy11XmVeWvX5oH8SgsLikoKiyuLCwvLMQOJr6ZqcDlmIIqBOQ2WFjxekQ+2yqt4
vKA0r2JpQWnB0oJlBRWCSJEVkf0N4uGlFflLK0uKgX9FpVWlRcBA0i5oHyiwtLBwbmlhSS20q4Lu
siowsEHGQLBUSgYmvz9E3CeVETB/VU1xQUFBRWF5dXlhzdqlBTVVBeUFVdVwAtXFBZUFxVV5q3Kr
ysuFOGQVi0O4vILxr7ho6eO5j+NSVJy79PGi4vylBcVzC/LLl+J3YOsliYcJA/OXrS7Oz8+vKCiv
LC+orlqaj9u1tqZgaXVtSUF1QUldXnWeqaJc2GFV7wdiDSrPek2TgY1pMdBEvMD8FXVLl6LvtLym
vLC6ZmlBdXU+anH+0rVVxcXQ6Mq8yuKCworkcTCfioseX5q7dBmUpYXF+EdxfnFBSXHJXJGCK9iY
zEpxhpjMD8MXWFFRWVJYUL62vLAKvti1uF3VBUtrquGSKaioyYdvvnCphoEGfiB5tpLAwIihH2hO
Pien7pOKNZgPDKyoLS2cW7K2uBgYmFezKq8qrwquFlBgcWVBOfxPRWVpoegHahi4AvvI1AeEK7Y8
H/4Fissvzy9fhpRXUFFSUlq8lPgzGgY+rsYi3Jhg/tJVpeVVJdCuyuJiaEte9ao8xJU8YGBJcTVc
u/mmpXWlhTXck0du2g9soX6gLBZW98sX1sVQBpbn5+YXl+cX5lWsLiwsXAVfcWlBYSn+AQwsIQpc
ml9YUErYpBkLxOOpeByQ9wELCwrKQX/l+SAQ/OPxkrkgxPwK0ReUx8PkOGX5d+QVl+cV5FUsLygs
XAHXrtIuYCBV4IqCooJSmR8oY2DLTTHQou4XLfMDa0Q/UNgbS/ACqzTzIXCmmj54hYEPuFTrCVIG
rkg2JrhKjUXWcnspsH0u1X1W1X2myXiMjIFNoh/44i31A8ku0WyPVH5/rCqZHyhnoC4Sppbjk+pH
8/2wnoGr9WOCeDcFtu8v21+Q32s6pR9ovtV+IHs2OouF+T1SqQaVvRFkfuDq5AzU6E+jQSUeFvzA
5fp5EbKfgrCnjLK/oN4PNOn9wPqp+YEiAxvT9APVsRguFl7LYmHl3ky2LnplWgxcxizH0jJiRSEe
Jn7gCuN5EXJPHttThttfkIuF2XjMN+EHmgz8QKJBfo9UhYFr2e4ImvuSlPkQgYErpAxcJo2HtX4g
6oUlsTCOhmWxcK0sFv4qfqDlJvxAzXNCpAys5DQoG4uR+oHMchoGLhMZmMoP5MZj1H212C6rLBrW
x8LfvB8o7FOu7Yc1DFyVLBaWMVCnPrkfuFLiB5J7Rsh4TDoM/Ab8wAaJH0jGA2vTHg+UMnD5Cv1Y
oNKDEP4to+MIyWNh2XhgFRsPrDJk4NftBzak6wfWKntE68YD9X6gZjSQjCgk1Z9yHevGA438wEqZ
H6hhYE2q8cCv1Q+sS8HAmxsPVPqSZXwv8rh2PHCFZG54tQEDBT9wquOBt8IPrDcYDxSeEydjYHXa
DFxO+uHHkzNwuWQ8UL4+hszLaf3A2upbPB5o/WrjgWReWH1Wko6BVeL+MJLxQLwu5nFtLEL7k2Xq
vIgmDjGeE6nUzYkY+4GaeWGTMi98035gs+QJ6vJ5Ye3zktS9osV9AtdKGHhTcyLLpHMiy3VrpcV5
4fT8wDrjWLjx65wXrk2HgeK88Kq05oWpDlX9Pa5lIPYBJXMilau088Lc7qpCLFyn+oG3fF74+1NN
/xaXf/v92ST/W5pn4/JtJtIGknHb/i0u/3bKZ/j9r31emGlQ2Stf3CfVIBZR+uEVWpEt0xTdnNwK
2dqYVZq1MdJ54VqDeWFlnb75K84L69YHGjBQiEXkM8NqLMKvDlwtXR24gllRz8FlhnPCyjpp/fpA
HQOV541wz1xKd164WTIvPJX1gfVJ1weyZyYlZ+BqSkGDeFhCQWlaLomDWSSs6YNFBorrEtiTiNNa
H9jy1dYHNiRZH0g0qPiB+JkhbL98da9o3frASoN+mHo06tqOx5UxQNm6mFTrAzn9VVcJz0Bk+rsl
6wOFNdIWIwaaKQPrhfWB5NlxNfJ+uFI7Jkjuk1slrpFeIV0fY6g/GgfL1umvFNZIVwr7SxMGKs+e
Y31wyjXSBgzUrw+k94k0NhsxkBuP4SiY5ngMHRPU3Ce3crl+lTRnSaEPodFb8nUxKys1e6vyz7xR
Z0S0DNTfJ2KW3ieSph9IexLZfSL1hgxUFVjDPTOEi4aN5kVWUiumqUGFfys0+pPNh7DRQP6ZS/q1
WXXiUzcbvtn7RIR5EfbcJP6ZIVWG62OUNYI6DhKvZoVyxT5Ofy/jn9F9IuKcnBqH1HDP3sStr/s6
7xPRj8c0qAw0cc/PlDJQOi+ijYdXqOOCTIPLk/BvpXw+WLxnuFJgoDgWqIlD6kxf8T4RjoHkOUqy
+4WbNjShgnLTLzY0boBUj7O6QtCAgcqu0bJ4mK2T1lGQ+ITLlbJSTz9DH1A+J1zNnn0ozgnXiE8e
NthPWrlfWHKfSOq7NZtw+sUvmn7RhOyHEnlBVqwHGwrRcI3y1Fb1qTWyVaqr9HdrstX6ogqXc4XO
xBn1wNzdmumMRvMzIsnuWE//bk3Z7pXYUvUbNm3asH4TpPWb1q1H/1gPP9evX7eudsP6DetpPyyM
CKZapSqs0pJqUFWdXn35uZBKVy7/d0VFSMv5RSsrC0pXlubm5eaVkN2p5aPR6qqEpXn5+UtBf0Vz
TbXFRfVL8yGVmtB6rgLTcvQ/RY3L4Ge5/o719O/WxNcvmA+M9TRJm55m6amnn3oKfq5ZV1sLKqyt
qU1vRGa1YU/MIpLlzCNkOlTzCjYGvXxlRsaMGRmzVubOgJS/auWMGeUrM3Iqc2ZkZMCLtg/Wr0qA
UgzvnZFVa8rIrDNlZpjQ/2bMqs9AL2b8P1nmEvSWjP9Nt2uHU3/HuvGuHU0tGzasX4dM9pOf/IT8
5BJYcQ0ocoN8dUKV5skNhrsWGWvQIMN7Z+TA52ZkPr4ic8bKyhkzMiszclbmzNBGIWQ0ukYyI1c8
Y25NzgxTbUZmfV1mRj38L/IuwHpAwJIZxYiB8GIpnlH41XbtAAGuI2Z7UpaWPIZEWF9vOCq9Vjsi
U6mu0tJpkPbGKxQW0kL/f4Xa+65YCQZcWT4jfyWocCn8z4zCjJzVWIFzhSjEcIU+VmAOUqCJKDAH
rtf6jIz8/EKiwFmgwJz8rBkVaOeiqe3awXmCLXABI/txNvuB+M+fPLZmDaOg8Pxq42hE1xMn4+BK
ee+7fEbOKmzAVbkzyipn5GVlYAVmZWWVakZiquQr9MFieVkzSkGBplqsQLBZgQldwpmgwMysrIJG
fAkXijsX4V07PFoGtjAG6nYxb2qC6xeZb968hU/edydK8/DLvIXo5T7Q4FNrQIFyT1BYn4BT+ePA
wJVlK8GKq8rLVy4vKytH4kNPDShbqswUK5HJCqY79hs1+kAKBBQuXZqRAQzMLZ8xAzFQ3NW8qsoo
Cqmpg2u2rnRGnikr4/+zNCMLFDgX9cIZGagPhmsX9cDw8kcZWcquHZrd21gsnHz3tpamJhDgk3fe
Dum+eejn7fPIC/0/kOBTa9avrxNGZMjTBfXRSElufm7h45UVuRVIf4WF8K/8vNySlasKcwsKCsqV
3TuSsY+txgIFrlhdjPqSEmBgHqgPKRBSBrcqSzISw6KQYvTerJraUlRFRQMY0MwxECXMwEKFgTe1
e5ulacMmJMDbb39gHojugXm3z7sPLDcPJ/j3nbf/AAwIHXGNYTTCrdKqyC2trJxbvhoMiOYuCgtX
VeSWryzJrQBbchxcofiFK+io8wr6/yvFEUB1Jo4fhakUn/S1VtoHk0iYu09O2DXmFu7e1rJh01Ng
QKRAMB02IFHgnfBy551EgdAPJx+Roeu0SnNXV5WXlwsKLF9dmVtKFLiKu3ZT6G8F2y1GuodlpdYH
1EchXBxSl2I0OtUOllbGQLKLr7h3USPqQ8CAPwCt3X6nokBqQGTVJ5987Cnohuk61RruWdZ6X7As
t7KyIL8AGRDpBWQH/1r5ODjEhflz584V+2PWJ/OvK7X6WyXZrUMzEq1blVUjrkkw6dYk1OufakP0
p929TcpAzeqElg1N+BK+c+GdUBaCARfiS/g+fCUvhN7lRz+BXrheNyIj8wWX5hZXVRUWUAWuIgqs
nJv7Y2RLtmp11QpuJw+x0J2K+N2KpLv48j5glX5Vlm51tHTXIrN0F9+O5Lv4NutWaIEbqHQiD0Bf
DJJbqHQi85Ar89hTT9dK42GJL1gG8VcBYiCkYsLA3Ny8slUrC/FvNAJbwZdKITG/Es+4VdtaLOY6
rq9VZ95IvEvaQvWnjLk0oDVY/C5ZjZtbu7a1I/pvJkYgfgmKg+ketvJdfFv0DGzm/MCmdU9rnOgf
LFy48ElUkBf4k6eeWle/QV2foLlrU+MLGsTEq1lcrPqEKg9Jpjt88k8zhFqrncMffzqJ09Xzia0m
Md5ltBNWJHDrD9iYS0OjudmTuHD1OlRz48trF4Z9zfjJ6hb2pD1rmx1lm7CTeTCdnczR2NUm1ZHW
BiQ/+gmOhjfU1yVZrc+eZ6h5kqHhTpbyVFmp1WDV2i3Rj6998u7Bva9sf/eD85euXr9+MWqtk4w6
C+tSFdqp+tvYnvjk+qfvHdz72nMH3/sAGfLSQVcLVSCejwPr2YkCpbv4JnuaQ1PLerDgUzT0ZbEw
NSaEwk+tB/vJVmnpR6bXap9ms1IfF6NRaspCsQDbKpWnGGLGWaIXrw4/dndWZkZmVs4deSVP7b90
9ctP3rAhX4/0tYR1tSZhNo7or4HRDnwWR+ISVHRPDq5oVl7xGqjo+qejbk6DVqTADtvNPM0BNLh+
07qnnyKDMZCexv9+Clvv6afXrVsP9pOs0lI0WC0+zVr7NC/Uf65SxgdXaXe1lCiQ1FGz/eNrR8ty
MrMKKwY/+O3JwUHXz5et+dW7VyfP++oIh8mKCbSzkjAbRxmI16AiBVoCF66NoYryl0389rcnTw7u
XFex7LUPrly/EGlD/CMMtKsMZE9zEJ5oYxEUyHYvorEIGo/ZtI4MBv5i03pQJBrVWv80/KsWjUpr
V2kZ+YIcB1dp9zESdjXnecheK7mndkGpi37+6VN5OXe9eHxQTf2uZ/ZeuH41Ycb8U/09YTauQfT4
moauQkVZ+dtP8BW1P7Pn/PVrYw6egTYNA1M9zUF5rmFTUxN0Jb9osdleeumll196yYbGpiG9ZHup
paWlCe1eI6xUrTXwBREFa9DmD+jdJOHP4Cu/phb+uorf2VyiQPWp1s8cvH6hIu+edt58xIS/OnPt
2rCFzXqQebca3gck+iMzbw3mLWPXL5TdIanI98q7166Pd1jIuiy6Fz9VoPg0B+1TvVp0Y4ItLS9u
KCueK03FZfWbzbrV0qBBvS8I1zCci3FFa+sqGQsrlThDKZX806zN45MXyorWDEpS/6v7r3z5rrlO
XYGKGMj5gLz+Gl+Y+BIqqpBVFPMdvDp51kXGYQgD7ame6tUif6qXpcU0N0kybTbrZueEFfuKBmtM
dckqgl6H311fLNwYX2XN2PUrFeWeQWnq9+3/fHLMxGbd0Lyv0C+bFB+w3myZ+PKTivKgQUXBA1cn
J+x4dT7bh1/+VK9UTza0tpfOrXjnH6XpnYq5pbZ66Yp9/bhgtSV5RfXVGt9wtcLFSvUZ1pXVu65d
+/my/kGjFNw/ea2XrTxALRNWpfI+4N7r19Y8EUta0TBjYIetw5byyYZaCpIxwWZv8dwT/2iQTswt
dpnrjO5aEkcGa23JK2pZw+br9FmJbyvXbrl0o2uN8WkPDkbGbnxqp/xDiY+Bazkf0IEq6k9e0ZW/
xCs6qAJt9MmG3V7x6a7WpE93tfvmzv3Hf4yuX/9zbX5m5z/+49y5nkZ+hQIbF1RXKSgarHOjiv7L
59e06b9//o+oInudoD9Bh6r+qsa+eG9dMvsNDvoufTlO+YfWHQjjgKoPaDn7ZeqKJs8jBrZ14Gcy
3eTTXa0BdN7r1khSDTrvLotmtaoYj6gxcb0LVfT/fHrpoiZd+vRTVJGjhvcLxQIxbyUpvk+vPRcc
TJ4O3bgSwPrDDKyp4cYBKf+ghK5e25q6omu9CgM7pE93tRkwUI2H7diA5YUF+dpcWIbO27/ZpFut
Kty9yTRo6kQVXXz/xMixkRG+nDh7EVXUXrey0igrCqw5OznWNZgqgXKeUdYdCOOAytqDxjPXz76a
RkUXWkGB5HlMwhOuw9wTrlvIE66t0idcW9peR+ddkC9JBei8fVSB2vvXtfMjaxuwAk/3/399Pt9f
8yXYfxpV5Kxho6Kr6Rif+kpX+VVVt39y47lYyvM+eeNqtI6tvRLuTcJjfoiBv/p08uX+NCr6fB94
MSoDOzADDZ9wLeuHiQLzcmUZK7BRs1pVP0dMYmKiwJEdznb0xFe12Nz+UaLAVcrY3kohTllVye42
qhm+dt6d+ryPfz553szuwxTuTGJ9cPO71893pVXRhRZgIMRyDg0D9+kZ2CKJh5uoAnOlSVUg9QW5
uzd1MXE97kQS/7Fts+VPN/OlzXMAK7COPp1rNZk75gud26j6Py5MHkx92oMjlyaRBMmVwc2DMAY2
mB0XJ4fTrCjewhhowwzsZAwEBY4CA20taiTCxcPKGhmiwNw7ZJkwkF+tKl21T8YGiQJ7/6PF/Cd/
+id82eLsZwpcxT31kC90bPl/j16ZDKa+ggePfTQ5eb6J7s8rrEilPuCG+JXJnelWxJ6LqDDQq2Eg
JCkDCQXbQui8Z0kTUyB/7ya/al/gYANWYG872jv8T/hibu+lClSfeqg8/ZC8Uo5aj39+fW8awjn2
95OTV/bQ1afC3ZnUB/w/Tnz+RdoVRVUFAgO3ubeLDGwjDGzRMFCJh4kCjQ2IFGjS72ipnR9ZW23y
YIfSbqJjJWzMpNpsjWEFmlZXsvUz3NOvcSZzu+s6l5SWFBYVFRWXlJSWlpeXVyzbIb/yLk5OTp7Z
SGbcuHkQYCCOQSzd5659emgwrUt4cvKsA+nPAQp0cpEIY2AbYyAe19I95dpCGZgjTaoCNav2+fkR
5g824Eu4x2r6o+o/+iO+mKwRqsDVylihphCOWn6aOWMaSnjmOwNSZpnhlTd5yUNW/mEG0vWAdWQc
0Bq58MWloXQN+EkMP7MRFNjhsG91d7q7fUyBY6BAG+uFDfphokBjA/ot3K6+qi+oxMQKB+uxAnda
ayp/9kc/40uthRjQtBqva6FPH2bPQMT/xnNr1bZCYj81zSiUG/ACnPe1A2TtMz8PRxXoPHBx8pI6
hhVZVlxYY2zAL8c6yJ7sTIGUgQm1FyYMbMHxsHZ+mDAwiQKbtav2a2t5b1DRIGFgsLF65cqVP+PL
2sYgqshVV2mY8IRb3fKsGUR8KCUzID7vG2dbyUNP+PuSMAEt3ccuTX5KDNizpnBWVsaMGfn9xhV9
4MFPlbS+aHd0uLZ1cgwcxQy0MQYK8TC7aym1AmWr9iUcJAz0mSv/3eNirmr4axzK1bMdf9m8iVKq
cEy9sSgjI6egqBCCory83FmoAbOWGRtw8pNuPOPLjw1iBTb+hx2nrkxePTnYv6VwVmYG+Sqy2pNU
tA8/E5YqcBtR4L74gMpAqkC+H1Z8wZQKtKir9uUxMdUgYaDvT372+OM/xpm9/uxPugkDq7g5X3EO
Ds9rVOTMyL/yxek00HX8Cp7q3GUiDFTGBhEDG8xmW+/565PnS5DxGBNm5LQaG/DaIcRABzDQ2QEM
3K5hIOqH9QxU7lqy404kS5rQeQcs9PkOup19NRwkDPT8yb9fuvTHS/myso4YsF6dOybrCdVX9Pnq
woyMpyYnPzqWhgG/QOd9fdiCGaishAENYgX+2cinu3IzVeNlZOUWLZd6hcev4YrecSIG2kUFUgYK
CpTFw7ZQcgMCAyV3L0k4aMYK3P5H/36pdmu2mu2EgWzuuKqS1yIqiKGr7piR8ynI4WRq7+19PNl+
Y8KGWqbclYT8ajwT7Dx9rZheuWC8vOKK1v7kFZ31IQa2vdjhcLjcKgMPAwMhQm6xWTEDBQ1aaT/c
TBlobEC/hd/NSLx7SeAgUaDrj5YurYBMfuLXH//MhRXYgOc9qtj8MV/Q5x+flVGCTue3KSV47CJZ
rvCBA61DUPiHrg+8F4fn4ngeMmBGVkHp0tZY6orO+xyEgR1EgX6VgW02kYEtZG6Eu3MzLQWaDDhY
w3GQKND5s6UVmrT0Z06sQFOVcncnr0OU0eeXz8p8F53NleMpvbcv6Xl70D4cZH6Y3peJBGiJfv7D
nIwZOT9c74qlV9GFHohBHNYXHc4Ol4SBoEFQYFuLqkDeF0yHgfR5fbWSmFjlYANWYLvEgP/OSRnI
5t10GcWzywryyemklCC58CYnP446GkxmYS2WuaGxoXn0QmHWrKc++eJcqoqoACcvHtgBCsQMdFAG
RhgDbZiCoEAytt/CGKhw0I4VOEOa8CX8As9A3Y5GKgeJAreuRAYk1y99XbqyHVXkNlWRVKkUttYU
zSjXrKjYS07n81TnPakYsMVUX8/dmU4VeOi1WVlFF9Ko6HNmwCEP9CLAQCdioIcp8DAo0G7F/fD9
81vwCjjeF2wiviBR4Bf//Zp+LuMLokD1aYe6O9k5f7C2wZv8m3A2KGsJdQV9viZ+g53PsXQICJdw
j9WMGaju0YZWY72wtyIrZ8kX6Vd042KiiygQMdDNGJhIjFAGthEGWqW+IGHgFd1MxsWLl64QBip3
cIp3cYr+YG212ZOcBW4TXkPDSiVXqjBL93zJLJP0ImYX8OSNjyPuDQ0mel96LW4bXg24LC8rdz+p
KB0SAANHw44OZxsw0OHqZAzcjxWIGWhVGKj1BUGDRIEfnTw+opnLGD35EVMgv7OlIQeJAo0N6Gqo
VNfRaDIeufFdVc7oXJLzvsLedO1sP2YgvzcHvgezfFZW8QXynhPpVHT945GIykC3FykQ7b9IGWgj
CrQyCmp8QcLA8VjwrzVzGcHYOGGg5Ek36uig6g+mUmCnaa2ymlCbcR3bP1EM+PnJEUMnWtHp1bNv
dDY21PP3pZvwatQluTlPpa7opFLRtY9Gg44Oh63doTKwR2Cg7f75ZFzQohuTsRAFjvicrZq5jPbg
IVWBaXCwoTuVAtlaQn3B44b2DyZVC/69/MRDhy4p77kyEXdvqcdzIzV0zLJuM9hv8+qCu4ZTVNQf
PHRFrei3QxEnViBY8NfAwIDKQBvSnw0USMYFrVZ1boRqkChwwPMfNmvmMqydCapA/qmvxhxMqcB6
uqaalSr1FdfROKYacPL6hVOSmfCNr1xQ33LxeLx7s7le4R9WIFo73lJWdjV5Rf6mF7mKLp0Zi7hV
BoICHyEMHEYKtBMFkrmRZh0HmzqwAuPO//AnmrkMiwuPxAea9Tv8Sjlo9rJRiSw6FqG+MgUaZVLD
rqucBSevntcAzLOkYuN5zsQfD8ddFpNZ2KcX9Af5mWGxIo1r7oKKOPtdvzhBFGiDXngrYmCAMhD3
wm0cA9V+WKvAWPvGP9HMZVjs2IB+K77POzUHGz3Jh3VAgWuFXKW+knrcF/jznrz+6flTSnccXFNa
UtH1CW+Xs0NRe725QdibiOxh4L54w7iideWlFa+oIJi8cfWj8SG/kzDQSRT48KNR2gsj/dkpA+la
Qc24IFFgzPonwjwGZJM9Shko7m5ZJ+x0rnLQ3J3cgC7z2mq265G2kDqeGb0+KZrw6rljQd+WDcvK
i4uKy5/9gP/zlxfGD0dboG30biSyV/lmfPeHdUxSkd+zZcOS8pLi0ornz/N/vn7x7MmEz+7sYAwk
CowrDEQa5Bio9QWJAiNW0x9p5jJM1h6iwAZ1ZzdBgxoONnpTKLCB7TKpL2SdS53/0g3xxCevfXp+
/yvrl6x7/pX9FwSj3Lh6dnz4dWhbg4nbl8NE7ggx7/5UUtHwK+vXrd/42rBY0eTVj86OJ37tcDht
7U6VgT37EAOPqwzEcyOiL0h2UejABgxb6n6mmcuoad4pMjAZByFTBc6SZexIm5W7S3SZ1mF7R6Mc
pLSrVz65cEX3+y8vHB/pDRAFcvtybCb3HrWflVR07conn1y5pv01EuDxaLcdM9Cxbeuv3V3dhIGD
RIFIg9b5jIF6X5AoMNi49meauYxqMpURsLKd3agCtRxkawc3e5LPj3oayH1G1dV6DdK1fubgxcn0
0o0rZ8YP7+m0EAWq98Mh/UFujV5Kt6Kr5955K7Hb7UQKpAz8K1AgMHAA98JtdspAPC6oi0eslIF/
3VClmcn4d5VmH1Wg/qlfij+ojg+azL7kBkQKJOsJ9YWO55lbh6+md97XPxgfGwq3o53ncDsaSLtM
7O439/jnaVZ0fmLi+OBfOREDbdsczq3eTo6Bo9Ns9jakwfvvt1mFfljVIFEgmsrg5zHg9Wd/Qgxo
NZM7Vtguv/Wy8UEom71kjcgdd+gLUWCNcq9btbK2kPy7Dq/tN9VZQueup3XaF8bfGkkENqM9iIR9
yoF/6A7gze2xD9Or6OLZd4+/Fe/scBIGggJ/jRkY5RgIGSmQUlA7LujABvTW/WypZi7j35s86Lxf
b+Z31pJykLCQKNB4lVKnmd7RoawrVDO5N7XWtN61+4N0Tvz8+Pj4cNyBZ0AU/qHrgyqwcYs7kZYF
L06cnRgfCoH+QIEv8gyMqwwEX3D+/TY6O6JQsIWOJxAFvlKjfcjM0n//R9uZAtUdLrX+oDpCWEcV
aGhApECjrPDUEohf+OJGqtO+BPYbPeTfgsdeuDvSkQLJmqnN7ZGD56+nrOjCxJmJd47GEQHRM8Wd
AgMTWIE2hYFWOkfcLMbERIGuqh+TeQy1LP0jF2Ggssdqcg4SBRqv1OxspHPIklLL1t/U24ODKU78
xpcfg/3GhqOOBnw3Zh3jn5kpENvQER5NVRHo7wwQMOED/dmdDvuL20CB3s6u7iBT4BgwEPfD8+8n
44KCL0hiYqJA46kMokDKwfokHNzcTdcK61JhOVagme2upi9KPSaLc8/I+WtJTvzGtQtgv+OHYj4i
QDO3MxYoEPi3Ga/5sfniJz6+lsyA15D9To0eCrnJE9opA71EgfsOJHQMtNK1WoIv6MQG9KzUG3A1
YaBV+8QRgYPqfHEjVuCadZL8c6rAWqNcV6/kNu++xLkrRtq5cR0c6PHxt4ajXc34XuCGRuHZ1Ux/
lsbmjtCB0bOfGlf06Ydgv9PHDwUR/yA7OkCBbhdSIGXgYdwLYw0iBXIU5OMRosDj5qXCPAZ6NR/n
FZiSgxaswJ3r9YncL+E11xgmriZzq6d3bPz81S9vSM134RTY78RwfGe70iz1HmFwAxH/yECn1RVM
jE9cMKjo2sWz6Po9MdzntTmJAjED3dAL+0kvnBhSGKgosEXRoLJe0BFMfn9M4AW8w4COg0SDyrqZ
OlNjV/KKOjfT+43x/b5iwfU0kH0mGzYHDo+Mv3tBHzRcu3IByQ/0Fw878a4HDeC18M9ONyn6szQ3
trX0DL8zce7iVV13fP3qpQ/OYv2NxoNtduCfs2ObA+9i7tIw0I70Z2+bP59cwToOIgaWza04aXiH
VpnPqm5zwfmDuvHBOosneUVuM1tbrS8mpS5Uq9cXHx4dn/jw0idXrxP93IBzvnLx/MQ4TkPxgMOi
7PzCdoTBz2kgax5pag5ED42dmDj74aVPr16bJBV9CRVduvDh6Qmkv7dG+vwOexsIjypwG2agP0AZ
OIIVaCMKpGPTZL0gx0G7z5XsHsGtXgv6pg05SNfNQG5wOZJWtLVxfb2ynoHN5dFXUwNaY1BH7vZt
2GgJJg6Mjo2Pnz334YVLKF28+MFH750k5hseivvtzQ24VWj0j9OfuZ7qr5HM29rsvQdHjk9MnD57
/mOo5ZNPL126cOH8udNnJlA+OTYS8yHrYAIiBhIF+pgCD5NeGDNwPhkX1PmCzS1t2w8EjO9S9cfb
m81mXoMaDmIdoj1DNzTZ9vmTVBS1bahfX7++tkaW1bpIbvHtAwKNvYUMNgGJ2g65LyOJA4FWVX9Y
gWxnynrzZk5/qLSHDwyNkTomzpx9/+wESWC/8XdGDke3v4jutcb6owp0IwX6H3k0BgpEDHQgC9sI
A+3MFyQxMfUF7TbfgYkPfvexkM7j/NEH4wfQ9gx0p1+Rg4pPWNeAdlxdv37DL17a99Z7H55XMq7p
ww/Pn//wvTNv7X5p0/o1tWBBNo/H7jnHryaqPYWvLR5/NJEYGxsX09GjiXjIbcFzbw1k7G+zsD85
4R/blaPZ0tIaDCeG4DqmdsO2Q97z8bGhfo8T9Q9tduCf0+F2EgV2MwbuHzw8ihmIMmagVoN0fqTN
5vaFgiGWXscF8uuvB31eR4vFzO82rXCQmyfZgDZxXLcO7bnw/F+SRF67lJ/P/wLtI7AGbUa4vpbN
o+C5FPJaz7iqlM1b/D1occr42AliuxNjY2NDiV6Xp0XY+QoUSPmH2ybqD+U25+43hkbGTiIDnsI/
UDc0kvCH2214pAAUiBm4De0Z43T/GjHwUczAIcbANsJAO+MgoaDCQaRRtD6uA6/x6iC7qJB3w1/Z
8w/1T6CjHNwAbEP7Vjyl3UeUS2RXkMeeAg1uIHvBiZnTnlJ3U7srui++/1Di4PDY8HDi0OHE7mjI
0fBSA9l/F8194LhD2JsXtLeZrVxpYX6GKxgFYxwdGYbv4vjo6Phwor/fY3fZif7a7KA/iEEcaL8E
hYE9SIG4F7ZTBaKY2KrnYEuz5E5i5ak3TYr1tBpUd52Gq3cN2znlJ8q+KU8+yf9kG9OgfZDq1bk8
WupqyT4H2rz5BcdfBiLBWG/oQF88HA54ba0t/B74ZB9yyj+yS4xF3JWIPq+rzbk9GIlHh+KxocSh
3lhP0O3aClck2WsCvBiS0H4JiIFdqBfmGGjDDCTjgioHdfMjZI6O3kts1j59jj7DSn3yg6LDxg3Y
fk+mSj/4AdkPk+wFpykqU+vNQrE02f/S6m0Pef/M2tLcbKnn2EeLRdkRC98jZ2lW+GdlT+vC9wQ7
Xg66w55oYLvLC+KjERqxYYfbCTGIE90nhxgICnyEMHCMMNCOFEhiYlub4gtSDVpQ1FbZvGwZ0eDm
pZV43WpN+VpL09JySEu5pz6oGiRPwEEaBABi+827c+GTP3hy4ZPz5sEL2QzzyTvn/eDOeQsXwp/m
kV/8BO0FR9dT1bF7O8jqKrb3vVJM6nxvnRqo1JuE2LfezHaGFnZlYztE4zuiG+lqcJWMcMW1kKcZ
Yo+Y3qlkb9/mRlv4ehEDY5SBDhvW4HyBgfz8yIrcgsLCcsvcIqzB0ryCvIIqOGZxXnGjpbgwP7+g
hHv+F8dBhYVN69dh/d1++50PLFx4J9k1D29gdudC9N/t96GCf3/nkz9S9+LS5VruVR1npOM0NNNx
lwbB9+N2BWzgdshXcyPZYQOtw2jB2aqqE2zYZuvAfQBiYCdTYDS+/whRIGUg9gfbWDyixsQrc5cj
Bs4tQhxcmVduMRXMha8pvzgfHbeoyICDDYyDjRvq16At9NCmb/fdd9/tty9EZsM/Hnjg9jvBcmgv
x3l3wh8fADNDN0L34qrjNKdqj+TyuVAK4V/lhSA2/MNkKsBF8RWxL0ot18A3jbGxCY9NWxpLnkDa
K1yt0lHUH7lfuIPsWrQNeuGuHUSBg0SBdqTB++fb7IoG7XxMvCK3rKLCBApE30t5LlixuMBiKc/f
kF8ORy+cm4qDG5rWPf3YT36ABIj2vwSTgQ6JARfeB6K8D+2EOW/enep+jus31Co6k5VatPuzKTcj
J6MO/SD/qjetzQDtZVTzzyfkdwQku1LSXQEbVe09AZ+e1dxUMKOUrIikxGdPFMajo0h/NrJnDDDw
10yBwMDj08jlTRlI5kfahJh4JbqEK0CBiAzluXAEZMC5BSVIiKBA+jRsAw6aG9AmmE/hKxhMiAz4
wAN4+zy4Xhc+gA2Id7blDIh3k+JYp/CO6c+Uk5Vpyig3ZRbQH/WZoLyqDLBdRhX8LQuzj98RtUHP
PwvVX0WepTjDUpWRUQryy8rKnJWTWbAmKytrmaI/pEB8nwjaLwEY2N2FGRhHCjyBGeiwdYAbw3w7
5gtSDq7IXYa+D8RAq8WUX2pZm1/atDl/bvHcPDh+0Vwz/xzEJj0HQYGIgXeSbRvpJYwMeueTRIZo
d9H77kOXMNqTEDOw1pQ0l2aUgAHr67KQ8uAH+le9qRrtIj2j2mTOKBJiD/556Tr6Yf5l5lqyCjNL
QXmZOS0zSuZm5mdZCsrpOiGwAb7P2k7uFcYM9BMFDjEGQqIMxPMjwsggYiD6LuaizSab4dLNzQXl
leUjDJZbLEiBhv4g1iHZyvtJZDi4VMn+l/cRA5If0IUsfIB0IrdDJ7IGKVCdUxYz6W8zypABTaas
WeoPUOCM/Pz8GVX1WVn1St/bwPe9Av9I74t2SazIuMNSkGUBA1qaM4stGZbSjA2ZGVk/JbGElSgQ
668D7diBFLhDUSAw0I77YaJAnQa5eWKNP6jZc1/DQS423tC0fj3uhX/w5A8WGvqAGItPkj2B6zew
+Q95WQYXWkZ+RkldRnFGSQP6YcooNpuqM4B9GTWFGTz7hOe00me1ir1vY8YsS2NeVlZGFtAps7gl
w1qasayiMWsW3TcV9Qa4Dyb7JYACvb7uEFMgMNChMJBo0E7Xa9n4mLhFmScW7yFpUvfY4p+Awz8Z
u2nDhnrdNqJP8hEJ/2v0cIMNqm9Xp/Hz2CsosDgjM6se/SD/qgcGgt+XsRZto6g8o1rn+wn8Q/dS
Qu+RkZGJbFcKZ4UU2FyaUZCRlVGq6A8p0IHuE7E73J1EgUGOgXasQaRApR9WvUHZehnN/cSaJ2Ir
T8ExMw02ocdBPEUeaPATsvMlyiwGfuxpblPMp59CO4oqXl2t5pX5enXquJY6SiNklcFK3yv1/oz8
P4vCP8pAJ2OgG3phxsAhokAHYaCdaZDOLunGBtX1MkJUbFHtKOVgUxMeTHj6aTaaQMcUNqHhGfo/
j2GLoodrrNuwYYMpeao3CTO9gt/XoFrOLHp/Kv8sKv8s/Ogg9gDRObLzVRK539rhcAACOzkFDhMF
oiscK7DDhqM/bUwsWS/DcZDtL9NowMEGoCBEc+vXrQd7rX8a/UTPxfnFpqb1TZuaNuHn46x7eh1Y
GKy3vrZxw4Y6OqesKw1qofO89foxGj37tL6fWWkv0Z/M/1P5B8VG9IcU6MYM9IeRAg9gBjocuIfB
DOQ1qI2J0+AgeRpik5aDWIP4uULo0UzQp9TXN7H0C/YPtMvounX164n+6tMq9eqe0Oqch8o+ie/H
8U+YGyFnQ86spYU9v4YlmxXzz+HsQAzs7GYKTGgYSMdlRAqyqNiQg9qngGk52Eg5SJ8I1sT+RV83
gEU3NMLvGzeQvMHUoMSz9WxORfM7KfX07KtX2dck5x+mH+Nfi4Z/Vnzm2AZEf/g+OWCg188UKGVg
+hwUSMiew9TI+mKJT8ie0MnNm6jrGPCj1kxTzJR7DWrMW2/WJX5sUOk50uYfsgH2ASE5kQK93T6k
wD5QIGKgk/ARDNiBNNhml8TEdL3MFDjYJGNhvXYsjx+3Fks991qv+X8N82TsU/veeosB//C90GBF
Y/4p+sMMROsDMQPdfsTAR4kCj2MGOjADiT9ot6sxMTdPrF83qN9rkO59Tp7FJPEJ1fhYnTepr2fj
1kKpV3SpvrLfK8xT4t2Gepnfx7GP8/1Q+3j+0TsCm435hzxiEB8o0OnQMnB4DCnQSRSIImLUD0s4
2JaMg5KnIYo6VFjYwBNKO3ciyw2aV7MR9zTsU+MOeeyr8M/Q/xP0B360kzHQ/WtgYAAxMKYo0EEU
SINixsCUHGxJwkEUaaZgoTJeyHhIx68ZF+tFzbH/b2DsJLpj3GvQ+nxa/TUS308Yfdbxr1nGP+SR
YP6h7O7sBAViBsYVBWIvGwxIxqZvhoNsz9XmRs7HSsJCYf5Yx8M0cr2u1Kt+Hx/36mJfM9Ge6v2l
5B+yg52sD0T3iAADuwOIgbF+lYEOhYGcBg04aJVxMB2fUD9Ow/OQMVHlorxodCfx+bRxL+l7ldhX
0B99XoOWfy1Mf4iBaIQK8w8psBMx8K80CqQMJP4go6CUg9ZkHEwSG2tZKIwXqjxMV4sa5inc4/w+
CftU+gFpcHu19JPzjygQ6w/fKwy9cGBH+FGBgZCQArUaTIeDLfrIWGQh74WZDVIDP5ecVm6Q6U7m
9xn7fgr9kvh/OCKDK5FYz+kEBWIGhogCh7ACHU6VgZSDHWS9jDg2qOWgbr6Y7jOj8wnV+JjqsIFw
iunGQIfGRdSeyj0u5tXFHWrsYSH6Y95fSv4RBRILOrxIgTwDIZRzOhgD9Rq0W9P3BzUcZPugs3FC
uV8o9ss8F1MXsyH31Dk3VX/MVxX018LPv0n8PzxCj3pWoj9g4K9BgX5fKMwpsB2y3akw0MFiYu0c
ieIPyscHldg4XRbSOFnlYWO9eUqZ416DyL4mY/01qdGvNbX/x3IH0Z8bKbATFAgM/BFS4LCiQIdG
gelz0Dg2VscJG3kNJmGhTJdmY9YlYR/2/JRxv0Yt/Zj+yMqY5PxDVqD6wwz0IgVqGeigCiQcXPzQ
vd8lSXroMYe3EzNwRwQxMKEy0EkUiMcGn31g8YUv/uf//B/fJSH9z//5xYVFDzzn5Rg4yBToIAyk
4zIPPA/W+5d/+efvkpD+5V/Ahs8/0IkYGAQF8gx0EgaScZnFi8B8//zFF1/89+8Sl8Ag/wwmXLQY
MTDAeuERUKCbeDjz57eTmOSBd//HvyDj/dM//bfvkpL+6Z+QEf/lf7z7AOmFsQKhEzkBlzDpoefP
J/6g495rYL9/+vzz//pdEtLnn/8TWPDqvZ1ev8rAkeNIgW6iQDrmde+//DPY77/+1yuffZe4dAVM
+E///Z//5d5uxkC0/SJioBN7OISBKN0LAvwcmW/sgQvwwVfuxZ+/9/nPXpkzZzH+5xxItNq9D30C
P+e89tln8/Eb5pz57LPFiz77bHzOe++htz30DZ3eWNlF+PlyKf6f0pc+e7m4eA3+Z3FxcQl9z0vl
73/2WUnXZxuK4ffPoXehvxa/9Nln/1ixnX76pVL65qGyEfQr9IaT+H0VYMLPQYL3ekGBmIH9SIGU
gW6kQBIT2+/9Z2TAzz7LnJ4xPfOzz7Kn4wqnZ8O/bps+Hcw5ffptt92Gf/nJbfCemfiPn8ErvOE2
+Aj6RPb0Txajt2V+M/bLnJExI+uzz+6Ygf9vxiz4V8aMGWAMvFs8/uWGDPhVxWcZOfDmioszCtG7
MuB3GQWfFaFd5TfiT8+aoVaYiSqEj/8c15Lz2WfUgJ1+H1FggjLQhb1sykBQIFzBIMDs6Zs+eyXz
oGDAzy5kTifmIgm9Z9NtH6sGxPY+CFYGyy2evviburxyZzzz2ctZccGAn13MzMD/pAmZJvfnn2Vl
gDlmlc0YI3+acQf6AbbPKeANiCpcMiOPq5BcxXANIwbuIArsRwwcxwx0OVxIgViD2IDwHdx2ef+c
Oc9fzp5+GaXp2fhfc6bvv4wUmIl/Ce9hf7w8fSa8Yc6c2+BXt2W+O/2hy1iB2Ze/iZSVcbm3uPjZ
y3fMwP87Yxb+V/GM6GWknSz8y5+CyoouXy6c8eKMnMxZGfhd8OOOy5d7Z5Tid2C5zWAVXr4MH7xj
Bly8v7s8I6u4+KdgQWxAzMAQUuCBxFHSCztZL+xUFIgN+NBt2Cq8AWdP/9vL02+bOTNbbkC4xl9D
b0JvXTw9c+bMOd+UAcszZuRoDHjPjFEwYFZWHnnTP5bmwFtOzcjKKJmRmcUZcHRGCTVgcXGW1oBg
01H8NcxiBhQZiHphJ+6H5y9wONuRBsGA/w0MOGf6nMv7tQY8jwQ2XZHVnOn3Xn5g+vDljEww13z0
hsXTZ1++fB5MjAy4+PI3lIrBBNEMjQF/m8FkhlNuzuUXoZ2XAZZnZ8wo4gx4OSPj4mX66VkzlAqL
QZhqhZfRNfxf/xtRoD8YjGIGDmMFup2MgViD1ICfzZw+fXrma2AVSPcSA8LFuwkMiBIxDnpPNjIk
vPUytvXM6QdBmdOfRwZE6ZuxYA50A5m/gvOFVEoMCFfsejh1lJagt5SitzwH4gLjZcw4xxtwHXQ4
oDPOgLjCnMtSA3oxAyOIgYdAge9gBkIGBrqQBduZAT+7/F3ikqpAuISDoT2PLgYFHqUKRBpkCnR+
Z8DkBoRQGPfCP0K98BhSoJMocAHxB79TYCoFegKgwCiEcolBrECX2+kCDWIFOjkGfmdAAwWqDBwa
+luiQCdRIPYHvzNgGgwMgwIxA0ewArEGQYHO7xiYJgOxI53oH8IM7MS9CFEgiou/M2AqBb7u30kU
SBjoRnexIwYSf/A7BabVC4MCD6AVvicoAxUFur9TYAoD+kGBmIH9oMARrECkQeeC+YiEkL4zYIpL
GDEwTBg4jBTYCddvJ1Kg838BBV7c8q0b0McUGMcKHAcFupAGF2AGugUF/u7bSa9lG6fCf/Nvvvet
NIpnYCgY3gMKTFAFOjsJA4k/6Pi2DXhvdrL0vX+D0n/6Fg3IM3D0b7ECcUIKRBR0fauX8Lv3Yvsl
GwhDJvze93787THQBwrcDZEIKPAoUqDHje6BpQx0fqsM3LUIm+9iireVIxGW//i331ovvIMocPAQ
MBDcmE4kQNeCBcQf/NZ64Q8WLULWu7fr3ZSdyH/6c2TC75X/+bejwAAoMMoUeGoauvcGNEgYCPnb
MeDzRHyLFr2bVi/8p+Xf+4ZlqCqwmyrwwOChUexIUwYuIP6g+9sw4N4uLL5Fm9L/yG9/TK7kv3j/
m1ag3x/aCQpczBQIDHSBBucvIP7gt8HAxUR856f4sT8nMvxWGBhDDBwa/dtxysBOpEDsD37zCkTX
7ux7F93MR/9/38Mm/PNvVoGvMwUeowr0IAouWED8wW+Ygc8T9+6Vm45EiGP4vW+WgZEwKDABChwj
CuxkDETpmzQgcZrv/WqhHO6Sv3YZqgYEBYaZAo+DAr1urMH5C4g/+M0pcJg4za/cgqq+R9yab0iB
EMkhBh44BAp8B0I5fAWDAok/+E0pkPott6q6PyZezelvYDCBKPBHVIET09C9N6BBuISxP/iNKPBd
4jQv6vrgllX5n/6CqPBPv24D7vCFgpHdiIGKArEGv0EGbmJO8/kpfzTZcNafM+f69DfBQF6BHqRB
pEAXiou/bgPuep44zTfFvuTjgb8jzvX3/uL018vAUCTcCwocogr0ujtBg4SBnV+7Asm1u+jC1/T1
/Cciw//ytSrwN0SBgyMKAyGDAklv8rUacA52mr/WZVuniXP9x18bA/2h0J7dvAI9OCMFdn69DFxM
nOb9X7t7+XU416oCd4ACezADR0axAju9lIHYH/zaBlRnT9VpnjoD1fQ3xLn+469FgeFQZHecKRBC
OS/uhxcsIFfw16PAXffOuSXim8Kk0i12rkUG9sQQA0dHj4/zDCQxyddgwE2LkPm+meW+2hiv/MfH
b60Bg2hGRFQg1iAokMQkt9qAf8uc5o+/aQNe/hvqXP/xLWdgFBR4eHBk9MQ4ZWAnUaD3litwMRbf
1+i3pPJqym+RDGUKPAYKBAN6sQYXLCD+4C1V4GuLidO861YZ5CYm1plz/fYtUyD40UiBiUOjoyfe
wQrsZAxE+RYakERst9Lru6mVCX9DnOvTt8aAIV6Bx4GBXi/WIGYgyrfKgB8j6825d9Pl34P0D8S5
/vGtMCBaHBjBDEQKBAZ2e7AGwZG+lQpcRJzmdy//vqRy4hn+w61SIFzCQ+BIn5rACvQiBUJf7PHe
EgZ+TKy36PLvVTpJTPjjr8rAYKgnEu0FBQ4RBnZ7sAaRAjtviQKfJ07z1yK+r7g6i/Qn3/vqCuzB
CjzGKRAMSPzBr8pA4rfc+zWp6Csvb8MxXnn533wFBoZCPXuwAmkv7IPrFzQInQj2B7+SAqnTvPi1
C5d/X9P/9Rd4dVL5j7+CAn9DGHgMGDghKtDr/SoKJOKbvWjx5d/r9DfUuZ6aDLleOAwKjKsM9Hl9
oMBuwkDIN2nAC8xpPnj59z/9MfYMv/cX/9fNKHAHKDBKFHj8hKBAEpPcpAGR0zznaxffLVvie5wE
KH8zdQMGQ+GeKK9APyjQ58UM7AT73RQD3yVO8/Nfu3Ru5Rpp4lyX34QCI9GeflAgIBAz0Kcq0HtT
CqRO88eX/1dLPyae4ckpK5Bj4GnEQJRBgSQmmaIB3/29dJrTjvGICcunosBgOBKLggIP4xF9UGA3
ZEWB3qkpcDFxmj++/L9u+jFxrv8+bQOKDDyNGOj1IwV6uz0+z5QUuBhfvA98g2f7tdwncpoMu/5N
ugyMgAE5BXb7QIE+UGD31BRIV4Rveu3y/+oGvHycOde/m5oCx6gC/YSB8BPFxWkZ8AIJOeb8vjvN
U/Rqvlf+n1Ia8DfBiMLAEydIL+zDCkyfgR930fUFf3v5X08izvW/+Yu/SUeBMVDgEChwnCoQMXAh
tmNaCsRzbIs2Xf5Xlk4TGf55KgXu6YlFB0CBo4SBPrBeN1Ig8ge7UytwP3Gad30r5/h132xIVPi9
FAr8P4GBixcPHQMFTpylCvSDAjELUxiQLMqd/W2J5Ou/W/OPiWf4N4YGjISQAvuxAk8QBSINYgX6
UjBwL3GaF1/+152kS2tUBf4GFNiLFIh2TEAK7GYKxP6gsQEX3zv721hf8K10KMS5Pi1XYFRhICjw
NFKgDzSIFIj8QQMDUr9l0eX/l6T/ovVqeAbGor39oMCRt45rGYiyzIB0Rfjzu77t8/rm7lg//Rfi
3XiCAvtUBRIGQl64APXFkHUGZLdR/j74Ld/kLf+nmXP956ICI+FYjCkQMxCuX+AgVaCOge91PZDO
bZT/OtOfqs61TIFjmIF+osAFC/zdAEOdAr/CivB/DYneFPrHvAL39EU1CvRpGPhPzIBkQf29w5f/
35yoc822AO1hChzCKzuQAv2EgX7cH/s4A5JFued+j9I7676No2Kvhhkw0hOJxeJEgSeQAoOkF1mw
0McU+MU/0W3M0WjVR79XaeLn39aRyTbIXygKXIwZOH6aKBA0uHAhYaGP7GT+3d7v+kQ24v4NMDAW
BwMOjTIFBpkCsQbvvUq3gv8uaXfTBwNeJQrsxQYcO8kYCAkUSPrjB9797mEExg8jePehSA9SYD+n
QD/WIFEgaPDpRd89DsP4cRiLNoECY33RQTDg2FvAQHBjgkyBPqxB/wOb6ANZvnsiC/c8FvJAlk0P
9UR6ohoG+rEGmQJ9/l/cu2jXJ989Ekj/SKBLuxbd+8pveiKgQMzAsbGT7yAFBiBTBlKf8CffPRZN
/li0p0I7e3pAgX28AkN+rMEFYEAf9Qm9fuoT0vkSOlbd7SHFS9Yw0PWEXrq22kvvM2EF3bXjIfcg
uzrpfgxCcbrpPiF0H+GbKzizupS60fHIcV20DULblPZ20jNAZ9MJZ+XphrMjZ+mjZ46zP4RyMOQP
gx/dCwokDDz5zlnKwKCqQD9loQ/FxlCHj44TeumciZo8dD0XWluN11fje51YofvRqEVILq44heJK
o6jvd2kKl8Tj46y0T2lzJz0LUmjqpmfrw7NFYIXuYBCsFwqhdTERVYEnqAKxBsGAtD9m2StmuoYG
r1/A66qx7Wh267OH5k56HzLRA80yDd5UVrWH6uQytRlrhaA7Xn+dVH/4nLqp9nyq9lQFIhsGkQL3
xvrjRIGn3iG9cBAoyClQYSHVYTe1HP5mBA3Se0yoLcka604Pp0E+p0guXXFpXpPqTZs43VFLdrLW
UYvRrEvd+IrzqfrzoWdphogGwyoDybw6UWCIKNAXRBz0G3OQ6hBzkLGQ3mfi1utQx0ORiUZcTOfV
peEdeeWZl4x7bo58lH0q4QX2kYz2GyMWDO7pAQb29WMGvkUYCGQMBhADg6L+qAZ9PjpOKLBQw0Et
D+k+DMY8lHLRzenKSG+uVJpLyr1OhXudevIx9qGz7Cbao/oDBYaw/qgC41iBw3hO6T2qwBBhYEoO
qiz0echaGtonG7KQ56HKxU7GRZeWjcor1Rj/KvzdJXxe0bgnOfd49nkI+1BRzkqvP2QFqr8IWpXQ
AwqMEwWewgqE5CcKDPoNOIjGCTkW+ryS5OF5iL9rNUt4aKjBm0ha3gnaU8nnScU+L08/cvWR7A+x
BAqMAgMPEAaOT0AnEgqoCgwxDRr6hMZ+oc43NPAPSRGZyJfONIrmMwpj9cfRcU/r9en8Ph/PPi+1
AGgP9BcKYwXGQYFHOAWGAuDlYAUGqE9owEJChW6mwW65X+jl+mTKQ8E/5PTovoVF5J3e3/OI3JOw
z6thH9YfsQCnwChm4IEEKHAMKZBnIO2PaQ4kYaHfiIUpfMPkXNSWTs2rvqTBOz33VK8vOfsI/3AO
Yv2hTBg4ICoQchDcGNQXE58wkIyF3hR+Ie8bcv6hxkeUcFHGyU4jvkkzqdcj+nudQmu8Rn5ft+L3
+Tj2Ef2pCoyE0bqOeBwpcHTsxEmkwDBcv8BBqkCeg0SDyeJjLQ85FjIe1pSXlpabUjJRZSPzG2Wv
XinnDOMM8di0bdqIV8I+r8I+YgHAGtEfXhcDDBQUGMI9dGDhQsTCIPYJU7Cwm+lQjJGlPFxSvtZi
WVu+TGCRjom8JrWvPN+UV9nnEWuhqMdZWl5l2QzHlnJP7XVVv8+nZZ+PnT5oD+kvFN4FFuwFBg5S
BZ4FBmL7qQzkOYh8wmC6LKRrrJU4GWVT+QtWlMs3SGMVWeySzqs3Fe9QUY+tcM9LuZeUfd0q+7AG
kRWo/vB8CFPgMChwAisQaxAUiPpjktNhoeIX+vTjNIoOy9dZcVpXLnKRMYpxkeejh9eYRHMejX+n
1EN0p+TyNcqxk5OP+X3dPtVumhQOhYkNw9FYbG+8P8EpEBgYgLJwYQCzUNGg4BNCCfgUMkj9Qqlv
WNb8ApzCC9aNZZ0aXywNPU4hy+rmjk2iXVnE65P7fVR7VH/oLn+sP6rAOFXgCapAPNKFFUh9QhKb
GHBQ5hca+oZlTUQFTWVaH9HrEX00j9JXU5bheJr5kMrvlHhWVri+FkrZRu7YAvcEr4/5fd0y9vnx
VYj22kHqg7JnXzTW+wZR4FtMgTgjBQZCfjEHZfGxIQslPCyvISexppzZrZPzE2+FDrUxhurvMXzA
sbXcM/D6RPb5sPZwDlH9kVUJoMD9oMCRt9BoFmEgJKpA7BOqHJTGxwIL/QILtb7hhnJyEuUbpDGz
zl/06vWoak716/T+naA9o2N3i6N9XuL1+XnyaehH9Bf0Y/2FI5GePftifaoCTyEFoggvghiI+uIg
z0EJC33JYmS/ZswQlaXlNRZLVfkyrzJu083boNOAX1MprB4PF+Ni5i2BYzfBsUX9+eX6I2fUHVR8
P6I/agGqP1BgFDNw/xBTILgxYVWBlIdBxkLBJwwk8QvFOJn3D60VZWUVVoOxG8l4IjeuqIwv8v+v
6NdrWJREji3hnhrxdgva07EP6w+sANoL44IUGAcFHuEViDQIDAyi/pjmJCxMFSNrfUO+b9b5ibwW
Zdmtee3UcE4T36oxLvX3vGlxT+P3BXwqv4LEAkyB4SiaVY8nDogKDBMFkhSUsVDiE2r8QjFOVscN
DeNlrR69grZSvYqfM0jden/Pq0YcfpF+ukSuPmyBAKiP5D37+oCBA0iBY1SBPdhDBAUiHRKfUMPC
oNQvFFiYxDf063SozKcIXNQWr6RI3udRY1vez5MxzyDi0Ph9qv5CTH9IgWHQH1zDe6N90f1UgWhO
6T1wYyJYgwsXhkOKBkOKT5g6Ppby0CflYRpa9CZhm0FMK9edwjwJ94TRFknfS840gLSHzh6sgBXY
g+aEMQMHCAPHQYHnptFxBmAgZmEwbMBCngvELwyoV0B3Mh7qmSjjosrH1KVbyzqdn5eCe5qIN6Dx
+4Kq9kgO94TJNRyNxmP744MJUCCZ1UQKxBpEClQ0mISFQTkLU/CQ+Yjd6evwJpMB97o1sxxS5al+
H77qAvjMsQ0oAXtAgX1IgQcxA9GUyLlpJMqLLHwwFMEajPAsDCRjoWS8MIV/KItXxOJN81WnOwPm
+Yx6XS/f7+r8PlV7xAKhKPAvitbF7IvHDryBGThKGRiJhMOgwYULI7Q/DvMcRD5hUImPU/mF4rqa
bnm8LOMir0vtq9fg9zzrVOYZcM+rGWX26ftcxe/zE+7RQhTYg/WnKBBdwmNvncQMpB4O9MKUhhCX
JGNh0vHCFDwU/UQ5G28+G/LOyOMj5PMnYV8AeySBEKIfzr37+vsOvMEYeIb0wjgDA8NMg3oOUhb6
eb9QOl7I8zDoLtm4peWnP31ivcXTLY4filz0UW6l0qKo127u8xreeX07XOzYW7xp+Hx+fGWpfl8w
GOTPPdTDEigwThl4/K2ThIFhosAHCQtDjINoJlTwCZOxUBYnB/8yN2cWJPiRe3f5Om8SJsqKz+A1
eWGrqbhjF8CxNdwLquRLxj5y9qg3wOqL9RAFJkCBR5ECx7ECaZSHGRgWOKiyMKlfaKDD0HO5WZBy
aMot3cDxiOqEW+vAF2+Son2vUg/Pu6Du2AbsY2cR0Ph9iv7omhgqP6LA/YmBg3AJH4dAhCowTBRI
aMjmnxQOkjkTHQdlviEXJwdbZqEzmKWmu5Z4/WnkKejMKPslxzYY6dPFHCr7CP+IFbD+UCYMPEIU
eIIqEHIk8uBCwkKiQR0LDfxCwzg5tAadA278HSzllq4LBZmfiOf2ugX9TDWrnyV1MT8vKDl2Hhw7
pOdegHBP5/cp+qOJ6A9ydF+8f38icQgUeALPKZ2bhjwcyAsfDPfQkX/aF2tYqPcLteOFXJwcXJND
zuEOLuXl3X1PqTe0I10dyl7TyPJj3wXH9kVCisenkE/q9/kp+5gVqP5iPXHMwCMqA+ESxj42MLCH
6C+chIWqX6iOF8ri5NCSWegU+DPIhZR/z125+UWlS0JKvKLEpl6x+FK8Cp/zCfFt8mMvC3EjfQGm
PZ3fp6wHpFboAduhOfXo3riqQDwYAwoMR5kCwz0aDlIdUham4ReSHHoiJ0c4h1yS8gqLcmfdkVcS
DKWvp6lk3PejY+cYHrs0FDEmn+r3MfYFw2RNAtVfHyhwACnwIChwjPbCPdjLBgYiHSocDIflLBT8
QnEeOcj65FDFLOEcclnKyy8pvmPWHSU9Qb9Pnn1CPC0Wv+RVl4NJj30HHDsUULXnZ9wL8twLhoSE
bIDoBxaMxvai8fzE4BCvQBLlEQayQllo6BcazJ1gLcI1xJ+Dcga5eXl5xWX5d9xxzxLoS7y6+NlH
x0hY0Y6deLm/+QxK0ODYkO4ix36iJ6Tz+gI6v49qL8zWxID2kP5EBY6fJAyM4pGuBx8kLIxQHSZl
YYjTIB8noxKqyMm5QzkH/hQgFVaU5t6RXxYK+WTjiVPO2jpSH7ugDK7hQEAlH+FeMMidGac9rD+w
AtIflGisFxh4gFfgB9NIjBclDOQ4KLBQ7xca+YZIf3m5OcLlw04BuuGyiqLcvB92ya5huR59Us11
y69fcmxkwFyt+aAbxsde8mpI0moj9rE1MVh9fWhOeN9AnCrwOCjwNO6FccIMZJmx0MgvlMXJhIXh
JXAFlWrwo6S78otLywryKtaHjMYU/VPSnMb3rMDHniU99l342HfDsSMyj8+AfXRNTDgWxTnW1xvv
H1AVeAYpEEV4WIGIhWFcdCwU/MJQSJw74XkYKgcGlZXqv384A3QO+YXF5aV3FT8bDGnjZz6OTudV
+BwuaR07v/gXoR6efEHV5+P8PkV/1AKgvT5ckAIPJlQFnoNOJIq97AcfJCzs6RFYqPiFIYWFYZGF
fJwcWZIzK6dgSWlentpv0O8fpfz8/LvvKfvDoruW9IQk+tOPK8qL31B/cOwSeuxczbHh6HDs8qL8
JfvCgsenYZ96lkh76MzRdQjai+ICCBxIgAKPIgVOUAViDYIC4SfxCRkLwzIWasYL+fgkVAb2yyld
Unr3XXmc9cg55JN0V3lFaUF5JKKMaavzKxot6nKA+3tAHc8j9SjHzr8rT1TfXfn42HezY/f0aOPd
gEo+DftYRurDOb4v0X/wjaFDyIDjJyGSQ70wztALk8Q0GBH8wlDYmIWMhxHHHSiAWvJE6T335InW
IwYsKMjPy6tYUnZP2dZQyH9LU8gGx865Y8ljpffcnScqP58euwCO/UT5PWXbIz1J2KecJ7nyaO6L
0dwbHwAFHkEKHKcK7CMxysIHCQvD1C/UaVDnFxIWcjzscReBAUuWPFtaXJTP0ecuqoCCgrsLcu9Y
8mJFSemSaIiLSdUxxbRLgM3g0hKRHDtPd+zH8LH3hXiPT88+9WyV3gArMB7Dc8LAwKFDo8DAk9CJ
IAYiDwczkIx4aTkYMYqRdb5hxF8CJ7FkSVdJSck9qvjIpVtw993w312zctfsrygrBndWGE8MTFFw
AWH1CpSQN/mx7+aOHesJ6b2+sOD3KfqjFsDq64MSRwo8SBQ4jhT422l0nAEuYdof61kYEnUoYSHW
YU+sIm9W7pKnukpKy4qVvg+fAVIASrk5+dsProGTeIWLSW9FjvTgY69J49iPwTUseHxivyuwj+gv
3IP0h3IMFNh/MHEMdyInT2EGRklCCiRZYSHNEUO/UMPDnr6Ke2bdtWT99pKyivJCtd+gJwApf9as
4r3DG8uKK16MhNg8c0CZbw5oit/gVRxPwXFtKEaPXVxKjk37DvHYvUefhWNv7YloQR7m2afmCJtP
x/pDCRSYAAUOUwW+jxgYRVEeUSDSYIxnId8f62Jk7Zhhz56NRXfcveRZUEH5ktIC1P67CH3QCdwD
GURScfjoS2UlpS9CXxgUYmjNXEvSV32JhDcU3VGwZON29dj5kmOPoWO/FI3iOy9x26V+H3fGxDMG
7SH9xWMHQIGHCANPnEIKhFAuFkWR3oMPEhYSDnIsNPALJXFyT88bxWDAX/yqpLSkvKzobkEA99xz
z9135eYWPntwbGt5SfGSWESNn4OCDtN7VT5H4tpQJA7H/uGzYMCSP4Rj38Ud+x6U8tGxD6Njlyzp
6+GVR84gIva7ag+ALUDlB//t5xR4Ghj40TTs3/T0gQL7eti4q5SFYW2fzMfJ6PuMRuKleXdXPPta
cVlRUXHR3QX5yingkwA/Ir9k78Hhl8tKiiuYN+bXjumEDHUp/l3MPaG+0lw4dpd67ALZsbeXlZRU
xKIS8vWI7FMyvhJjcZL79scHBw4BA0UFogwMjDIKKhoUWKiLkXVxck/f+oK7Kza+XlReko+oU6AK
AAvwrrvuWTd2YPg5dBKt4UgwqI4nBtQ5Z358UZr597G4NhCJ/hwd+zV67Lt0x86/Z/3YweEXy0pL
KoAfWvKF1DOjuoso62GgEP1Bju9PgAKHkAJPggLfh16YRnmYgX0cB2NGfqHUN8Q8jMRfLM6vWLOr
uKTiHhyRotNgpwD2zM8rnRjed3A9GLAMHBnZPJ+RHlPm0L7nivIrnkp67L/df3ATGLAMHBm99iJi
v8u0hwsosC8e6wcLHgAFDjEFTmAF0igPGBiNUp+QaVHjF0YiKXzDnp7tJXdVLNldcXdF2SwyrZhL
ZYjOJu+Ou4aPH31teEkpOGtroj0BbiaCjiuG2MwsfdUW9p6Q9rOBSGR7CUQ5u5IcexyO/Rg69rp9
USXa1ft8EUF7qER7qP4AgcDAg4eoAs+eef8cZWCUMLBP5GBKFmp42BPrK7u7onzPkqISOIssMjmR
m4fjeIjucvL3vzO2r+sgRANAchBNIOS/ZRmihbL8ivJdxseeGNv/Gj12sEfn8enZhzI7f7BdP84H
4kdAgW8OgwLHFQXGkAWRAknmNRg1YqHcN+yJl91TUr5+fUleWUUFnpyFc8iDUygqAg3kj50dH+7a
/3wpOomKX/WI43H8XEvKIsmRvnSOXYaP3RVVRvqSsI8th4FM9QcI3J8YBAWOgAJPjZ89+3egwDj2
skGBmIWxHuoXylkY1viGGh3G9m0tyi+reK3snrvLK35YApfSHXkF9wCWykvuLlp35uy7w7u3IxGA
CdcHIprxxKmWoDCT4e+JOtix/7Cighz7bnLse/Cxj+7efogeG9xjkXy8z8e4F2brYaDEkPoGoCT2
gwIPvokYOI7uU/oAHGkc54EC+6j+OBb2pPALtTyMxgaK80rLnttYigbQl6wpuzsv/x6IDdavWbL1
3LlzZ47u3bp3O1C8tGzj1r4eYX5FMueX9FX4HCo9Pf3FeSXcsQvosZ+CY38gHjseU0b61LNAZ8Vz
jxWswDj0IPF+UOABUODQ0AgY8NTJs2eIAnFGCoxSn1BgodYvNIqTUY719JflF5VV7CotnnVXWfmS
dc+9sr3rtf3D4xPnzn3w/tnh3Vuf319RDOHqc139+yJ0PJGtvQmE1Hnn5Jl/vzJH0xOJ42O/jo5d
qh775Jlz53577uzw3q0vvgHHLit7PjAQ7+nRx7tK38uxD49UQab6G0AKTIACFQZiBWINggJjfVGO
g1GegxwLe4TxQpGHoWj850V3l5Y98UpJcW5ecVnFY794bf/R8XfPovTO/q7nnt2/pri4rGzjy4m+
nh7tmKKBFkMyzUlG8nr61hUVlJY+sZUe+wmDY28/2B+NSeJdGftojgL9kP7i/aDAIwcPHRslCiQM
JFHegw8RFkbZ6H9fCr9QHyejkdv4hpK77yktfX59SVFB7j0lZUvWb31t/8GxsbfGDr6+df2S17YW
F5X+4WuBRDwSDYrjiTdZgspsRmTfM5pjr4NjHx4bG3/rMBz7CXzscjh2f08fr7xk7KPrEWJEf3FV
gWOIgadBgeBIx5GXTRTIRv7BigILZX6hlIexaKTknruLS0s3rkO9HzqLNc9u33Vw+OCul599aknX
s8X3FFf8oisR5/Wn12HqIklQJRy7CI69Rnvs7eqxX0X649pM9SdjHzvzKNqnA+lvAM0JJwYPDQ1h
BZ5SFIg0CAokNOwzYGGUZ6HcN0Qjt32l0HbA3IvPF9xTAE5DxRPrX3lt/+5XoB9Z0vVc0d1FFVt/
leiPxGj8HOFG5eQ5lPIdNK6NxJRjPyccezt37K7EANOfEfciqvZidD1CHygQ9Ac5sX8IFDiKFIgW
+L4PCoxjDwcUGEdjXlFFhTG+V05bhdH+J4qLigqLwVvtqigqgpgNOsT1zz33xA+XPNdVcfddRRUv
vgb8i2pn+fSjiylTWDuW3NO3JNWxdx7sj/WJ8UZEWYFvoD6iQFBfP1bg4JGhoWNMgec+AAVi+2EF
xuLpqTBJr9y39wicRFFRcXFxyfqXK4pLy8rKK5YseWLdc9vXFN+VB+fQBQyKcau/2CxLRLlTSnkN
al65v6PxcO04ciw6KDn2E0+sf66LHPt50F+0L6yJN1KpD1khPhCXKvDvkAHjWIMPPYjsSHrkPhqd
GPfKmqR+m7G+RFlpMU0lP3zl+eeefe75V7q6tlYU5efdVVKxdRfwLyqMg4QNtZjsVf2cknuib5SW
JDt2NAH6kyiP1x/rd5n2SO6PD4D+BtCqhCNHDg29iRQ4gUf0P5rWT8YZHnyoL0412KcUpUem0UnS
Xpn0zNGB59YvKSMnAtcTXEYVFWWlaKYMOWnPvwYMimlHctRRxbSLmNn6gYHnfq4/dnEBPfbriv64
cRamP/WslDNVz74vnkDqQ+XAEBqPxgqETvj9336EGRgnCuyjPTLVoaRHjvVIRg0FHvbFEgePjTxb
saQczqOo8J577i7Iz78rLw86xbKK7dGBeDSmGdVmJazhYvLC1q2E1fGUUDR6IDE0vFFz7Lvy7ilF
x96n6k9trybioNzrUfVHrID4NzAACkwcBAYOEwVOEAaSUYb+Bx9io65RNXMsFDxDYfZE5SFmYl90
YP+Rg0d3bX0Wff30koLgo6xsyfPQCNIHGmhw6rlHKH09A/EjiaPhrU1w7BLNsVX9hUXqidzj2Kfk
ONYf5H5g4CAocBQUCIHI+3/3W8JASJiBONOksDAWTTtC6SEa7IsN9B8+dHQk/sQTS8rLaPrDJc9B
A/gYgB/Z1mjROIuaYxEty4RXaMi497El6rHL0bEHkP403NNGHCyx88VeCT6fAZzQfMiQRoHQN4OX
E3/wYcJCNPbK5qCSspDnodovY7bgOXz4tqC/er1rIwIRdIdPPZ+A67dPOorz1QqtJ6ysYgEdJgY0
x07sB/+FizXClHoK+2Ja9hHtkYK0R0oCFDg0OnIcFAgI/LuPQIH9RIEPERbGqV9IWRgVfEPtaI0x
DzFH0UqmoaOje9atWVKx5MXDibjqg+lHFLV6TFIiwrqVHu08Gm5rLzr20OgufOyX4Nh9fbpYo0fK
vShZCcgKPhPQ3gAuTIFjvAKxBkGB/X3UJ+yjLIwlZ6HB6LXCQ6TDPrTLz8GhvdEXE2/Eo5pRHN1o
zk3msH5cBbeWHnsvHHt/TKQearFIvj4Z+1hG6iM5cQwseHwUFIjcwHNEgf1EgST18VnwC4XRGo6H
8tm8HjqfGoPz6Af/vT+u+mAsDlC1c1NZ0B6ujx9XIaup4NhH4Nh9fTLmqTFHVOh3FfbRFTF9iQGa
Aa+gwFFegQnsYUMvTFjY15+EhXFDHUZF/7CH65djZF1TPNYji55vVeFiC87Pw8dF56D0tnyhbSfc
k7FPsQAwNdE/iEpi6MiboMATmIFEgQN4nOGhh/rjigbjTH+iX8j7hql5yHMRfYtC7Kwf1f5qRevf
cQVdRlGjSLcnFtX6fLEY1R/WHu4NiAITWgW+Bwr8eFoCe9gDcAmj8a4B7BUSHSp+IcdCPQ91o9cy
Jqp6FGdWbnmOSsZWWKQR1Xh7iscnaE9gH10REwftIRsODgwCA48NvY0UOIEjOaxAuILjDz/UH1c0
mIyFEt9QzkMJE7UzK7c29/RI/LxoGtTjfD6efX3KbHAf1h9ORIHHKQM/pApMMAUiDqbJQiMeauNl
JV7p0ehQjKGF1x5Oo7rXiIZzEX4suSes6L1HiHBptMFHurEe3sPlz4w7Y2IBxD+kv4EjB48deXP4
7dFxrEDMwIEEHml4+OEB2h9rWKjykFKBi5OlPJSNYsu4eMtLj8zPE6PcqOjtKX0u5V5UOUPaAzAL
JJR0aAjNyWEGnn7v7IcfMQUmQIEJZdSrn2dhX5znYdSAhz0qD/t0pFEYFDHIanwQZpxM9hoNc5+L
SHkXYX6BlHk6j0+nPboai1igH2kPlcSRg28OqQo8RxQIhBzof+ghwsL+uIaFAg+1cbJ+3FDDRIOs
8kmaIileDZKEd0mYR9XHcy/W16dor09ZjQCJ6W8QFPgmKPBtUOCZiffexwrsZwocUEa9cH+cjIV6
39AwXu7rWfRsrGfRptimRYsWh3W+mFyHqQvft+rqjD26aNErmHmvPPoK/IQWPL2oJ7ZoU3TR4r7o
4k089Qy5F2NXIFgCtIf1hxU4qlVgP4R4RIFo1J/6hclZmAYPuxQfMfteXPBz7h/Q99G3qLyyCCWq
OfxgZPo6uwcdPTt78WvZi2LZ2c/3Zd/LtVngno59xAD9caS9BNgP/OihY8dGR9+GUO7MWapAjoEJ
XoOcX9ivZ6F83FDVYle2wkRoMCr3ZvdA+0V/MR0+Rgw5J/av+HHStHaw3uLs+T33Zm+ir31g0MXZ
r8CbwJb3aqjH9BcT2UcyssFAAqsvMQQKHAUFntAyEPJDD+MR137ai6RgoSEPlXj53uxFjIuKAhct
gpeeZGz8KhkpfBHlnXJIOD58d4uyN2Xfm43+D34shj8I1ItJuNcnnvhggmSw4bE3j40eP0EU+HdY
gQN4pAtCOapFQYeqX5guD4keu+BsGBPhGwcF9qETvPcVWQyt8xvTLFw/C/7da9lY37huUCAq92aT
f3eB3RZlI+VlL4Jm3MtpT889zD6yEoGsRoCCtEeKVoFgQBLlPfQQZmF8gPqFeBZU9AuFODkFD7Ec
yHwKnEF0MWgDBGDkL2pLT4pXaQFGLGKjenDIRXBIWmLoyu1CDerLXvRKNmYgo15c7Hc17GMrEgYH
gX9QjhwZPvbmm2PH3z4hKBBFeg8/FE8IGkxoWCjwMMbxUOMfYj12YSBRIi5C0ouCTaO8r6jG0Hq/
cWqZ1bcrWxnRw51IX5SoHr8ugt91IQXG70UK1Hl85IyUM1S0RzKoj2ZVgWdAgdiAJIECB5TcT2dB
02KhhIeamLlP8L70/qIQS0/hlf88qrVL5udpPT12vWg9Ph33iP76cY8A2hvEZXD4zdE3x94+QRSI
DXgkgaI8UOBAQh3517GQ+oWqb5iEh9KYmY86VX9R5zPeRInGevR1ayMMibdHyMdxT8I+ZgFVgYdA
gaOEge+DAf9eVGCC6m+A8lBh4QBHhLiRf6hlYlQYQxR8xT6NDr96UesVj6eJcEVvT8I9kX391AJH
jkAPcmRoEBj4JgTCb58YVxWI++eBQXCkMQt1HBRYqPMN0+ChVod6n1EYW0wzG+hNGt2K3l5UpJ7g
8xHtqSthWGb6GwQGHhsdOfE2MeBvRQWSpJBwgGNhUt9Q5x/S8UO1bxa4qMbPcj5OPfcZ886YeVyk
q+ceYR89e7gawXJHSB4eBQWe4BU4hP3DxEOPEBb2J5KwUMZDnX+oZaLET5RoskfOyT4jvgmzF33S
+uN65kkiXZ57qv7UM6YKHBwiZQgUOHri7VNgwL8DBf4OFDgoKjDBRv8VHmpYmIKHxkxk88yKv6jj
o4yXMT3XtKXPkHdqlCHx9Pr02sPco+zD+qM9whGkviFUtAr83bQh7GEfAQUeUa9fNguqY6HIQ7Z2
XYiXtTGzhItp8zFpjidjnd7PU5jX3yf6e1ruDeh7gUF8DaMyNAq9yIkTJxf/BBT4nz/8B6zAQVGB
vA5Vv1CJk5PwUMpEwU+Uc5Hn41ReDViXhHl9+gZruBen3OvH2qMZ6w8nUYEfYQXiKA8UiEa8EgNH
eBZ+BR4a+olp8jG9YsA5eYQr8fb6jbmnnvlAAuvvGFzHx4ZH33wbDHgKFHgOFIgYeASPdD300GBC
qsGkvmF6PBT753hMLH23oIj+XTrMU5VnxD1Ff2CBoSFegcepAs9RBeKMGXgEjxmi0ddBxsIkvqHO
P4z3a31E1U8UfcWYPna5ySxqTss7CfPoCF88JfeIBvF8cAJpD/KbQ8eG3xp9e+wdqsCPqAJRfuSh
wYROg1oW6njYn5yHhkyU6LJPk2IGr3083ww4lyTC1ZOP594Axz3lCoQkKnDsxElQ4FmJAtmoF89C
HQ/jhjxUxw9p6TfmoroGLBUjUxXV/zTmHZnZkHp6htxj62GQFZD2UBkaBQWeAAVOqApEUR54iA8/
TD1qXAx1qLIwKQ9TcNGYj1MqEq1peSeNcFnpZ9qTck/VH69AECDyYk6CAt8HBf7DBU6ByogDvaoZ
CwcZC6UalOnQ2E/k/UUdH/WclOc+bSyrZZ2GeRpPTxfparmnsg+dPboSh95kWaZA5CEOPvIQHvHC
vYiUhQkNC1P4hzoNavWojiumYGRSviXlnMzTYyN8XKSLfD4J9/iEtHcMl5HRt0GBpwgD/zNW4KBW
gYyFpD/W+IYGsbKoQ9VHHOjTcpHzF4VxxZssfD2K3sVjDkg8vQG57uLM8xik2iMWGBwaBfXholUg
dCLYyx585BE84oVHXgkLB2lJ6Rsq/iHPxDS4mJyP6RdDzckiXM7bw+QjZyDjnprQbPCbQ6gcGxob
ffvt8ROnToECz4ECfydnoI6FCapB0TfsT8SNs4w6VJN9WjbKctzgVZ4HVP/OgHcDSdqqxP6Me1h/
g8r5D2H94Swq8CNgIO1dQIEkWuasJtVgah4KY4gDAn2ScPEWJQPe6b090eMbSBgmZAekvTeJFUdP
HB9/BxT4E+IGXkAGTIDdHnpkcEiqwSHaHxvyME0mclyMq2zql5c+g9ekha9/QHJ8KfUGVJ8Ps4+e
IY3ImAWY/kQFngMGXqAKPIIVOEQ1SH1D1S9MyUM9EzV+ot5flPFRxst+A67pOSfjnYZ5eo/PkHvq
epgjiWPHoAdB5c0x6INBgROCApHdHnlkcEiqQZ6FBjw01KCciwZ81LIy2WvSnIJ3qqdnwL1Btg5G
tYBWgSe1BsQMpFqkLMT2vGkesiLhospGkY/9HL/SfVU5p/HvhBkNHe+SKE9V4BGuFxk9NvomLm+O
vXXibVGB0D9DlIcNiFiYGErCQiMeSscP+411mKyk0tZAis8n4Z0Q5TJvj/l7Ou7x568qcAQUeCKp
Aofo6D/PwtQ8FJmo9xMFLgo+o8Z3nFLRck7j4yWJcAfkqmPcSzBLDhIrYP2NotF8UCDPwI+RAlEf
feyRRxS7GbNQxkMlXuZ9xP70mDh1fabkmzHzWIQrUk/w946IutMr8Bgo8G2wIDXgx3IFqiw8orCQ
8nAweaxsNIYoslHMcV1JlvulpT+Jf5eGpyf6fKoljwyy+WCkPZKwAsd5BZIojxgQ4uXBY9SXwSVx
0zyU+4lp63LA4HVKeuOZJ3h6PPUMuScq8M1RUsbeevskGPAsGPBDMOAFUOCbcgWqPBz8yjwUuWjE
R5GTsteBgbjk/f1p8G7AWHMC9wZV7mEF0R5hVE28Aj/86OOL0+jVvfgB+HkMj9lw128ieT6iyYMD
JHPzyzIu3hQb09Zev4x3HPPUFfd6f0+WUY9wDF/Db5LRVEDgqbM/eB4rEI3GvIk1+PycIeOk2pPj
YRr+YSp/UcbItF6T1pJIj3dMfUeEXgTbi52vMA6tKhB1Ig/sev/vzn34Dx//jilwaM6+N7EGR/G4
zdARzMKkvqHIwyGlLSoTk3LRiI83UzSc04/qKcwbECONI8n0p17H2Id5G368DQY8deLUqbH73mMK
PEattmkOHXU1ZOHN8jA1G/Vx9UAaGktWUhBPpZ7o7x3huMefPqfAsRMnTo6fuu+1s2ff++jDj3Ev
TPOmOftGlZHXN0WfejC5b6gdu1E9HsxF0Vc04qM2xzWv8jygZx3Pu0FOc2lTj63FGlSuY6y946Mn
4Oc4KPDonC50tzVR4Ciz4JvPfn/OA4+knR6G/BAuND+My8MPPYTL72si7Xv4oUf4jM4laXqUS4sf
um9OF9o3C67hjz+6MO2EGucNPb/YsIqHhJJ2fpiWh7jXhxQrQ3mYWhu9Psy/GhXufcrnH+bqfUQp
7NhTyupZ8jZ99Ac0L3508eKnuybeOUvvUwIFnkSjrMRLxB41LmmwUMND1jezEbQpcNGIlcle0+5j
tcxj7WMen+jvGZ32KFy/pJyAUOTU+KnTZ8/83d9BL/K7i9N+yylQm0mc/KboUw+m9g9lMYvGX1Ti
6EEy88r5j+m88p/j6tMdKU3mablHLXmMjeQD/Vgefwt64XGsQNSLfDrtt6eJh3gMRyo0J9GgUbws
jB/yfqIaO9+UFm8iDQoa1Fl2UIlyB7X+nrECUS+C7TgGvcg42jvwPXTD/38BA350IqkGed/wTaJD
1UM6MjUdauJozm8UfcfUZZDz6dQiP1ZS1Q0K/h4iE/KA0ZnSM6czSWoeQwo8c+rsGehFfvfpp9PO
/fajk8TDkbDwzVRa5JmYUJio8RMHOf6IbBz8KpxMyjkZ7xRP7whl+FBq/R3DVkAWxFZ8G67hU6dO
oB07zv7dub+//H9/ggz40bnR0aFUWcfDIwoPB9NlolyTtyKnyTl5vMH8vSMC9/gsKJBew2feu3jp
k//70rT3kQX//typ49TTFlioeNTp8JBnomYcUTcKK/BxKloclBbxStbxLsHx7ghvrVSJ6E/pRUB/
ZCzh1MTZ/3zx0j+i/P8HmpX05jYVdHcAAAAASUVORK5CYII=
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABACAMAAACnZz6fAAADAFBMVEVlYl1WVlZRUFBOS0lHSVBF
RkxBQ0pAQEM8PUI5O0FjNTlINDM5NjM1NzwzNDc1Mi0wMjguMDYwMSwuMCxDKy88Ki4uLzAtLjQs
LS4rLTIqLDIpLDIpKzEqLC0pKiwoLTIoKjAoKiwoKS8nKS8nKS4nKSs6JiswJiknKC0nJywmKC4m
KC0mJywmJiklJy0lJywlJyslJiwlJigkJiwkJiskJSskJiokJSokJSgjJisjJSsjJSojJSkfJSot
JCgnIyglIyUjJCojJCkjJCgjJCcjIygiJCoiJCkiJCgiIyoiIykiIygiIyciIyYiIiYhIykhIygh
IikhIighIychIichIiYhIiQgIycgIikgIiggIicgIiYeIyggIScgISYfIScfISYhISUgISUgISQf
ISUjICUgICQiHxsfICYfICUfICQfICMfHyIfHiMeICYeICUeICQeHyUeHyQeHyMeHyIeHiIeHiAd
ICYdHyUdHyQdHyMdHyIdHiUdHiMdHiIdHiAcICUcHiQcHiMcHiIYICYZHiMdHSEcHSMcHSIcHSEe
HR4fHRkcHR8cHB8bHSQbHSIbHSEbHCIbHCEbHR4bHCAbHB8bHB4aHSIaHCEaHCAaHB4bGyAaGyEa
GyAaGx8bGx4cGxobGx0aGx4aGx0aGh0aGhwbGRgZHSIZGyAZGx8XHCEVHCEZGiAZGh8ZGh4ZGh0Z
GhwYGh4VGh8ZGR0YGR4YGR0ZGRwZGRsYGRwYGRsXGR4XGR0TGR4YGBsZGBYXGB0XGBwXGBsWGBwW
Fx0WFxwYFxgWFxsWFxoWFhYVGBwVFxsVFxoTGB0VFhsVFhoVFhgTFhoVFRgSFRkUFBYUFBQTFBcS
ExYRExYSEhMPEhUQEBIPEBMOEBMPDxEODhANDhANDRAMDREMDRANDQ8MDQ8MDA8LDRALDBALDA8L
DA0JDA8LCw4KCw8KCw4KCw0LCg0KCg0KCgwJCw4JCg4JCg0ICg4JCQsICQ0ICQwICAoHCQ0HCAwH
BwcGBgcGBgUEBARO99woAAAH+klEQVR42m2Ve1wT2RXHRxYQVERARFi00UXNAiIQFBtQlijJNkET
A2gzbMIsPiBIGQiLdqgT1gFt8gE3cRaVtE0QxMqjCRtNkJpCEBEsu4CivATWLbJufGDxiSw+eie4
/aOf/s6d+zj3O+fO49wZyFh6SXlUKdfI1VpSm7EbaB8olPbvzwTKK2mHStcuWPVJeLh7uNcC9wU7
8zNzM3PfS04V+dGj9ZDeHfqAksMHc+dAW/9SqMAVKpVCpVAo/szz8PH38FM2QZnKS0q5nDhfW1eb
XyYj8mrrTuE4gZ+rq62txXAFUaZrgvbLy9Rk2V7v1avX7CVw2ak1izefygMN5fhdmYrUUswfSIXi
1F5v7/mrNxMy2Tnv+ZuPyGRH1njPX7x6H1hSe+Lv0L7c4wqCUA25OTzAZDKs9Mu6XhJ0zg3N+dUI
QRCKstJGaHeuiiAwcoDuMtKC5mCtIzfa+zAU1Q27fDysw4hCsrQB2p2twHH0277Ovs5RDFHcd4nu
HTWI0YHOvusD/VIcP65sgD7PIPJxpP9Ja3X/S4x/famDpXXaAksfD1+qvj+M4LhK+Q20M4PAMLTm
zfTt198j4pwl776/P10ohvvf3R19252OYQplFbRzDy7LkaEd02/vkGIE1t5996RFLEbQ4Tev+3FU
JvtjYRW0PRVcIYqmR4QiYjEMw1G+oILFiCCYhUpRVEbIz7xnkBxfNw4iEgmRYNcgRAiLEP5CDwwB
EMVsk6DJiYmJPMkeHofFYkWz9myJBi2LlyrhJSYmJcvkldC25PTExHgeT7SDuzEyMjL2N7E7YiMj
o6L5OwQ8XkLCdjS/HIpPzslCUtI3enquSuFydqzw8vRc8VsuX7TMaxWcgiAollsOxSWhCAKnhHt5
rtrBYXOXe7p7LuezOdzlXss4sFiCYLknoa2AAfdDHP7qMIfNZopSXA+LmOxY+PCh4zIhuL8ciknM
kohhXhD3ECFlRjGlqA+aHcVkr6MjhAoRiiWzTLoYFgcsohGYOnY9h8gistSC9UyfRRxCXSgQS9Ds
k9CWhHQY5uPdKqRQF8vg1PxehNQkMhg6C5ZlVAtgMZp9AjAIDAskRkPphcL1EYxCg6JUE8VgSM06
nUUmgOH/MkK+zGAm+QxGCJPQqbnrGBFRhWajQkAxGb/E4a4MCAwIXM8IC/T38wtZx2AGfkgPCuII
38eJB4yIT6PR/AOZIJCfj28IAzB+tI9WsuFf4sCfsjZuZEVHbggLCqIH0KmDTg+LjIxmRUWztiDZ
s8zBzz6L3BARGha6LpgeABQcFb0uNGyDMJGXmmxn4rPivBd7x/HZbEZwIC2EEfJrmrOjI4PNYTs5
Ozu6qKi14g/GzJs3L44bywn08FgUyAhjhPj6BjDZbK6/T1BEMAbibE3Igjdt2sThctjrUXV+WEQE
o3uoc0DH5nLNfa0DLaj9XSA5c+c4CbkcToRGUxPBZDKcnI2dA1ImqvMArTrDzhxyghxgLpfD9XH1
iGVyaEs8LK3jBuYeR0fjP8fb91D5kyPEkHyukM9GHaA5gigm8m665ds3Om7Y3XetPW9apSAPk3Lg
XYF8gUjAhd0cXUF6MXveTr++my6A+19Pvx5XgTzclpwjgeEEASwUxcXExKzlc/lw350hhUAkTun7
cZg8BPJ5mwSP+oj2IQcRfjkfPIP5B1kSf2dXVxrYQIib2yIUxyvt+wvkM3hpcEwMiCQSiJh+K2nM
FFicEhgcZN9fSakYRhBSGYYlJ+wS7BLw4j5NkMiyc6XS/FylXAm+g2CfftH81+K0q8VpaddGb7/X
6MWmAxUXM0uOXTybea2kEoovT3N3dwfHgtMzExMTUzMzM69m6MsW+oe60n1DVyy6cbYcSsp89ezn
madg7tEPY4+eDTY3N18fm37+6vnz6Vegmpk8Vg99nvd4jNIPd8aePb0FVrx163zR+ZFJ27/u2P0P
AZN64LENaNw29eBaWvHtFy+ePZ20fVdUN/JykvLbHh77ZpYZfzQ13px2enTq6bjNNjZmeznRW3Rk
aPKJ7Sfbw4oGaN+Bxz8+nRo9ndY8PvVo3H7qmO2ebXJy6EhR78RLO5NxYOLZYHHatQcvwNwsQrX3
xh4/Gakr+u6nf1c0Qhklk8XFg1M/T9gm3uvBbO/Rg+fT9/5RNHK2EcotuHZ1cPDm/1f/4M2eiibo
CyWplgPheH5+/uyPCzSgj+NyeSGu1FY2QXklei2QpoxMwEg1MBVJghpLIMvKgL/aZLgM5R3T6yiI
NFWbtKR9HqgUjDSUW2eq74AKSo01NTqdps3XaSEOIA2p0ZDVWhdnOiBqavSm+qtQwQmTXq/XmlY4
ODgstJAard1c5zg4JZl0er3B0gji6C4ZjAa9aclcR6elpTXaaq1Oa0x1c3J02W7UGwxGK2BKKq0m
k1FvTXJxDf1YaajRU2ZYMtdn7RaLwWgytTb1QMcqrWazyWRRL122XG4Bwali3rhkeTjwmszmtss9
0In6ViugzJYu7d+sBhNlJqOp7YrqyhWT2WKxtgOmvL6txQoo685MrxKwrBmYteQT8E0PbzNbW1q6
Lt+Ayi90tgBZW0r+VGIx281iNld+XVBwkvK3dXfcgM40drW3t7WCUZs9IBA4gRq1UXV7d8dNqKql
u6urq7O9s+1/1d7VCWZ6e25CDVWXG+26YFc9MKpcMF9ooLxNHZdvQr0NVXadqao4U15RDgpVVVSc
AR6g+oaO2/8BQZZkorc1GBUAAAAASUVORK5CYII=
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
MTk1NDA1KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTIxOTU0MDUrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NDQKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyMjIz
Mj4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABAMDAwMCBAMDAwQEBAUGCgYGBQUG
DAgJBwoODA8ODgwNDQ8RFhMPEBURDQ0TGhMVFxgZGRkPEhsdGxgdFhgZGP/bAEMBBAQEBgUGCwYG
CxgQDRAYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGP/A
ABEIAiABLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APjFEAHIyatRWd3Om+C1nkXpuRCRRZwrPqNvA+dskiqcehNLPPNd3WWY8ttRAcKozgAD
sK08kIf/AGZqP/QPuf8Av0aP7M1L/oH3P/fs16Jd/AH4nWk01v8A2fpdzeQoZGsbXVreW5IA3cRB
tx45wBXBWultc6LqGoNqNjbmy2ZtbiUpPPubb+6THzberZIwKyhWhNXjJMqUHHdEP9mal/z4XP8A
37NH9maj/wA+Fz/36NV1VyjMAxVfvMM4X6ntSqHdtqB2b+6oJP5VrqToTjTNS/58Lr/v0aX+zNS/
6B9z/wB+jVXP+0fzqaK3nlvYrQBklldY1D5XBYgDPtzRqBJ/Zmo/9A+5/wC/Ro/szUv+fC5/79mt
DxV4a1Pwd4x1Lwzq5ia806f7PM9u5eMvtDYVsDPBFY+HKswDFV+8RnA+vpSjLmSaegNWdmWf7L1L
/nwuf+/R/wAKP7L1L/oH3P8A36NdT4N+GHi3x5Zm48ODS5SJjAILjUooJmYKGO2NjuYYPUDHX0pt
38MvGFt4107wnDbWWo6tqKlreDTb+K6BAJzuZG2pjaSdxGAM1n7eCbjzK6K9nK17HMf2ZqP/AD4X
X/fo/wCFH9l6l/z4XP8A36Nb3irwD4n8HLYSazDatb6huFrd2V5HdQSspAZRIhI3AkZFWz8LfGq+
OtS8JPp8CahpkH2q+ke6Rbe1i2B98kxO1Rhh35PFP20LX5lYOSV7WOX/ALM1L/nwuv8Av0aT+zNR
/wCgfc/9+jUDAq5XeGwcZU5B9x7U3J9T+daak6Fr+zNR/wCgfdf9+zR/Zmo/9A+5/wC/Rqtk+p/O
jJ9T+dGoaFn+zNR/6B91/wB+jR/Zmo/9A+5/79mq2T6n86Mn1P50WYaFn+zNR/6B91/36NH9mal/
z4XP/fo1WyfU/nRk+p/OnqGhY/szUf8Anwuv+/TUf2ZqX/Phdf8Afo1XyfU/nSZPqfzpWYaFk6Zq
X/Phdf8Afo0f2XqP/Phc/wDfo1WyfU/nRk+p/OjUNCz/AGZqX/QPuf8Av2aT+zNS/wCgfc/9+zVf
J9T+dGT6n86NQ0LH9maj/wBA+5/79Gj+zNS/6B9z/wB+zVbJ9T+dHPqfzo1DQsf2ZqP/AD4XP/fo
0f2ZqX/Phdf9+zVfJ9T+dJk+p/OizDQs/wBmal/0D7n/AL9Gk/szUv8AoH3P/fo1X59TQc46mjUN
Cc6ZqOP+Qfc/9+jTTpmo4/48Ln/v0agJOOp/OkJYdz+dFmGgyRGRikiFWHVWGCPwqs6kN8o4rTlk
afSC8pLPDIqK55O1gTgn2K8fWs4nmi4Grpn/ACG7P/rsn8xUMf8Ax9IT/wA9B/Op9L/5Ddn/ANdk
/mKrHqaOodD621PxJ4El/an1wabpGk23jGO036N4lutRaW0luxbrtV0DBF+UlQckZHNeNeFJ0i+A
/wAVrfUZoI7+WTT/AN3I6B3cXTF9oz82DnO3j8K8t2Lt27V2+mOPyo2rwdo46cdK46eCUI8qf8v/
AJK7/c+3Q3lXcne3f8T6N0W91t/hT4Kj+H/iXw3pWjw6Zdp4li1SaEQfaSTuN1C3zy7lwEwD2xXN
fDC71Ffgv4jsPAGqWmm+OH1S3kEzXMVrPLYBcFYpJSBtD8soOcHnNeL7VLBiqkjoSORSsqsMMqke
hGaf1NWavu77ed9e4vb6p2/ry7H0UureBX/bUjvzdaN5AsvLa9+QWbasLbHm5+5jzf4um7n3riPH
UvjUzeEP+Fg+INH1LVI7g4SKaOe9gj85T/pEseVKk8oCSQM9K8twMYxx6UBVUYVQB6AYpwwii009
kl91/u3FKtdNW3Z9O+PPFn9u6p8ctAv9WsbnSLSCG50qAPEUE4ljzJERyzkE5IJJ/Cl+H2t6dY/B
rwkdAtbW8it/tn/CQ2cmuW+nQO5J/wCPxJUZpUaPAUjp0HNfMIVeAEXjpx0+lBVSQSqkjoSOlZ/2
fHk5E9NPyt3+fqX9ZfNzW/q9z074D3Fha/tMeHbyWS3tLVbich5pFVY1MUm0F2x6gZ4zXJeG9G/t
74gJpEGvWOhPczSql9dyNFErfMQrOvTd90HpzzXPlQwwwBHoRmlwMYNdTpe85J7pL7r/AOZjz6JN
dT2z4uQ21l8PfBGnSwaToN9bXVwH8NaRex3dtAhZT9p3qSQ8hGCGY8DjHNd78Rte8PeOvGHi74V2
t3p+i3tw1tf2OrxXYEGrXEduuYLp87cbcBOcKV9a+VgqqMKoH0GKTau3btXb6Y4/Kub6krRvLVX+
9tP+rmv1jfTe35WJZoZba5kt50KSxuUdSQdrA4IyOOtR4pQABgDAoruOcKQdaWimAh6UClooAQ0C
looAQ0YpaKAG0U40mKAEopSKMUANxWloUFnceIbeG+8swtu+WR9iO+xiis3GAW2gnI69RWdRQB1v
9lWya1o6anBYQS3UUyS2qx+TsfYQhYbyOWIAYYB28+tMstL0m3lsbTXI/s7rpt1LeCPa0qOGYxnG
cb9oGBn0rlAqgYAAHoBRtAGABj6UAdNDZ6ZJ4wn02+gtorK4TdBNaSZ8tFXejKzHneqlW3c5boCM
U/SrXStU0XUbx7e3t5XmfgqClpH5RZOrAgFht3DJyB64PK4HTAoIHUgcUAdJqVlptv4Msb+2jiEo
SCRmdATO7BjIgO7J2lQCpUADGDzzn+JHgGoxW0NrZRPBCizPaRhEkkYbm4BxxuC/8BrKIGc4GfWm
kcUAPH/IHuP+u0f8nrPJ5rQ/5g0//XaP+T1mnrULqM3NM/5DVn/12T+Yqqep+tWtM/5Ddn/12T+Y
qsRyfrT6h0EpccUClqhCCloooAKXBxnt60Cu18HeLLPwx4cv/MN093JfW00dvBL5Xmoiybg7FWBT
JUFeCc+1Z1JOMbxV2dOEpU6tRQqz5Y662vsr7eexxQBPQE/Sg8HB4PvXdaZ4rtbK98KXUN39ha3v
bh9QS3QqqQyXCvs6fMu0HgZ4GKXTfE5uG1d5PEraZqdxfRzR6nNE8he3TePKyqkjqjBcYbGDUOrN
fZ/q9u3zOqOCoOy9rq/Jfyp9ZLW75dbarvocKASBjmjvXo/h/wAUeGLE6SNSQXUsOrXly10UeHyU
dVCyeWgKncQfk/hrnPAmo2uk+NbW+vr+GytUVhM8kbSblKkFQFVjk5HpwDzR7WVpPl2/HcTwVJSp
x9qvedn/AHdI7626vrbTe+i5uipJI1imaJJUmVDtEkedr47jIBwfcCmVuea1YMUlOpKADFABzS10
fgjWrPQPE76lehWjWznQIybhIzLgL+PIzUzbjFtK5th6calSMJy5U3v28zm8cdKMHng8V6TqHiPw
sq21jptzus7LSNQ06BmhYM5cARE8dWO457Z5xWVret6Xd+ALXSba+D6hbiA3U/klftwCsFTdjP7n
IXJxuyT/AAisY1pO3undVy+lBStWTaXS2rsnZa+b+59bJ8XijFLRXQeWNopaKAEoxxntS967i38Y
2enfDS00SGOW6uHgvIZ4Gk2wIZX+V3Qr87AcqQwwQKzqSlG3KrnThqNOq5e1nypK+17u6Vvxv8jh
tpPQE/QUcDg16Db+MobDxHdz2Grz29rJoKW48pWUG6S1VF4x1Dg4bp3zVW01+B/CFvBH4kGmTIt1
9vt2tTM1+8hJVvu7WyCF+YjbjIrP2sv5f6+46vqVDVKrqr9ujSVryW6d+mz3OHwfSg49a7+bxJ4b
fwvNZJbqL5vDkNiLrc53TK6ExbMbRgA/P3x1qj4S1a00zw3rIl1qCCedDFDYXETmKXdGymRyqMW2
g4VCQN3zHpT9rLlb5RPA0vaRh7VNNNt9t9NWtf6VzjaKAOB/WlxW55olIaWigBhpp6U89aa3SkA7
/mDz/wDXaP8Ak9Zx+9Wj/wAwaf8A67R/yes5utSuozc0v/kN2n/XZP5iqx6mrOmf8hqz/wCuyfzF
Vj94/Wn1DoFFFL2qhAKWkFLQAnQ0mTSnrVe6ldFWOIgSyHapPb1P4UAWrWG7v742WnWsl1cBd7Kh
AWNf7zscKg9yRXrvwH+FHhr4jfFZ/DPi/wAUpHbixlufL0CQyyq6lOsjxmMj5jnGecc14x5zR2H2
CBmW23bmXvK395/U+menavf/ANjhQf2gLyUk/u9FnP8A4/GKI6saPDdYjNh4hvrWyZLy1huJY4ir
ES7FcgblIGTgDOO9V4biOdN0TZxwQRgg+hFN1B/M1e7k/vXEjfm5NU5S0bfao/8AWJ97/bX0Pv71
NxGlk0opsbrLEsiHKsMg08dKoApCTmnU0j5qADmn2dte6lcSQabbee0QzNIzrHFCPWSRiFX8Tmqd
3I25LaN9jyZJf+4o6miS4ZrOOzjylrEcpCOmf7x9WPqf5UmwNK50+O3UhvFGivLnHl20U8yj/gew
D8s1nPLcQuciG5Qfx2xOceu1gDUFHekBbimjniEkThlPpUmTWY7m3l+1pwOkqj+Iev1FaQwygg5B
5BppgOHSigDilxTAaTzSZNKetVLl/MnW1DMq43ysvUL6D3NDA0LGzvtVMjWEMZgiO2a7uJVgt4j6
NI3GfYZPtXsHw2+E/g7xR8GPiD4r1zxVNJqXh21860XSA32Yt5TsBKZItzDco+5jjNeIzXMs8cUJ
wsMI2xQrwkY9h6+p6nvX0N8E8Q/shfGi4ycm2ROv/TI/40R1Y0fO7Tzw5MqRyoOstuSwHuVPIqdJ
FljEkbBlPQiquSGyDgjvUW8WtwJV+WKQ4kUdAezCpuI0Mml7UlO7VQCYpKdSGgBpprU4000AO/5g
0/8A12j/APQXrNb71aX/ADB5/wDrtH/J6zW+9UIZu6Z/yGrP/rsn86rHqfrVnTP+Q1af9dk/mKrn
qafUOgg60tFFUIKMUCnYoAaazXk36uwzwkeB+J5rSbgE+1c4l3/xMzMxwrHb+FTJgatdF4O8c+KP
AGtzav4S1P8As+9mga2eXykkzGSCRhgQOQOa52igBWYu7OxyWJJPuaQ9Dmio7iQRWzuT2wPrQA3R
rjcr2zH7vzL9O9a46VzWluU1ND6gg10o6UR2Bi009afiopmCRO56KpNUBmCXzNTuW9AqD6dalrLt
bn/TmdyAJOvt6V9GfDb4D2X/AAi//CyfjHfnw54QhAljtpSY7i/HYAfeVW7ADc3YAc1MVfYdjwei
u6+LHi/wt4y8e/2h4O8J2/h3SbeBLSGGJdrzqnCySKOFbGBgdgMknmuFoYhkuPs756bTS6PcGWzM
THLR8D6VDeSCO0bnlvlFQaM5W/K9mXFK+ozoB0paB0oqxDG4yT0rKhkMk9y56mTH4AVo3cnlWcsh
/hFYVhOftDI5/wBYc/jUt6gaVdFo/jvxToPgrWfCWk6p9n0fWgBf23lI3nYGB8xGRx6EVztFABUN
2AbKXP8AdqaqmoSBLXZn5nOMe1DAuaZcGeyG45dDtP8ASrvasXRXImlTsQDW2OlOL0ASilxzRTAa
aY1PNMagB3/MGn/67R/yes1h81aeP+JNP/12j/k1Zp+8ahDNzTP+Q1af9dk/mKrHqfrVrTP+Q1af
9dk/nVY/eP1quodBKXHFA60tMQgpaKKAEI55rlJ4zDcyRMOVYiusPWsnVrMuRcRjLYwQO9TJDRSt
b7y1Ec2So6N6VpxHzxmHMn+4M1z9OSSSNsxyOh9VJFQmFjqP7PukgM9ygtYB1luD5Y/DPJ+gBrAv
7lJp9kLFol6MRjd747VWd3kffI7O395jk/rQiNI4VRk0N3Cxa01CbwP6V0w6VladbBCAOg5J9a1h
0q4qyExajkTzI3Q/xAj86kpD1qgNv4MaDYXPivUdd1u0S4s9EtzOUkGV8zkg47kBWI98VU8d/F/x
V8Tdbju/FOoyvbQDbZ2oP7u3Ttx3cjGXPJqSx8UvoPgLxJocVnuOqxgLOn3kbhWDe23P4/WvOKhu
2iKOhiVpgDCrSZ6bBmrD2E8EHn3u2zh/vznaT/ur1Y/QVzKSyxHMcrof9liP5U1iWbcxLN6k5NLm
FYnvLgXFwSmfLXhc9frVnSEP2nf+AqjFE0r7VH1PpW9p1uEGQOF6ULV3BmkOlLQOlFaCK93EZrOW
IdWUgfWuT5B7gj9K7I9a5/VLJorhpox8jckDtUSXUaC31BGUJOdrf3uxrQjjkmx5MbyZ6bFJ/lXO
09Jpov8AVTSJ/usR/KkpBY6Wazks4PO1AraIR8olPzv/ALqdT+g965y5mM9wXwQOig9hURyWLE5J
6k9akhhaV8DgdzSbuBoaQhEhf1rc7VSsIdibsYA4FXh0rRaIQlIelLRTAYaaaeetMagB3/MHn/67
R/yes1vvVp/8wef/AK7R/wAnrMb71Quozd0z/kNWn/XZP51XPU1Z0z/kNWn/AF2T+Yqsep+tV1Do
IKWil7UxCDrTqQUtACHrTWUMuGGRT8ZowKAMe705SxbHH94VRawYHiT8xXTkAAk9q0dR8MXuniL7
RBC7yS/ZykD+Y0cuFbymA6Phl456+oNTyhc4hbEZ+dyfYCr9tZHoibV9a6a48L6pYafLfXelzQQR
SrC7yADDMCVHvkKfyxVHAHGKFECOOMRoFWpAOKXAoxVAHakP3qdRigCN0DoVI61jXWmLuJwR/tCt
3FIQMHPSk1cDlTYMDxIPxFPSwXPzuW9gMV6I3gTVSzZjsyUJSQCcfu5QFPlN6SfOuB0568HGRd6V
Jp00cVzD5cjRrLtPUBhkA++MZHbp1pcoXMO2sicAJtWtNECIFA4FSbQKMCqsA0dKXFLRQAw9ajki
WWMqw/H0qYijAxQBgXOmqHJwV9xVQ2DZ4kH4iuvs7GfUdRgsLWLzJ53EcaEgZJ9zwPrU0/hu7XUI
LSGCO8e4i8+B7RvMSVOfmU8cDa2c4xg5qeULnGpYqD8zFvYcVo29mcjK7VHat+90G/0q3tp7+wkt
luN/leYMFtjFW46jBGOaqYFCjYLkYAVQB0FO7UuBRVAJjmkp1IelADTTGp5prdKAF/5g8/8A12j/
AJPWY33q0z/yB5/+usf8mrNYfNUdxm7pn/IatP8Arsn8xVY9T9ataZ/yGrP/AK7J/Oqx+8frVdQ6
CDrTu1IBzS4PoaYgopcH0pce1ACCloAPoaMH0NAARkEetbmpeJZ9Qlil+yRwOLr7dMY5H/fT7VUt
nOU4Xop4JJz0xiAH0pce1AG/rHic6vp8lq+mww7pI5fNVyZC6BwWc4AckSYzgH5R1Oc4FGD6UYPp
QAUU4D2NJj2oAKMUuPajFACUYyCM4z6UuD6UYPpQB0zeNtQW+W7treO3dpnubhUkYrcSsqqSw7L8
inaOM555rN1fXrvWraziu1G62UgybixkJVVJ56Z2A4HGSx71l4PpRg+lACUYpcH0ox7UAIaSnYox
7UANopSDRg46UAWdNv5tK1i21K3VGlt5BIocZU47H2IyKvp4gaLV7O6t7QwQWdubWG3jnYFUO4nL
kZJJdicgg5wQRWNg+lGD6UAauua5/bRgJ062szC0u1bckLtd9+3b2wSee+egrIpSDQQfegBtBpcH
0oIPpQA2ilwfSkwfQ0ANIpjdKkIOelMagBT/AMgef/rtH/6C9ZrferS/5g8//XaP/wBBes1vvVAz
d0z/AJDVp/12T+dVz1NWdM/5DVp/12T+Yqsep+tV1DoOjkkiJMcjITwSpxUn2u6/5+Zf++zUNLji
nYRMLu6/5+Zf++zS/a7r/n5l/wC+zUApaVkBMLu6/wCfmX/vs0v2u6/5+Zv++zUIpaLICX7Xdf8A
PzL/AN9ml+13X/PzL/32as2Gj3upQNLbCAKJBCPNmWPc5GQo3EZJoi0bUpniRLfmVpVUMwGDH9/O
emPepc4LS6HqVhdXX/PzL/32aX7Vdf8APzN/32atxaJfSyzorWoECq7yNcIEwxwpDZwc1RljMUzx
MyMVJUlGDKfoRwR70KUW7INST7Xdf8/Mv/fZo+13X/PzL/32ahoqrIVyb7Vdf8/Mv/fZo+13X/Pz
L/32ajpMUWQE32q6/wCfiX/vs0C6uv8An5l/77NOtLO4vrn7PbR732ljkhQoAySSeAB6mpZtKvbd
J3kSMpAiSu6SKw2scKQQecmpcop2e4akH2q6/wCfib/vs0farr/n5m/77NaEfh3VJJpYtkCNFIsL
CSdEy7LuVRk8kj0qAaPqGU/cAbllflgNoizvz6EY6fT1pe0h3Q9Ssbq6/wCfmX/vs0n2q6/5+Zf+
+zVq60m7s7RLi4a2UOquIxOpk2sMg7M56GqNVFxkroRJ9quf+fmX/vs0fa7r/n5l/wC+zURoxTsg
uS/a7r/n5l/77NJ9quv+fmX/AL7NRUUWQXJDdXWf+PmX/vs0farr/n4l/wC+zVi40q6ttPjvJmtl
SRFkRPPUyFW6HZnOKkl0PU4dSWwltwtw0RnClh90KWJz9AePbFRzw7j1Kf2q6/5+Zf8Avs0n2u6/
5+Zf++zSx2s8thNeIgMMLIrtnoWzjj8DUNXoxEn2u6/5+Zf++zR9ruv+fmX/AL7NRYpDRZAS/a7r
/n5l/wC+zQbu6/5+Zf8Avs1FSHpRZAPa6uSMG4lIPGCxqu1PPamtTAU/8gef/rtH/J6zG+9Wn/zB
5/8ArrH/ACesxvvVPVjZvaZ/yGrT/rsn86rHqfrVnTP+Q1af9dk/mKrHqfrT6h0CndqQdaWmIKKK
XFAAKWiigDY0jxBc6Pa+TbxIwNys7budwCldvTjOeo5FEOteSbRfszlbaWaRSs7K58zH8Y5BGOvf
uKx48SDe0oii6b8bmb/dH9TxQ8lljCW87n+/JNg/kowKydGDbdtx3OkTxSyX13OtmyfaIooiYptk
nyHO4tt5Y9zgVg3EizXcsyqyh2LYZtxGfU4GfyqoSM5jZ09mO4U+OXc2xxtb9D9KcKUYaxQXJRRi
lorQQUUuKMUAW9OvfsFy7tCs0UsTQyxkldyMOeR0PQ59qsxapZRPcwLpQFlcRLE8KzkMdrbg2/HX
PXjFZZwASTxTU2uvmSymGI9Nq7nf6DoB7molTi3dhc6KPxbeQ3k9xHbwqZrpLhlPI2qu0JyPTHzd
eKpJrMkej3mnJANtw5ZZHcs8asRvXPfdtXJ9vetrwMNOkk1YtYLMEtdwN0RKQeeQMYH4VxQJGDG7
D/Zc7hUqhBbL+kO7Og1HXTqOlxWjwTIY440GJ8p8gxnZt6n61jUyOUPlSNrjqKkFXCEYK0RXEopT
SVQCGilpGZUQsxwBQBrPr08gsIZYI3trVI1MJx+82HPLYyM+lT/8JPNLf293d2UMkkXnqTGfL3rK
DkcA4ILMc+9YKhCu+5leJDyscYBdh688KKZJJaHiO2lH+005J/QAVk6EH0HdmvBqdhBa3Vn/AGZI
1rcGNtn2ohlKZ/i285z6VlNguSoIGeATnAqDcQfkZv8Adc5/WpEkEgIxhh1B7VcYqOwh1IaWiqAb
RRRQAw9qa3SnmmNQAp/5BE//AF2j/k9ZjferUP8AyB5/+u0f/oLVlt96o7jZv6Z/yGrT/rsn86rH
7x+tWdM/5DVp/wBdk/nVY9TVdQ6AKWkFLTEA606kHWloAKimOSIx35P0qWujtrLwhZWkSeIJrwaj
IgkaODdhFPKg44zigDlScn9APSkrsfI+HL9L3U4/qrf4VzmrR6ZHq0iaRNJNaADY8n3jxz2HegCk
KGGVyOo5B9DS0UATxOJIgw79afVSzfEjJ2PIq5igBaKKKAIJm3SCP+EfM3v7U0kk5PWmBt08h+lO
oA7DwM6R2uuuzKv+iYGSB2auOH3R9KWigBr5ADr95eRVpGDoGHQ1Wb7h+lLZv8rRntyKALVJS0UA
NqvI26bb1VOcepq2kUk0yQwqWkchVUdyeldJ9m+H9qTbXVzfyXKfLM8W4rvHBx+NAHHHJJJOSe5p
MV2X2b4cuR/xMNST6qf/AImuRnEQupRAxaIOQhPUrnj9KAIqRmKESDqOvuKWmyf6s0AWgQQCOhoq
C1bMRU/wmp6AE70lL3oNADTUbVIaY1ACn/kET/8AXaP+TVlt96tQ/wDIIn/67R/yesx/vVHVjN7T
P+Q1af8AXZP51X7mrGmf8hq0/wCuyfzFVz1P1quoBRRR2piFFLQKKAHIQrqxGQCDj1qpeXst7qk1
9KfnlcsR6DsPy4q0Kz5U2SsvbtSYE4IIyDS96rI5Q8dPSp0kRurBfrRcB9MkbanueKkL2yDJlMh/
uoP6mqruZHyQB6AdqGA+34uFNaVULdSX3VfoQC4pr8RMR6U+gjIxTAy0ba+786sdRkVXdCkhU9qV
JCnuPSkgJ6KRHRurhf8AepzPboufMMrf3VGB+ZpgRSthdvc0WuRccelRMxdix/Sp7Zfmz60gLuKS
nGk7UwJLe8fT7gXkYy8YJX2OCAfwzWOjkSZYk56k/wA60mXchU9xissqVYq3UUmBZoquspXg8ipk
eNusir/vZouAHrUUrcbameW3RflYyt6AYUf1NVSSzEnrQwJrX/Wn6VbqtbLg59atHpTQCUhpaQ9K
AGmmNTzTGoAU/wDIHn/67R/yesx/vVqH/kDz/wDXaP8Ak9Zb/eqOrGb2mf8AIatP+uyfzquep+tW
NM/5DVp/12T+dVz1P1quodApe1JS9qYhaKKKAFFRTxB1z3FTCigDMZSpwRSVoPCG5A/CoTAM/dpW
ArCpEjLHPQVMsIHRKnSHu35UWASCPHPbtVikAxwKUdaYC0UUDrQBXuYd43DrVIqVOCMVr9RioXgB
6DPtSsBm0VbNuvdKVYQOiUWArpEWOTwP51dhjwM4+lKkODlqlAxTASilPWkoAQ9aqXMO47161bPW
kIBGDQBkMCDgjFJWhJAD0GRUBgGfu0rAVqkSMk5b8qnWHB4XFSrFjk0WAIk2rk9aeelLQelMBtIe
lLQelADD2prU49qa3SgBT/yB5/8ArtH/ACest/vVqH/kDz/9do/5PWW/3qnuM39M/wCQ1af9dk/m
KrHqfrVnTP8AkNWn/XZP5iqx6n60+odAp3am07tTEFHaiigB1TwxRyWtw7MweNAygYwfmA5/OoKk
jnmhR0ilZFcYYA/e+tAGg9jaqGlR3eBPl3I4JZtyj0GPvZ79qjisYzPLFJI52z+QpXHXnk+3HSq/
2y7LhzcylgMA7u1ItxcICFmcAjacHt/kn86ALM9nHEoEbsWEoibdjBJUHI9uf5VIdLwcfbIuuCSp
AA37Cc/WqRmmdUDyuwT7uT0+lOFzcBsiaQH1z75/nzQATwmC4MZOcYOcYyCM0yleR5ZC8jFmPc0l
AAOtKKQdaUUALVxLWNrISFmEhjeQdNuFbGD7n/CqdSJPMkflrK4TO7aDxn/IFAF6KwhkjyXkDLEs
z4xgggnA9+P5+lOXTYJFUxzEFtrkEjIVgOPrz16VS+03AVQJ5MKdyjPQ/wCSfzppmmLlzK+4kMTn
qR0NADZo2imKNjI9DkEEZH6GmU53aRy7sWY9Se9NoAQ0lKetJQAh61agt7aSCGSSV13T+XJ0wBjO
RVU1Kl1cxxCNJ5FRW3BQcYPrQBbOnwkKQzgS58oq4YcJuyTgZHbt3plrYRXMcSmR1klUuDwQAHC4
+vP8qrNc3LB8zyHeMNz1ppubgoVM8mCdxG7v6/yoAmNpG80IikKJJG0n7zkrt3Z6dfu1IdLzIFF1
HjOM7SMnCkAA9Thh+Rqo08zy+a0rl8Y3Z5x0xSi6uUOVnkB+vsB/QflQBCylHZT1BINIelKSWYsx
JJ5JPekPSgBtBoooAYaa1ONNagBT/wAgef8A67R/yesxvvVpn/kDz/8AXaP+T1ltndU9xm/pn/Ia
tP8Arsn86rHqfrVjTP8AkNWn/XZP51XPU0+odB8cZkYgMi4/vsF/nUn2Zv8Anrb/APf0VBS9qBE/
2Zv+etv/AN/RS/Zm/wCetv8A9/VqCjtRqBP9mb/nrb/9/Vpfszf89bf/AL+ioRRRqBOLdv8AnrB/
39FL9nb/AJ6wf9/RUA6UtAE4t2x/rYP+/oo+zt/z1g/7+ioRS0ATi2b/AJ6wf9/RR9nb/nrB/wB/
RUFKKAJxbt/z1g/7+igW7f8APWD/AL+ioaBTAn+zt/z1g/7+ilFu3/PWD/v6KhooAn+zt/z1g/7+
rSfZ2z/rYP8Av6KhopATfZ2/56wf9/RSfZ2/56wf9/RUVJzTAlNu3/PWD/v6KT7O3/PWD/v6Kioo
AkNu3/PWD/v6KPs7f89YP+/oqI9aSgCX7O3/AD1g/wC/opDbN/z1g/7+iojSUgJfs7f89YP+/ooN
u3/PWD/v6KipDmjUCX7M3/PW3/7+ikNs2P8AW2//AH9FRUHPpRqBJ9mb/nrb/wDf0UfZm/562/8A
39FQ4PpQelGoD2t2Az5sHTtKKrnpTjTWpgKf+QPP/wBdo/5PWW33q1D/AMgef/rtH/J6y3+9U9xm
9pn/ACGrT/rsn8xVc9T9asaZ/wAhq0/67J/Oq/c0+odApR6UlKODmmI17Dw3q+pWD3lnYTTQISGd
cdQNxAyckgckDOBVs+DNeXSY9UbT3FnJt2Tb0IbOMYGc55HGO9aXhvxZp+kaFJY31jPeKXeQQM6G
ByybRkMpZCODuQgngVTh8SQx6Hp+nfZiXtL57wyZGHDKg2gdj8nX3rlc6vM0lp/Xme3ChgVTi5Sf
M1+N15bb/d6CS+BfEcOow2EumSLczMyRxB0LEqMkcNxgDvisvVdG1DRboW2o2r28pUOFbB3KehBH
BHuK7e5+IGmP4th16DTpyyyTu0MiwKD5iMMZRAWwT/FnI+tcZrOt3WsSwtc+SqwxCCKKCMRxxoMn
aqjgDJJ/GilKtJrnWgsdRwFOEvYSblfT0st9F1v92xmClpop1dR4oClzzSUd6AJoYZZ5fLhjZ2xn
A9PWnPa3MTSCSF1MYBfPYHofxp1pcJB5qSxs8c0fluFOCBkHI/ECrJv7V2nQ2rpFLGkeIioOVOc9
Mc0CK0VpczlBFCzeYWC4745P5U8WF41w0At38xV3lTgYHrn0qa31CGEQp5MjJGZf4hkhxj8xT4tT
hjfYIH8kW/kIMqzfe3ZORg89sUw1KEkbxStHIu1l4Izmmg0+d0kuHdAwVjkBgAf0AH5VHSGOPSkB
pM0ZxQAprr/C0+kp4L8Ry33h/R766sYIp7aW7D7yzzpGV+VxkBSSABwea47NMlmiijMkzoirzuY4
xQB6Xc+H9DXwPPdx6ZZrpyaCt3Frf2k+e+oYGYCu/H39yeXs4ADZ71oa74a8HDRb/UNLhtY5LUaZ
aS2/n5KyyGNnlTnlZEdg3XayN0yK8sh03Wru0F9Z+Hr6S2Iyt1IiwRsPZpCufwqjPNNZn/TdNuIF
H8YCyKPxUmjmQrHpnxV0bT9H1fytK0SCwsxdzxxyw2jRCRQflG8zSeYMc5AX174HndQwyW8sfm25
jZT/ABJipd3tQNAetJRnNFACd8V6trPhvw5H8Hl1GHS7aG7Gi2t3He4Kb7guBIvmeYd7lSf3XljH
Xdxz5QTzTcJu3BFDeuOaYHrOo+E/D1nql7cvYWiabfazpkWkOJwVmt35n2fNnbgjcT0PHBpq2/gi
f4i6rAttoB0/T7C/kCpZXCRLJGwEZdTKWlIHTYRnmvJot1xfLZWVrNd3b9Le1iMsjD/dUZxVq60n
X7NQbrQLiLH8DyxBx/wDdkflS5kKx6l4a0fw9q2h65qNroem6jMupxwwLBp8sirEYCTthadGRS4H
JZufrUWm6R4Qk+GlsLzT9Pk1iXSr+7MSq63TyxzOqbJfMCLsABKMpLKpxk4ryD7VA0whuIWhl7Jc
JtJ+masHbj7o/KndBYQ9BTGpxNNbpSGOP/IHn/67R/yest/vVpn/AJBE/wD12j/k9Zj/AHqjqxm9
pn/IatP+uyfzquepqxpv/IatP+uyfzqsfvH61XUOgo6UUgpe1MRO8kdt9lhTTjezTw+ccylAozgA
AUvmzf8AQsr/AOBD/wCFbvhaHz/FtmuOmkk/+RBXd/YD6GmlcVzyjzp/+haX/wACH/wpqyRXNlLO
tobSSCYQyR7y4ORkEZr1n7AcdDXmusR+Vq2vxgYxqEX/AKLoasCdzNpe9JRSGOooHSigCa2jWa7W
NyduGZsdSACf6VmDxJaH7uhgj1M7f4VqWP8AyEB/1yl/9ANYumQI+nxsVBJFAE//AAklt/0AR/3/
AH/woHiS03hX0QKCeSJ2z+HFTfZI/wC6KpalAqWu4KByP50tRG1cRiC9mgDEhGwCfTGf61Hmp9Q/
5DFz/vD/ANBFV6Yx1IaM000ANmljhgeWRsIoyTVG2vXt5xfvFG951hEqh1th2IU8F/c9Pr06PR/A
Hjbx6ZIfCHhq91iO0dGu2tguI85Kgkkddp/KtSb4F/GKMlpPhzrxPU7IQ38jSabGcHeXd1qN01zq
FzNdzN1kuHMjH8TUKkocodp9V4ra8ReEPFPhG5gt/FHh/UNHlnUvCl7CYzIAcErnqATWLSEITJFK
bm3wJerL0Eo9CPX3rWgnjuLZJo+VYZHtWVSaVciPUZ7InCsSyex70LQDaFLSCiqAYaqXU7eatrE/
lsw3PJjPlr647n0q2xABJ6CsWKQzSTznq8hH4DgCkwNQavdQac2m6a72Nk3+sjhYq05/vSuOXPse
B2FZuxM52Ln1xSkhfvEDPqcUtIBSd0RicB4z1RuR/wDWpbWdoJ1tZGLRv/qmbqP9k02q96StoXBw
ysGU+hzQBsmkP9KitrgXNokw7jkeh71I3T8KoBx/5A8//XaP+T1mP96tM/8AIIn/AOu0f8mrLb71
R1Yze0z/AJDVp/12T+YqsfvH61Z0z/kNWn/XZP5iqx6n61XUOgo60p6U2lPSmI7n4dWkt749tooY
ZJWGiltsaljjzV5wK9a/sC//AOgfd/8Afhv8K+a9QkuY73TDa3VxbObEAvBK0ZI3HjKkcUvm6t/0
G9V/8DJf/iqalYm1z6SOgX+P+Qfd/wDfl/8ACvDvFcL2/izxNBJGyMmpRAqwII/dDsa50y6sB/yG
9V/8DJf/AIqlsHlk0XUHnmkmkN5HuklcszfKepPJocrjSsS0UgpaQxRR3pKKALNj/wAhAf8AXKX/
ANANUNG8v+yosugOOhYVfsP+Qiv/AFyl/wDQDXsnw/1SSH4XaDEDEAtmo5iQnqe5GaaVxNnjn7r/
AJ6J/wB9Cs3WfL+wHa6E5HAYetfTP9tS/wB6L/vzH/8AE1yXxM1OS4+FmrQsYsMsfSJAf9ancDNN
x0EmeT6h/wAhi5/3h/6CKr1PqH/IZuf94f8AoIquDUlC0hozSE0Adpq3xR1/4beGNC8LfD7xBdaT
NcWq6nrVzabRJNNNgpHuIJASML0x96oIfj/8aIsFPiTrjDtvdG/mteS6urrrM+8k7iGBJzxinWd4
EUQzHA/hb09jU8zuM7bxh8QPGPj65s7jxhrs+rS2cbRQPMiKUVjkj5VGeR3rmqAQRkHI9RQAWcKo
JY9AOSaBBWRFORq6Tr/z0z+Gavaoz2qm2f5Zj95O6j39D7Vm267rqMD1zUtjR2YOelFMiOYlz6U+
tBFa8Z1tGESl5HIRFHVmJwB+de0aD4C/Z78FaJay/Evxrq+q6zJEs8mjaUu0xMeqNsBI59WXPXFe
XaDc6fZ+J7C81RQbWCYSvnoNoJB/A4riNS1a51PxHd6zKT51zM0pB7ZPA/LA/Ck3ZjR9PL8evhL4
Oynw0+CGmiZeFvtaZZJD7n77f+PCvni7nF1qFxdCGOETStL5UedqbmJ2jPYZwKpwXMc6/KcN3U9a
mocrgwqpqDhbTZ3Y1eSKR4nlVf3ScvIeFX6msO6n8+4LAnYOFqWwRp6JITBLEezZFardKx9GUjc3
96thulOOwmOP/IHn/wCu0f8A6C1ZbferUP8AyCJ/+usf8nrLb71IZvaZ/wAhq0/67J/Oqx6n61Y0
z/kNWn/XZP5iq56mq6h0ClNJRTEPvBu1HSx/04j/ANCNW/K46VVkX7S1ncQXtlDLbweQ8d05ToSc
j1HNS7r3/oIaJ/4EGhCJGiO08VUsRjSNRH/T5H/6CanLXpGP7Q0T/wACDUUara6fNbvdW9xPcXCy
n7OSyoAMcn8aAClpKKBjh0opBRmgCzYf8hEf9cpf/QDXe+D70R+AtITd922Ufqa8+tp44L1JJW2x
kMjNjO3cpGf1pLOXV7GxjtLfXtMEUYwo+0kcfTFNOwmrnr39of7Vc744vfN8A6hHnqE/9GLXFf2h
r3/Qf0z/AMCj/hVe8fVb+1Nrd69pphYgt/pBboc9MUOQkixqP/IZuf8AeH/oIqvT7mdLm/nuI87H
b5SRjIAAz+lR0ihaQ0tIaAMfW7MzRrcRjLpwfcVz1ds4DIVI4NYd9pa+YXT5c9xUSj1GmZUNzNbt
mJ8exGR+Rq8fEGriIxxXfkKwwfIRYyfxAz+tVGsp1PChvoaRbOdjyoX6mp1GQd8mtPTrY7w7D5m6
D0FJBYqrAn52/QVt2tv5Q3MPmqlETZZUbVA9KdTfWirENYAggjIPFcpe2rWtyyEfLn5TXVnrVa7t
VuIiCoJ96UlcDlOhyKuwate24xG8R95Ilc/qKJtPdGOw/g1QfZZ842fqKzsyiS81K/vyv2y6klC/
dUnCr9FHAqCONpJAq/ifSpksnJ+dgo9uTWja2gzhFwvcmmkK5YsIgkeQOAMCrh6UBQihVHAoPStB
Dj/yB5/+usf8nrMb71aZ/wCQPP8A9do/5PWY33qnqxs3dM/5DVp/12T+dVj1NWNM/wCQ1af9dk/m
KrH7x+tPqHQUU4DLAepxTB1pwOCCO3NMRp3GiiK++zGViwEhLPCVHyrngnr0qpb2UUtvJcSyLDEh
VS2wsSTnAAH0NKL+5F+15vDSsWJ3KCDuGDx070qX80buUSAK+N0flLsOOh29M0CJotEeS8uLcmNW
hHBxkOT90D60wWVuuki8W5wS2zy/KP3sZxnPoetIupXyuzrcMrPIJWYcFmHr7e3SonuJZITExGwy
GXAGPmIwf/1UARilptLnmgYtKBlgKSgHDA0AdTY+EJ7zwXc+IBMgWFiFgKktIilQ7g9AFLr+Z9KL
zwlYadaRm81a3S9eGK4+yeQ5+STBAD9CwUhiPTvmq1r4x1q00+KxgvCtrHDJbiAAeWyvnduXoxO4
8nkcY6UTeLtUn0cabI8DReUsBlMCecY1OVQyY3bQccZ7elcvLWvvpf8Aroe2qmAVNWi+a3Xv33Xy
6WWzubMngLTX1DTbOy1pJ5L+3a7QvaNGFjCOwJyTyfLIx2zmqY8FKNH/ALW+1RfZjZR3SNsPzO8n
l+V/vAhsn0Ws2LxVq0N7Z3cc6iWzt/ssB8sfLHhhgjucO3J9aQeJdR/sCLRTP/oMUxnSPaMhyMde
uPbpkk0uSsuv9f1Yp18vd/3dnrbfsrbt9bt/I2fF/gseFgqG7mncyGMlrRokOBnKsSd1cdW5rXie
910tJfQ2PnO/mPNDapFI5x/EyjJrDraipqP7x6nBmE8POs3hlaHRf1cM0UUZrU4RMVPFp17dLF5F
lcTCZzFH5cTNvYAEqMDkgEEjsDUJ6cV2i+LdHl8KRaGbO9sgIZrYSRyCVYlkiVWkVcKSzOpLDPRj
z0AAOLk0G6ML3B0+7WNJPJZ/Jbar5xsJxw2e3WmPoF1DfGzms7lLkDcYHiYOABknaecYBP0r0QeP
dMTWotWEF6zwR/ZRbEDEqecknnFs8SYTpg/NtOeKxrbxFYWPiLSbiMTXlvp1lNbeZPEN05dZsbk3
H5QZQMZ6A/SiwHKfZfs0cbtGUWUbo2YYDjJGR6jII/Clxx1rtrfxdp/9jop3WF3HpzWSRWtkrW+5
pZGL7S3UK4A9GYnsK4nsKACiiigBpFGKKKAJJtLuv7OTUJ7K4W0c7UuGjYRsfQNjB6H8jVS50prW
4eC6jkt5U+9HKpVl4zyD0612Flr2kafoVlEou72YMkl3bzrhXZN/lKjksBGhbft2fM2c8cU668VW
knjLVtctku1a6tBHE85WWRZsRguSRj+BucZ596AOJW1gU53KfxqwFAGBxXoY8baJNfzyTwTRwyNO
p8u1QP5LSs8caEEBcK2MEMvYg4FeedBQAhHvTWpx60xulADj/wAgef8A67R/yes1vvVpH/kDz/8A
XaP/ANBes1vvVHVjZuaZ/wAhq0/67J/MVWPU/WrGmf8AIatP+uyfzFVz1NV1DoFLTZXt7eTy7m8t
oJOuyR/mH1ABxTftWn/9BOz/AO+z/hS5kFiUUVELrT/+gnZ/99n/AApften/APQTtP8Avo/4UcyC
xKKM1F9r0/8A6Cdn/wB9H/Cj7Xp//QTtP++z/hRzILE1FRfa9P8A+gnaf99H/Cj7Zp//AEE7T/vo
/wCFHMgsTCjvUP2zT/8AoJ2n/fTf4UfbNP8A+gnaf99N/hRzILE9FQ/bNO/6Cdp/30f8KPtmnf8A
QTtP++j/AIUcyCxNRUP23Tv+gnaf99H/AAo+26d/0E7T/vo/4UcyCxPSVD9t07/oJ2n/AH0f8KPt
unf9BO0/76P+FHMgsT9qM1B9s07/AKCdp/303+FH23Tv+gnaf99H/CjmQWJyaTNQ/bdO/wCgnaf9
9H/Cj7bp3/QTtP8Avo/4UcyCxNRUP23Tv+gnaf8AfR/wo+26d/0E7T/vo/4UcyCxNRUP2zTv+gna
f99H/Cj7Zp2P+Qnaf99H/CjmQWJTSZqL7Zp//QTtP++j/hR9s0//AKCdp/303+FHMgsS0VF9r0//
AKCdp/30f8KPtmn/APQTs/8Avo/4UcyCxJSZqP7Xp/8A0E7T/vo/4Ufa9P8A+gnaf99H/CjmQWJK
Q9Kj+12H/QTs/wDvs/4UfarD/oJ2f/fZ/wAKOZBYce1NbpSG50//AKCdn/32f8Kc6/u1kVkdHGVd
G3K30NNSTFYU/wDIHn/67R/+gvWY33q0j/yB5/8ArtH/ACesxvvVI2bumf8AIatP+uyfzpltg6hE
CMjzB/OnaZ/yGrT/AK7J/MUy1/5CMP8A10H86H1BGJ4f0LUvFXiWLSdOEb3dyZJC88gjRFVWkkkd
z91VVWYn0FbB8A30moSW+n6xoupRppc+rfaLO5ZkMUKlnXDKGV/lOFZRng5wc1leGfEF94X8SW+t
6csDzQh0MVwm+KaN0ZHjdcjKsrMp5HXgiuuPxa1Y3tj/AMSHSTp1jplzpEOmu9w8Yt7gYkUyNKZT
xgL8wCgYArCp7RP3Fp/X/ALjyW94wPDvgbWPE9rbXGnPaqlxq9toqedIVPnzqzITgH5MIcntxxWx
D8JdduvEmm6XZarol5BqP2oQalbXDvb7rZC8yN8m9XVQDt25O4Yzmq+mfEO90SeM6Loml2NvFrNp
rcdspmkRJrdGVVy7lih3kkE5z0IHFXrb4savYeIdL1DTND0exttN+1tDp9v56xNJdIUmldzIZS5X
ABDjbtGMYqZ+2u+Vf1b/ADKXJbU5PXfD0mh68NKW+ttRkZEZXs1lCkv0XEiI2enbHI610Mvwt1iL
xTY+G11rw7Nq1zqKaVLZw32+S0uG/hlG3oCCCybgCME5xWH4g8Qza94gXVxarZTKiKPLuri4OV6N
vnkd89ON2BgYFb198S9RuvEdp4jtdA0HT9bh1FNVm1K2t3MtzcLzube5CqTksiBVJJPpin7Wyt/T
EuS7uV9C+Gut68NLe3utOt49Se/SOS4kYCP7GgkmZ9qkgbWGMAk88Uuq/DPXNLiu5Rd6bfRwaZFr
EbWcrN9ptZJvJ3xqyq2Vc4ZWAIHPIq6vxW1e01XTrvRNH0rRodPhvY7a1s/O2o92hSabe0hffgjb
82F2LgesVv8AFLxHF4/07xjPDZXuqWtithO92ryLqCKhQGcFvmbbsBIxkopPOSZ/f3vZW/4P+Q/3
diwvwe1tV1drzW9EtE0q/wD7NuGd55QZ/K8xlHlRMflGQScDIIrz4oMnv7iu50L4naxoug6jpU1j
BqMWoagdTnllu7q3kaZkKtlreWMspBJIOeTXEkgsSAFGeAO3tWlJVLvnJny6cpHso2U+itjMZso2
U+igBmyjZT6KAGbKNlPooAZso2U+igB9pY3F/qNvYWcLTXNxKsMUa9XdiFUD6kgV1T/DnUh4k03Q
7bWdBvLy+v8A+zNtrdl/InzgrJlR8uf413Lwea5myvLnTtSttQs5TDc20qTwyDqjqwZT+BAruJfi
zrRutMltNH0mzjsNWGti3hExjluhnJw0h2ISzEom0ZOfSgDkLDw/e6jaazc25hCaRam7ud7YJQSr
F8vHJ3OvHHGa6bVfhTr+l6lHZLf6PfSfb4NNuBaXDMbOef8A1ayhlBAPPzDI4IzmsyXxaFi1eLTP
D+maZFqtibG5jgeeQEGZJd4MkjENlAPTGeM81san8VNY1DUxfw6Po9hNJqNvql21skhN5NB/qvML
u2EHPyrtGSTQBg+K/CE/hK/js7rU7C9lZpFYWgmHllG2nPmRpnnOCuRxV65+HWr2ek6Rf3l/pduN
V+ztBHLM4bZOcI+dm1gOrBWYr3Aqv4u8X3Hi++S8u9PitZlaR2aO6uZ9285IAmlfYM9lwOfpVmfx
9qEnw9k8I22mafZ20whE81uZd0piO5WCM5jRyeWdFBbv1OQCxefCjxRp+lHUbwWcUKx38kmZTmMW
bbZNwxwWPCf3valtfhdqE2qarp114h0DT7jTLZL24S6ml4gaOOTzBtjOQBKgPfOeD1qfXvi34n8R
aTren3sGnxxavFbxTGGNlMYi6mPLHBkPL5zk+lZV1461a713WdVkt7MTatpg0qdVVtqxBIk3Lzw2
IV65HJ4o0AiPgi9Tw4msXGr6JbLPDLc2ltcXeya7ijZlZ41K4wSjBQxBbBwKnvfhz4j0/RrzVbiB
Fs7XTrXUmn+fY8dwUCKjFcFx5i5GeMH0qNPGUzeFINFvdC0e/ktbeW0s766idpraKRixVRuCMQzM
VZlJUscdsWr74keI9R0O90e4kQ2V1ptrphg3yFIktzGVdFLYDnyhuOOcngZoAoaD4K1DXtM/tFL/
AEvT7V7tbCGXULgxCe4KhhGmFPOCuWOFG4ZPNWW+H+oW3he41rVtU0vSxDdXNl9ku3k895rcL5iA
IjLnLADJAzUfh/xncaFpi6dNo2l6vaxXq6jbxX6yEQXCqF3rsdcggLlGyp2jjipLz4h+K7zw3Noz
apNBDcXl1fXb28jRtdPcbfMEgB2svy8DHG40AQeIfBU/hvSrW6vta0qS4uIYLgWEDytMiTRiRC2U
CfdIzhj1qjoxP9mXaE/KssbAehIYH+Q/KrniPxr4h8TW1taajfyixtoIIIrGOR/ITyYxGrhCSAxA
yT6k1T0b/jwvf+ukX8npMaNA/wDIHn/66x/yesxvvVp/8wef/rtH/J6zG+9QuoG5pn/IatP+uyfz
plr/AMhCH/roP507TP8AkN2f/XZP5020/wCQjD/10H86JdQXQ5JOlSY/2hUadKfTELt/2lo2/wC0
tJRQAu3/AGlo2/7S0lFAC7f9paNv+0tJRQAu3/aWjb/tLSUUALt/2lo2/wC0tJRQAu3/AGlo2/7S
1oaVoOra1ME06zeVe8h4RecZLf4Vtf2T4Y0Nd2taidSugP8AjzsT8ikg8M/sfT8qzlUinbdlKLep
ztlp95qNyLexge4lP8MYJxzjJ9BW3L4OntAi6lrej2MzLu8iec7l5xzgEUl74yv5LZrPSYINIszn
93arhjnHVuueOoxXOszO7O7FmY5LE5JPqaS55eQ/dXmb/wDwjNt/0Negf9/2/wDiaP8AhGbb/oa9
A/7/ALf/ABNc/RT5JfzCuux0aeEZLncmn65pF7Oq7vJhmOSPbIFY17p95p1yYL2B4JB2cEZ9x6io
NzrGjBgMMSCPvA8c1u2Xi7UIYBaalHFqlpxmK6G44Bzw3XP1zWsUrWe5lLmTutjA2/7S0bf9pa6b
+zfDOtLnSr46ZdEf8et4coTj+F/r6/lWTqmharo8hW/tHRe0q/Mh9w3496bi1qCmm7dTP2/7S0bf
9paSipLF2/7S0bf9paSigBdv+0tG3/aWkooAXb/tLRt/2lpKKAF2/wC0tG3/AGlpKKABhgdQfpWp
o/8Ax4Xv/XSL+T1lHpWro/8Ax4Xv/XSL+T0mNF//AJg8/wD12j/k9Zp+8a0f+YNP/wBdo/5PWcfv
GgDb0z/kN2f/AF2T+Yplp/yEof8AroP507TP+Q1af9dk/mKZaf8AIRh/66D+dD6guhyidKfTE6U+
mIKKKKACiiigAoopyI8kixxqzuxwqqMkn2FADaK6S08G3xtBe6xcQ6RaEZD3J+duMjanf6dfapzr
PhrQyV0HTDf3K5xe33IByCCqf/qNZOqnpHUvk76FDS/CesapELhYVtbXqbm6PlpjnkZ5PTtV8t4P
0NPlV9fvAOC3yW6nAI/3sGsTVNc1TWZS+o3kko7R5wi854Ucd6z6OSUvif3BzJbI29V8VaxqqGB5
hbWufltrYeWgGc8461iUUVcYqKskS23uFFFFUIKKKKAHEfulOzHJ+b19v8+tNpx2+WOTnJyO1NoA
K19M8TatpaeTFcedbd7ecb0IznoelZFFNNrVCcVJWZ1HmeE9b/1yNod2erx/PAx5JOO1UdS8Latp
0P2kRpd2uMi4tTvXGAcnuOvesWr2navqWky77C7kh9UByp+q9O1VzJ7ojllH4X95RorqBrPh/WmC
69pn2S4Y83tiMdTkll//AFmoLnwjdm1N5o1zDqtqBktAcOvGeV/yfajk7agqltJaHPUU50eORo5E
ZHU4ZWGCPqKbUGgUUUUAFFFFACHpWppH/IPvf+ukX8nrLPStTSP+Qfe/9dIv5PSY0X/+YPP/ANdo
/wCT1mt96tH/AJg8/wD12j/9Bes1vvUIDb0z/kN2f/XZP5020/5CMP8A10H86dpn/Ias/wDrsn86
Zaf8hKH/AK6D+dD6guhyqdKfTE6U+mIKKKvabo+p6vL5enWUs+OrAYVe/LHgUm0ldglfYo1Na2l1
e3K29nbyzytwEjXcTXTHQvD2hkt4h1T7Xcqf+PGwOeQRwznpwenH1qG58Y3UdubPQbSHSLXp+4GZ
GAJ6ufY//XrP2jl8C/yL5UviY9fCdvpsP2jxPqkVgMEi1hIkmbgHGOgpz+KrHSlaHwrpMdr2+2XI
8yZucg88CuWd3kkMkjs7nqzEkn8TTaPZX+N3/IOe3wk93e3d/cm4vbmW4lP8cjFjUFFFapW2ICii
igAooooAKKKKACiiigBxJ8lRuBG4/L3HTmm04g+Sp2ADJ+b16cU2gAooooAKKKKACpra7ubO4E9p
cSQSDo8bFTUNFAHTp4otdRVYfE2lxXg6faoR5cy5IyeODQ3he11OMzeGtTju+5tZyI5l6nHoeBXM
UqO0bh0ZlYdGU4I/Gr5r/EZ+zt8LsS3VpdWVwYLy3lglHVJFwahrorbxddm3FnrNvDqtrjG2cfOv
To30H/16n/sfw9rbZ0LUTZXLHizvjgEk9FYe3bmjlT+FhzuPxI5air2o6PqekybL+zkhB6ORlW+j
Dg1RqGrblpp6oQ9K1NI/5B97/wBdIv5PWWelamk/8g+8/wCukX8npMpF3/mDT/8AXaP+T1nN1rR/
5g0//XaP+T1nH71C6gza0z/kN2n/AF2T+Yptp/yEoP8AroP50umf8huz/wCuyfzFRwyCK7jlIyFc
MfzofUEcwnStvSvDOr6vGZ7e38u2GS1zOdkYA68nr1qlLo+oQzMsVrLPHk7JYVLqw7Hjp9DVmV/E
01jDZSrqb28K7Y4irbVHoBUSk7e6xpdzY8nwhoD/AOkSya9eIeY4vkgUhu578fUVQ1HxZrF/ALWO
RbG0A2i2tB5a4xjBPU8dulZv2HV/+fG9/wC/bUfYdX/58b3/AL9tUqEb3k7sbk9loVMUVb+w6v8A
8+N7/wB+2o+w6v8A8+N7/wB+2rXmXcmzKlFW/sOr/wDPje/9+2o+w6v/AM+N7/37ajmXcLMqUVb+
w6v/AM+N7/37aj7Dq/8Az43v/ftqOZdwsypRVv7Dq/8Az43v/ftqPsOr/wDPje/9+2o5l3CzKlFW
/sOr/wDPje/9+2o+w6v/AM+N7/37ajmXcLMqUVb+w6v/AM+N7/37aj7Dq/8Az43v/ftqOZdwsypR
Vv7Dq/8Az43v/ftqPsOr/wDPje/9+2o5l3CzKxA8sYDbsnJ7U2rn2PWSgX7HfbQcgeW1J9h1f/nx
vf8Av21HMu4WZUoq39h1f/nxvf8Av21H2HV/+fG9/wC/bUcy7hZlSirf2HV/+fG9/wC/bUfYdX/5
8b3/AL9tRzLuFmVKKt/YdX/58b3/AL9tR9h1f/nxvf8Av21HMu4WZUoq39h1f/nxvf8Av21H2HV/
+fG9/wC/bUcy7hZlSjFW/sOr/wDPje/9+2o+w6v/AM+N7/37ajmXcLMv6d4o1bT4fsxlW7tSNpt7
ob1xjGB3HHYVf2eE9cb920mh3bHhW+eAkkAc9v0rB+w6v/z43v8A37aj7Dq//Pje/wDftqpVOjM3
S6rRlvVvDmqaTD9oniWW0YgLcwtujOScc++Kj0n/AJB17/10i/k9Qtaa00PlNaX7R9kKPt/LpV20
tZrHT5EuV2TTOreWTyqqD19Cd3T2qW03oXFNLUn/AOYNP/11j/k9Zp61o/8AMHn/AOusf8nrNb71
HcZt6Z/yG7P/AK7J/MVWP3j9asaZ/wAhuz/67J/MVWPU0+odAHHSnZPqabRTEOyfU/nRk+p/OkFG
aAHZPqaMn1NIKKAFyfU0uT6n86bRTAdk+poyfU0KCzBV5JOAKseRCW8oSPvzjdgbc/zx70AV8n1N
GT6mg5BIIwRxSUAO3H1NJk+p/OiigBdx9T+dGT6mkooAXcfU0ZPqaSigBST6mjJ9TSUUAKST3P50
ZPqaSigAyfU0ZPqfzpDUsMashkkYhQcYXqTQBHk+p/OjJ9T+dSTRKsYkjZipO0huoNRZoANx9TRk
+ppKKADJ9T+dGT6n86KKQBk+p/OjJ9T+dJ3ozQAhJ9TTD0pxppoAf/zB5/8ArtH/ACes5vvVo/8A
MGn/AOu0f8nrNb71Suozb0z/AJDdn/12T+YqqTyas6X/AMhuz/67J/MVVP3j9afUOgoNLTaXPFMQ
tFIKWgBRQaSigBwozTRS5oAcrFWDKcEHINWftMQfzRE2/Oduflz/AD/Cn6Vo+o61dm2022aZ1Xc2
OAo9z2rTfwT4mjQsdNJx/CJFJ/LNFwMAkliTyTyaSpJ7ee1naG5heKReqOMEVHTAXNJRRQAuaM0l
FIBc0ZpKKYC5opKKACiiigAqWKZURo5FLITng8g1FW9b+DPEl1YxXcWnN5Uo3KWcKceuDSAx5Zla
MRxqVQHcSx5JqGtTUPDet6ZEZbywlWMdXX5lH5VlUXAM0tNozQAZooooAKKTPNBNACGmtSmmnpQB
J/zB5/8ArtH/ACes1vvVpD/kDz/9do/5PWa33qldRm1pf/Ibs/8Arsn8xVY9TVnS/wDkN2f/AF2T
+YqqTyfrT6h0FopB1paYgpc0lFACg0tNoNADq0tE0S71zUBb2+EjXmWZvuxj39/QVnwKklzHHI+x
GcKWxnAJ616ReyWuhtpuj6auyEH7RK38UmBwWPf1/KgDorO1s9D01dN01dka8ySfxSt3LGkaXnrV
RbkSwrIrZDDNNaX3pAVdbtLK+tN97biYR856MB3wa4jxJo9rpU1vJYyPJBOu5Sxziu9/1ziEDO/5
cVxWtSLcafd2yHcLO4IXHYZwaAObozSUUwHUlJRQA6kpM0UALQKSigBTRmkrrfA9hp09xc6hejzH
tBvSJh8vTO4+p9KANTwh4SjhVdY1qIMygNBaOO/ZnH8hXYTXUkrlnYmub0bV5LzzXnfMk0jSAZ7d
APwArUaX3pATtLwRng9R61y134c0e8vJ4lRre42mRPKOA/4VuNLWXrU32Swi1LO1lmWNT6560Aec
sCrsp6gkGkq5q8Yj1mfaMK53j8eapUwDNFJRRYAoooouAhpppTTTQBIP+QPP/wBdo/5PWcfvVof8
wef/AK7R/wAnrPP3jUrqM2dL/wCQ3Z/9dk/mKqn7x+tWdL/5Ddn/ANdk/mKrHqaOodAopBS1QhQa
Wm0UAOopBQTQAvI5HBrsLi4a8vdLuieJbYR5/wBrBGPzFcd2rptHUah4cNtu2zW8hKH0zyP1pAdp
pGntPpAlspA8akhkY8xnuD6Uk0c0RIcAY75rEhuXf97b3MtjqSjD7GwJB647j/JrnNW1HX5Jtkl0
XweqxgGkB2V/qUej6TJqEjgMQUiGeXb0A/rXHaNFJcWN40vJmJznucZNUoNO1HU70NcSyXE+P42y
EHqfQVbvb6OxgGn2D7iow0o7nuaYGRgglT1HFJmkyc5JyfWimA6kzRmkzQA6kzRmgGgBTSCgmigA
Jrc8MXLR6hdWwOBcW7qPqBmsI1Z0+4NpqtvcD+Bxn6d6AOs0GOKQ26SS+UyyNGrk4AbJIB+oNddd
afeW/wB9B+dco0SWN9I7R+bZXH+sUc7fRqbf3mrW1kF07VZJbXHyK4EgA9jSA3wrtKI/4icADk1y
Hi3VBe6jBpFq4dLd/nKHI3k9M98ViPca3PJIrXksaP8AfIOwEVesdOj023Go3g2RrzErDBkPrj0o
ANfh2tBN6rsP4VjVYvL6a9m3OSEH3V9Kr0wCim96XNFgDPNBNJRQAhpp6U401ulAEn/MIn/67R/y
es1vvVo/8wef/rtH/J6zm+9UrqM2dL/5Ddn/ANdk/mKrH7x+tWdL/wCQ3Z/9dk/mKqnqfrR1DoA6
0uaSiqEKKWmilzQAtFIKWgAqxa313YuWtpdm7qMZBqvRQBtx+I94C39lHKB3FXI9Q0GfBaBi39yS
ZgPyrmKTAPUUWA6DU9dIgNhp6RwRH7whGB+fesEcd80gAFFFgHUUmaSgB1FJQOtAC0UnagGgBaKQ
0CgBaOoptLmiwGnB4g1GABXZZl9GHNXYtb0yY/6VZNEx6tGxXP5Vzxo/CiwHVjUdHtojcW1rAzDk
PIxkYH6Guev9QudSuzNcOT6AnpVTaM9KWgAoooouAUUlFAC0HpTaM0ABNNPSlNNPSgCX/mDXH/Xa
P+T1nH71aH/MHuP+u0f8nrOPWpXUbNnS/wDkOWf/AF2T+YqsTyas6X/yHLP/AK7p/MVUP3j9aOod
BQaWm0uaYhaKQUtABS5pKKYCigmkopAb+q6FbWHhjTdQiv7ea4mB+0wJMrNGTyvAOenB96Zo9nBf
aVcwAW32sXMDqZpFQiL5g+CxAx93IrDAA7Cg89eaz9nLls5a/wDBHc7I3Hhm3tLuaS3tZopL+5VI
0gDO0W0bArZBjGTkHmuPHTmkpKKdLkvrcG7jqKM0ma1ELRRSUXAWiikouAtFFFFwCtrwymgy6w0P
iFH+zNExWRJCm1gM9uuQCPrisTNGeKiceaLjewIn3QSajujj8uBpQVjY52ru6E9+K63UrfQhrEQv
YtOt4jqRRBZuMPa8/M+0kDnbzwcE1xZNIMAccVM6Tk1Z2Gmdd5GnLd6empW+mQXE80sMiWzKY1iZ
dqSNgkAhjkHOcDJqe7g8OxmzNutk2+8hs3G4HCxMfMkPPRwV5781xXHYUcelZ/V3de8x3Oi8QRaQ
NLgutMECme6lZokILRABRsP+zuBK+xrns0lFa04ckbXuJsKKKKsQUUmaDQAhpG6UGmnpQBN/zBrj
/rtH/J6zmPzVoD/kDXH/AF2j/k9ZzfepLqUbOln/AIndn/12T+Yqqepqzpf/ACHLP/run8xVUnk/
WjqLoLRSClpiCjNFFACijNJRQA7NFNozTAdRSZ4ozSAWiikzQAtFFGaYBRRRQAZooooAKKKKACii
igAopKXtSAKKQnmjNABmlptLmgAzzQTSUUAFFFFACGmmlNNJoAmH/IGuP+u0f8nrOPWtAH/iTXH/
AF2j/k9Zx61IzUsplt9St53ztjkVjj0B5pbm2ltrhkdSRnKuBlXHYg9xVRHDdTzVqG9vLePZBdzx
L/dSQgU/QCHB9D+VLg+h/KrI1TUv+ghdf9/Wpf7U1P8A6CF1/wB/TRqGhVAOeh/Kl59D+VWf7U1P
/oIXX/f00f2pqf8A0ELr/v6aNQ0KwB9D+VGD6GrP9qal/wBBC6/7+mj+1NS/6CF1/wB/TRqGhWwf
Q/lRg+h/KrX9qal/0ELr/v6f8aP7U1L/AKCF1/39NGoaFXB9D+VLg+h/KrP9qal/0ELr/v6aP7U1
L/oIXX/f1qNQ0K3PofyowfQ/lVr+1NT/AOghdf8Af00n9qan/wBBC6/7+NRqGhW59D+VGD6H8qtf
2pqf/QQuv+/po/tTU/8AoIXX/f00ahoVufQ/lSYPoatf2pqf/QQuv+/po/tTU/8AoIXX/f00ahoV
ufQ/lSYPoatf2pqf/QQuv+/po/tTU/8AoIXX/f00ahoVTn0P5UDPofyq1/amp/8AQQuv+/po/tTU
/wDoIXX/AH9NGoaFU59D+VHPofyq1/amp/8AQQuv+/po/tTU/wDoIXX/AH9NGoaFXB9D+VGD6H8q
tf2pqf8A0ELr/v6aP7U1L/oIXX/f00XYaFTB9D+VGD6H8qtf2pqX/QQuv+/rUf2pqX/QQuf+/po1
DQq4PoaMH0P5VZ/tTUv+ghdf9/Wpf7U1L/oIXX/f0/40ahoVcH0NGD6GrP8Aamp/9BC6/wC/po/t
TUv+ghdf9/TRqGhV5z0NBz6H8qtf2pqf/QQuv+/po/tTU/8AoIXX/f00ahoUyD6H8qQg46H8qtnV
NT/6CF1/39NNOp6kf+Yhc/8Af00ahoMlRrfSSkoKvNIrqh4O1QRnHoSePpWaetWJXZ2MkjlmPVmO
SfxqozEt8vSgLn//2QplbmRzdHJlYW0KZW5kb2JqCjggMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURl
Y29kZQovTGVuZ3RoIDY5MTk+PiBzdHJlYW0KeJztXVuvHDdyfp9f0Y9JgFAsksULIBiQjiRvgDiA
vQI2r17F62wgebOODeTnB+zpCznd32lWT5+ZI0ULY33cPc1LsVi3r1hUxqb+f53udPfPqvjP6Egl
Sil2Hz6d/n4iz8ob7oitIsOdIZeU52g6a8go7zx3v/50+tM/db+c/n46/ya3ef7r8usPn04qMnUq
xGg65V2g7odvu8WzX38+vfjWdj//z+nFH0z38uWL7x7+5U2nu2++ef3m4aQ7p0PnY+wo9/2Xk0ps
UqeSDbZTSZu+zctnv/58evvdw+nF+z9MDdLcIHFHmjrD5xYvf2mGX+bf9L9lD39rh98aDv1vnZ3b
pU65/M8P33bjn9O43kwtuHlcTvcTnb+n6XMCX/P0tedQfT2QOGqbOhVN4J5Qi4crbfqpzZCobjNG
bzsVk6NM5xTPC3r5cGrzxz9//GlqNswTtalfgGFFezrnR+zHRz05berJOTzSXWa/y888Lz7zXH/G
Olx+1j+qP8uP6s8iLT7Ljy4+i1R/5vP7+rP+Uf1ZflR/tuzNL3vzl70FYy8/6x/Vn+VH9WdLSoYl
JcMlJTM7XH6WFoPMj6rPIi1I0j+qP8uP6s+WvcVlb/Gyt7ScW1rOLdVzU6Q5dYrIhk6RtbZn7MXD
kbH/7W+//PG3X3//8NvE3HFg7tfvTy/euc4kZW33Pu/hXujmf1ndvf90eqm15W+69/91MlYZl2Ky
ne7e/0f3Umv30L8grQIl5hjmN/78JirNxGl6zubclFaR2NnN37vX59+TYsfB0/wijg0xB+/nlmwY
X/hgjPHTC/JjUzpYSvML87Z/8fb9SVmXOmUzHyln+UzUy2eYpqmkKXdk1Flz+QvCchgJq0f6+aSZ
KV7SKSiOOiSep8c0vIhstSumB7/Qtn9hVbLRm2TmL86UcipyNI6Lzl+NwyJrk6Ow7CSSjj7MnZAe
2nKBtI1FW3b8wjM5Ey95xyrnDBtN28MaeMSrSMYZGy6ZZEkTPPWxKcfsglvw27IpOFyXhuGSc+S5
YRpx6MIbSza6+YvzNmOlk6NkuGEacKF2UFdMROvB0g5bMCj20SeeOzfj1KOJ0ZmiqZFLXKCYbAPz
Ojf2kUxMzNsbxAUwXEzeYXsapX1Kwbdsz+oTT7y+7D6m9QGbYk/hpYJzLzjI6FCM92H4wloTNFpc
TjMDmTNrJeU1sS7n8a7gLMtuneWqFyXhydhtkpSj4hTn4YYEhgu/cFx0HgrOkpPEvQLz4FisIIdC
mrwdxEyw1pm03rcvJBmlsaVordax4cUr8GKLhm/fb+qp4AY9xakYr7VmfQWbZBmWvFBiiVUh3NAU
EBUJfWEn2+Bai4t0o3lAmmvDKyqvkyWw1SplhFQkJKJcqcI1h2KfPCD7YHnF7H5bzWZ7Be+puGHf
eLQPYN9gno5gGjuMA/FOqwRcqSGxTkWaqNISZR94uHDmyILETUHqiokIjQbcBzaexfKqUl5V74ix
dthLcq7GZhFUhKWU0YXMqLZt+QVW6C0TYV3YH7CpaqcH78AaEq0ro5gFtYwZgTNj0/qY2ow+uXKG
S/4OTOJaD6Q0B6sZUqmKXrcaJmTME1gm8j2FhJzc+8LLDvtAE5TLMtgU7hwy48NAXfYucCwCBMjC
gsM1IxE9O+M9YKCSVnjm0Dg4UCpeEU1pD9ncM5pyC3kyBQIoJWdNg8l7i3ARjWwSozWRgdSvfMWm
8ETp7cvDE220ahO9QBtVpCpHCydOPJOq9kcLXqi08F1p2Lg5i92MQiyDrx8UBXaO/frucK6BhtX6
adcQKoJNwRWvJx7MwmBpUcM2jWoYmwEbmmLFN0LShN6MA+s97H/988fZtx7B0tiRp+7TKagzZpxR
XlLGM6XYBZVcMmyof8hGW526oKILvarKD4Nny92HU1DBeeNdR94oTdoG34UcCwsupv6hMd6z64Jy
5AxZ0z/Mf/df57c9QuVN/5XtQt9Mxhzzs9y6853vO/T+/DAPxMXuw8n3g7Px/DgP2rrO52mYDI70
D1NKkTvfkbfdhxOrYF2IwzCGl6xcSGPjQyusjHXe2rpDp1JMPrNaMTinQl4Y44tZOMWRQ8ZPi+k6
ZVM0LvmSME4ZtsE6X5LQKWJjnK6J7ZRmHVxP7Wld7LCCsVzB/hfdh1P5Up+nHrqyGX2eetWh7qdO
qe9xGhynPHcOsSumwamfezldTue/zwOeKMOp/ypDvzMNOfXtG1uQm1M/FBv61RoXhlM/aKauWEFO
Xd9yzwnTouenZ74Ivvxw4CH2dR8Dv1lfDqdgzHngBQuXkyzYfSTHvCtmqpX7p6BwudfGxSg35bRq
cVjS/xyTFVYiZ6YGK4FAoqg8+3NixyCXzFn65FklZ2lhVjtlXKAQaCEXSTnns1m2lGQppEhlgOIs
yaLSwSddCHge4142sE60UHlOWbLBLjC8qJgMUymTqRJ9KySyTcHFmJS2VJEIqkb9elQd1mlXWBEV
NGCvcYfkHok82nUoRnacSYn1oti7GZg8KsN5PxcYjh9eeCbPBZNjgA75XDYNTbngDRVwEIT09ANg
n0GNO0XBcWiZ4IFh1B0uInSOW1C4tijj8/d6oCl/pFv3+boqUmdhK7q5aXzPui6OoTAYLJaHkI7E
0CHwNMIv1huyviWKA6PhUAzIkx3kEVAIs0DqyuNXx+EAOOUIy5rXoBN5TM/GwXTQPpExC1NJQMUd
6A/kankfzzOrCYYg18UTFmfl9KqMDZj8IXbzMbNDldAU/ZAnCZWwExLkTYKkCkXBdJ/SOgihRcLA
ZY2gczg9OW0HTLhdIRmtt4NCx2Wn7UDSxeJ3WDKnoqFgqSUi3rRk1aigcIK0gl8gGF/u6n1uhunT
e1sP6c3I1TZSinFuC2YX7bCXD9TSmIwWjffMpEQ56sNkizfIqdthNyEkXS4g2yxfjayKpmTMHZbv
dYAgzC6o/YXSis7RtiM8krZ1gjkd901huM4WWFlygeqjMbF/B+A86ZjgjdEFT+xIQhbrkgPp/FWX
tBsWWAI/U40RwXj3qJIvJTcARpFuwED6LTRGEF/j8cKAbQ0+VLirm3DXDC6WuKux7oxdFbBrfpYR
LFOgRvnZAnU1lnv4qgRd87MeWywAq/xsgbnmh5eYa36W2+YCcs3P8ihshbjmpz1WWgCu/bMebvSd
sb7CW+d3E6o3NzHBf2VfM1A4j2pGFOfRz+BjMc0ZpJzpMaOZM91m4LMk8AyRzksxY6nzkvXvK5zV
WNtP2XdlG7afsq16s3nOXKOsxpoeLyxB1vzsAmTNj/LfocJY89P8kelKypm+cSpJbPpRmBJgzQ/7
4Xblipl+HU2Fr/ZPJ3x1/m6GV8sOZnR1HknJgeOIS1ad51YytbmAVmdSlXukJ6qvcNWZ+uWmG1cp
Div4GKzKMljV2DjCqrMFG3QWoJcW9xJXdQ/oxVnoRRV9cp4WNskjmKdvwjzZ9ccnQjmBr6DnZw96
gvUw74bRJm2pyD+FyKYJQ0PsqE88mV58XsjmF39ABHOuPFf3OR7/lUcYjoSFniVAC23YAnhqA2jN
62GXWwpkY0PIBceOprAA0ktBqFfZ30GvRuW09aQXzLHIShpAO9JKe7LZyJuIZ7dIEZtUdMimTq+h
J1Icf7jrkVGmpgVLmWSfw4INKo20MpEpLkNGKwlmMO1tM/XMtJ1rpRCyaWpj0yI3IZlNRyagzrqv
5fb1tOOyd5QRAvG3xjIMoSW7RA49bh0xE+CFt1DxB07wqUJ0VhedH53nJYjjBzvG8aHDsiMqL4Z+
sVckjp3eolzKjjwzeSYU9EAOLH/0hegYDItCpwy6+uXhJltYgM8zBUwe5NihlJrULsSvq3QreNwc
Ho/fI5jwG3mOFmStppTSaiaoOhA+zy8/SQgrEEHvdgORFiiTpLcSdHeYMbitJwLGr8wCRqaoPKhz
YMkh2nRtqLFkTzbyhpI96GjFgVbWnuiueC13mPxyFtuxJcSpInc1iHeoD3Ey+zNFAQ7MKZHHa/c4
rMeVfMBqu6SJBuVu2orO3aQO36uxKe2pzJKTl9pBX+AEaqiWYO49Yri71h6pggHOg+FqZBFVJQuR
ZYlpdSC3b9VKaSgYkAvkDbnhNzjStyMJGybhiYNZ4tJ9O9wfcRQAHgiVo4o79LB8uGnoPMUYqmrR
YlRxRz2648KqtzA0PrPKQLPp/f3pe8FNDt0vJ/JJn39rglbRWhu6T8VTn1RI5EP3cXzYl7XIC0lM
uUBGIqVzjkzuNA8snZ/1hYfJW+XIcswJTOSTUcGmc8EQG3rlSD5ZlZw911Bgn2yuseATK9Z9oYio
tPbcZ+uQT6EPdORy7so5G/pqGimqGPqLGnL2UnK5KEjQWiXqW805Un2G2odThpVUYrY9Zdj11yFQ
0Kx0JDeRi4IOyqS+SP1wmcXJmBRV6gszDM8+nozVpMjnNkZCW22VSc6UHRirWVnrTT0YY3WuZRBS
OXBjdVIUtSunmDWaCs66mhzGZtWgz9UsRtJlllFckdhYcsqyr1fDWGJlNKVi4fpn3rhYrvDwsOSF
4esLtvl4Kr43wSrtztlqU0cmsMoLTsWYTAjKEFE8t3oevAl9kQ2dKTpN0kRSmpndRBCTHxrlKbqB
oiPxTHSKYj5aX5DZRFY2cgbN5iUx0avcyfn7cfVMDEqH0KfgTYucH7qU8o0YMzfkh3zmrZFpzo8+
ngrOmj8teHDupODXYjwFa89DLzbBPMliw5QEKTbXTLxiGw5kpjBtWTctiD1/P27uYelc3tOTGJgX
eU2M5HS5P/V3xXjDSmvd4xHZeCHrchWP8qszFT+ddP+TH77tzn/Mt8P0QYV3f/3591/nO0XMWMrk
xb/77s3fhNKv/R4bly84yJxBndLGnu9SWTy8GOtKAMReIONeeT4nhF5YdmnKDRxucsiFgGzUepFq
0WPMVtvlqRsilRNBaVmiM6jkDVUltEf7Kj/2ZQFN2MtgA7AKOtkV0+uIIs/GXRCMVDDn3MySYH4I
DuYbPSqyZXuxX5qL6eR7MXSqKEPDC+tMqCgThml6TTEuScYqhFQ7NaiPgWKPBMguU0jXp0s6qHq6
g3mcMh/6cixzlR0dog+LAPJyvoOHHJWNkSkt3NpHRu+bRm+8VcnHUI3/1cjlyXjStDCSVsYJZ4YW
bMrv0LniUFyEb5zS5LOrck1TAVAPM8Vo7CUXkqFFHOoRel8mRm1sjilPxI6bw7l8zLKF2IhCbvQp
dIq2adtA0g25wqwsc7SL1L+VDQj3sgWLAPuW7+U5FBCNJ1oe/Hhk3aJs3aaSJHacF8cYkm5YHki7
ySlJzrNfOiVLFoC0o6nGisr5+l35/1ncLx4+Iu4vr/zZkH8jZcZTxElFStquHc9xzNEUXtl0uvjy
xeQSBsOaaaWUNCcX9ZIPQzaPQqlsYFPDOaOnHe64wqS5zKTjKd/yau1sL1PVNgX+zMrjfCjXCk8r
AUxngiFekZNGpxCWR21f/PG/f/zl5csXrz789vuPH9//9L+/df/wl7/+Y/fNN10e4iWByL4eCnN+
95DDLpGcXQ0zUkjerERe18m65A68QGOIwaF6pYY5Zp9ws49pN2cbbTXEcEnNKXq0YE00XDwqQn1I
WRMu8QjcknLELpYpYGJawd0K54GHBeaB9/14HIYDJXIrqdmLfY8Ewo51ko52srCyi+nDSoZV+4oj
okPOxbwOR5VGlWaZygvpsOR4mJcjprSCcOR5+LAS3rx8MSEcjj0Rr4S6nQkUuaWp8SiOjjppsxJ0
zStrIljy6sWkNS5FzIYwXY6q3oJpDXrNa6uLM0IH9g5nWLEJRUBe64HE4LQSXM37Q4cVHP6yKdj5
lhIrsJ1NlTlFAiZwf0FOuCOkcvaZ6io4qgew47GMj+I+4MzfgZnj5UDD3SGBxdaGXJjD7Yv7eCWm
FWKfK2VHNarpSJlhLlOIJhuPvTZm6fStsA+0QzZznyyJnD427uJSU1LeE5u0SPZa8fqmm1+u9sis
EXlk87CnEhb38K+wOYVGhYc7Sezr3aXLotJbsn+mphnDs7n8QnArCO1iA0Gj9cD9DjUS7Byu8Wj0
5FkYvwLXXzYlnyCcxxBX8SrqmJJeSae8h3aDTLzDvdjgbiJFlklT4RU8gLbuqmGe6UqJnbQdjuBe
ybWxtlf6PVMJo9x7ed63GlZVe60aVnmJADbZoV0BbXmxLyi3/it+r+LSTQKoagqOyoGZV4as88D6
5GWCo8D1YLdItW837G6gfnBQAVl8ck2GTUEoV5D4qDZXU8jtwCAptHV32NOHBZggL8gtPnlIEfp1
UI2hkLDcS9tBdLQ7cKBa7m3KN7NYzFZ9lBJ7KPaSs1VyKGUlnXERkSqX3MaVlMnHrM8QQ4tgRjIe
j6opUtIUwiosFJNSmRNabv9S+DdFqqqZVzvNxgZlXCl2Rw02AlStbetRNYVotbxlbVO7TXD489Ru
R+Itx8XJoLiRa2no8u2Y4D3Dk3K93gQWtM28BAtiWZrkriE3HCfDNttxvc+1W3NeBnPD3IeImURZ
QoUM4ZAm16NUZFgMIlAJinMoaqEuwfoKyjjkph3oQrXJ0UNAmg2Oq+ZROBye9Er63cIbK8UMu8cO
RG8qsrm8BtxDkO/xRhWjxWJRux0zl2V/8gSVPdNEqalwyvVheZaF5UfKfE2Uuk+i1GVp1c09PbPy
4YlSBzjPOGtDnlwjD/t8Nfa+GntXLPqBMSQo6MTKE/Gb3HvCOTRlVDSklfpFCyusdPasaXH1N/zz
pVWMh9uUTHDrNChIxCrAunoJzcIkr/aN94AmpZ1ZwF91Ztg9Y0sVZFUhPWLEwRNfVop7ynQVee6o
OMKNRAqUy4jr5driwETQ40aL5ZkYoIALXoaSDa0V1Pk8FKsdC9VyyLc+NGAX8swsrKIPS3rGsUT5
NCBM1wR2IE2FAyKVgIFCVhy/gWEBrBOwGoHkhXtQHHZvitNUgag2aXyntGeJRppPlI4XG1wesbxF
gPue+7ct0vlUE79uxz+RpwDTd3acIZFnqsghGDnWfdgpp2AHXrhfBGdltCi57Uj3HrpC8kwjBJrj
8LI4MxP2IQ+sb4OHnijw2nXJl07HjjMZSC7IZw5fQGe2EnwOOcxtp1Gm4HizqnIX90k9M3P2znEi
qaiTt4RnLvZt9hx4FDvGWxrGquCor6ZzIR4fQWxkJQn8BF3N909RDLysgr5SeQCWJEAlGGClBXlJ
gqmQsCEd8+18V4wKvoAzF8/jpuUNrKy8gZ+hDljEBKJ2EzgXmMJiXx2CtMlKEsyz+VIOwOyYxxao
fASk5qS1B+aVeabqEYJUcvD+mR6S+9yOdYgP4By4g+X55Uey3GYOdLbgQ3m9DERrxOAZHi48I9YU
sqv2rTizs80chCnCpc1fyZ9ALX4e8hKulD9NOUzY24EvmlzfMlJaLS0hc7fyj2D89joBcGCpgCqC
Kt61mBkg7kFgHlu53AInM8wI3RuwhbD7j+0CFKA6DHDDkll8qkOOhmF0Xy4Dj1MLcq900/1zskPu
YTpgBss1jhDYoioj9GjGQtrexmRp4f0d4RM42aH4aZqPZN8deOzzrml5z/LgvZMevJ8ZcyiVKNjT
2HaCUXi54Xbcycdb2Jn3rQtyz0pn1fHoxsPZh6k2+dnH4wqayVNK5Vx1HcZRLaw8y64JQYJGWFvp
MHltK7HtizMRECSzw9OTA14oCe1A5GXHiRixT9WWqnyIWyOx4TmM18bIIZkrKyuUQkUsmHdklcnr
ZD1RJm7TQesd6fNNZ66eTWAJe1tQ54qTxORRreE6Vq+sj8bpFnwO8PS2hyQ70hSmgrlmuiCIQnR6
RYJf1kHH+NGUl3u9JyQ7hzRP5ys68rToiPTAUcFoX9ERgakJRQpU16OsCdFb50GezRMx/peCs2Cy
p+GLRMlp2zKPA9PsblCOdEdJCrkJtJFs6lXyli0Vxb7EaXO4PBiMoJfx5ir9GpXCeiSZuskBbgrs
Y0gDllxpijhHJOOqROerIs6Nud9Nsm/1yPTibFEp+8LCZ37EapKlFUUdN286gbeuwNtG4AlxmJ0i
vmIH5bOIE5Qcox5gwo943rgpmB31PBKUnCxBKU63rEJuwrwB2cyCBcLVA8zwwkStk274YnAZ8oWB
+Q7Lhpw6fEnRxmVLh/gSskyreVnkBhKWm/JI9XEwBWvh/VkNnDmVD0jJ+lTEEE0EzGHtxvZhavMt
UigGKM+N3VGbSpwBK8/9vUGdyOdZ+ODA84AHJkmJM4KwSDguI+jr9TYLNOiJYo7XlTfAdqr8dhRY
i7KYYGOlLpQKtaNMmPyM6waLClCG6NLmWX6x6Hie+x3CEvJMqB0l9aU3leHK7nKk/BZVGsTHbZ7n
NST3xdpukOtwpdorr5SS1zPBwLBY7R2JSjfFmUpZvpU+8IhZbtq82nz5uO4dqElAQ0fRvBvGr10i
b2caWTMIYu+C9kX5QuOGpohj8EtH5JHxtyVpeWdVyJX4ivHfIlo6gzPNCtD7LQf1SMj1C3cODgRv
24LSFcqH4ts7jogcd3/o55QPJi9gIT8UvONw02Y1ombwZ8cpWyhqmgIcZdqt/IbLytZrSlO7RQ0Y
+VmaNlsPnqV5qssyEYx0i1Ht0FQT+A9lyg7j9biIGM6XOlONlfHGRz2/2ESUWJaHk/Ti8OizOqi+
Axxwwzy0T86Zgq9QweMdANgNzmKwLANpXsgvBjWQpvoUvDyK20j5XsF5fabjOBQNm2InwmrEMInZ
Tr4FeY4FBm8mLaedNQWkJC/fh21DKDhgIEl8eetxNSHlp1iPy3bBuloeFLrndSo7JijHesSlx468
kWJHiSqU0Te4916xiZEd2M26yM6piuCVZsCVu7lKmm+JpeMNUllVxQaxoYyNwrq41/FPU+JMG/+A
ur+P5O1JC//uydur7n48rvBvmm66vUnwVl5DSZxmf6T0eJ5Zm+JLTz+D+g1t+II8nCD2haAjBml4
T144sNT0dXUSmrZ/mwatjuiVhnIZB287otfUVGVzc+FFVTZ3FWtvsbm9BlrapPKo0jsw3Ftgy88T
0m/THpXOhXiWPCSTHNVV0aIiZ1wonWjppjvwiDR0EOUXB8pBzh3DPffBynsbYgCM1OQ5whd3Bclv
cor//6va+7wSpHYUxoYUEYf8DzwmgZ06WA8evdhxtuHAkL/8NuIyQceklnk0neKXi5hDFL5E600n
0+V3Xwwh8GWg4b6F++Ve63FVpJ6+epY8XLoDQJVfyI7OWM6w0Pen7/uA+v8BLFog0AplbmRzdHJl
YW0KZW5kb2JqCjEwIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xXIDEKL01MIDQK
L1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTEgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMg
MAovTEogMAovTFcgMi41Ci9NTCA0Ci9TQSB0cnVlCi9CTSAvTm9ybWFsPj4KZW5kb2JqCjEyIDAg
b2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxNDY0Mj4+IHN0cmVhbQp4nO19Xa/m
tpHm/fkVupxZYGhWkcUPwDDgbruzC2wGyMTAXme8cWYW7eyMNwHm5y+KksiipOpX1FGf0zZOECR9
qFciWfyqep6qokGXy38mO9npn4z4M3kwGXJO048/P/3nEwQyAWkCcgaQJgSfTaCEk0NAE3yg6Zc/
P/2v/zb99ek/n+bf8Dfnf61v/5OzAQ3xJ2GCyfjpX343Lf/65S9PX/3OTX/5f09f/fDd9PXXX/3+
/f/4brLTN9+8++79k50AMk0hpQlLTT89mZSCm0zKHiaTbU78sX3hL395+v7375+++uFP//rxz/W7
0L5rMU9guRXls+WfpYzCWoYU5zLv6u+4RWh3b5ayzZtctnkz+/2bXLZ9M/vNm3hQJx7Uibs6MeD+
TS7bvhlQvmkSwWRiSjiZ4CPMUt6UrUL+71gljE3CzsYycssXt7907ZfRk/ylAUt5MgAuTgacc6Xy
XeFa+z//37/+8W+//P3Hv9VP++XT7354+uqDnwBMRJ7gNP3w0xPMsx6mYAKVyW19mH74+elra138
Zvrh/zwF4x0lG9xkpx/+9/S1tYTlQTKWbIYU2gNYHjiP0WOuD3wqD77/4clgCHGS/8vd2RXq3SHZ
HdK6AzaaTXfAlzZE44kSUqqNA3fbAzs/cCYiWYImAJpl6Q1ln6yQzCLLaCDkiI4efwro8/djvIP4
bhn6xJuUja2D39Whf+5MDqeGHoMzOaTYDT6GpXmQkJDElKV1YIJFDP7xwFBYlgVY8ugel6sfyssL
2RFADtvVEg3aHGNM+8YmiDlgODHv6kC6FCjHx63y75dPIVHyHraLOxqPEUGKUJvbAEqr9FmkDpMq
xOFW6dId/pTaD0+K2NXK/QdN7GrPvy0PsuHfYzjRqmVDJwOBwNozdWgiUfuhi0SdV8q60ee08oJ/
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
/+oxisL9RrJlNf748MdLZuP/ANGjEA4KZW5kc3RyZWFtCmVuZG9iagoyIDAgb2JqCjw8L1R5cGUg
L1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAv
SW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSPj4KL1hPYmplY3QgPDwvWDYgNiAwIFI+Pgov
Rm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4
NDEuOTE5OThdCi9Db250ZW50cyA4IDAgUgovU3RydWN0UGFyZW50cyAwCi9UYWJzIC9TCi9QYXJl
bnQgMTUgMCBSPj4KZW5kb2JqCjkgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1By
b2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwv
RzMgMyAwIFIKL0cxMCAxMCAwIFIKL0cxMSAxMSAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUg
NSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAx
MiAwIFIKL1N0cnVjdFBhcmVudHMgMQovVGFicyAvUwovUGFyZW50IDE1IDAgUj4+CmVuZG9iagox
MyAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAv
SW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Gb250IDw8
L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5
OF0KL0NvbnRlbnRzIDE0IDAgUgovU3RydWN0UGFyZW50cyAyCi9UYWJzIC9TCi9QYXJlbnQgMTUg
MCBSPj4KZW5kb2JqCjE1IDAgb2JqCjw8L1R5cGUgL1BhZ2VzCi9Db3VudCAzCi9LaWRzIFsyIDAg
UiA5IDAgUiAxMyAwIFJdPj4KZW5kb2JqCjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxOCAwIFIKL1BnIDIgMCBSCi9LIDg+PgplbmRvYmoKMTggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvSDEKL1AgMTcgMCBSCi9LIDE5IDAgUj4+CmVuZG9iagoyMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyAyIDAg
UgovSyA5Pj4KZW5kb2JqCjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNyAwIFIKL0sgMjEgMCBSPj4KZW5kb2JqCjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDIgMCBSCi9LIDEwPj4KZW5kb2JqCjIyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDIzIDAgUj4+CmVuZG9i
agoyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjUgMCBSCi9QZyAyIDAg
UgovSyAxMT4+CmVuZG9iagoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjUgMCBSCi9QZyAyIDAgUgovSyAxMj4+CmVuZG9iagoyOCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUgMCBSCi9QZyAyIDAgUgovSyAxMz4+CmVuZG9i
agoyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNCAwIFIKL0sgWzI2IDAg
UiAyNyAwIFIgMjggMCBSXT4+CmVuZG9iagozMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyAxND4+CmVuZG9iagozMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyAxNT4+CmVu
ZG9iagozMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkgMCBS
Ci9QZyAyIDAgUgovSyAxNj4+CmVuZG9iagozMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyAxNz4+CmVuZG9iagozNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyAx
OD4+CmVuZG9iagozNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjkgMCBSCi9QZyAyIDAgUgovSyAxOT4+CmVuZG9iagozNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyAyMD4+CmVuZG9iagoyOSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNCAwIFIKL0sgWzMwIDAgUiAzMSAw
IFIgMzIgMCBSIDMzIDAgUiAzNCAwIFIgMzUgMCBSIDM2IDAgUl0+PgplbmRvYmoKMjQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAxNyAwIFIKL0sgWzI1IDAgUiAyOSAwIFJdCi9B
IFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjM4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNyAwIFIKL1BnIDIgMCBSCi9LIDIx
Pj4KZW5kb2JqCjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9L
IDM4IDAgUj4+CmVuZG9iagozOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUK
L0FsdCAoUmljb2NoZVQzSyBwZWRhbCkKL1AgMTcgMCBSCi9QZyAyIDAgUgovSyAyMj4+CmVuZG9i
ago0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAgMCBSCi9Q
ZyAyIDAgUgovSyAyMz4+CmVuZG9iago0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9I
MgovUCAxNyAwIFIKL1BnIDIgMCBSCi9LIFswIDQxIDAgUl0+PgplbmRvYmoKNDUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0IDAgUgovUGcgMiAwIFIKL0sgMjQ+
PgplbmRvYmoKNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNDMgMCBSCi9Q
ZyAyIDAgUgovSyBbMSA0NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9k
ZTAwMDAwMDM4KT4+CmVuZG9iago0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDYgMCBSCi9QZyAyIDAgUgovSyAyNT4+CmVuZG9iago0NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0MyAwIFIKL1BnIDIgMCBSCi9LIFsyIDQ3IDAgUl0KL0Eg
Wzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDApPj4KZW5kb2JqCjQ5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OCAwIFIKL1BnIDIgMCBS
Ci9LIDI2Pj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDQz
IDAgUgovUGcgMiAwIFIKL0sgWzMgNDkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDA0Mik+PgplbmRvYmoKNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDIgMCBSCi9LIFs0NCAwIFIgNDYgMCBSIDQ4IDAgUl0+PgplbmRvYmoKNTIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxIDAgUgovUGcgMiAwIFIK
L0sgMjc+PgplbmRvYmoKNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTAg
MCBSCi9QZyAyIDAgUgovSyBbNCA1MiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDM+Pl0+PgplbmRvYmoKNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1Ag
NDIgMCBSCi9LIDUxIDAgUj4+CmVuZG9iago1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNTQgMCBSCi9QZyAyIDAgUgovSyAyOD4+CmVuZG9iago1NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MyAwIFIKL0sgNTUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU2IDAgUgovUGcgMiAwIFIKL0sgMjk+PgplbmRvYmoK
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTMgMCBSCi9LIDU3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjU5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1OCAwIFIKL1BnIDIgMCBSCi9LIDMw
Pj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUzIDAgUgov
SyA1OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzU0IDAgUiA1
NiAwIFIgNTggMCBSXT4+CmVuZG9iago2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNjEgMCBSCi9QZyAyIDAgUgovSyAzMT4+CmVuZG9iago2MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MCAwIFIKL0sgNjIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDYzIDAgUgovUGcgMiAwIFIKL0sgMzI+PgplbmRvYmoKNjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjAgMCBSCi9LIDY0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NSAwIFIKL1BnIDIgMCBSCi9LIDMzPj4K
ZW5kb2JqCjY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYwIDAgUgovSyA2
NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzYxIDAgUiA2MyAw
IFIgNjUgMCBSXT4+CmVuZG9iago2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNjggMCBSCi9QZyAyIDAgUgovSyAzND4+CmVuZG9iago2OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2NyAwIFIKL0sgNjkgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDcwIDAgUgovUGcgMiAwIFIKL0sgMzU+PgplbmRvYmoKNzAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjcgMCBSCi9LIDcxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjczIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MiAwIFIKL1BnIDIgMCBSCi9LIDM2Pj4KZW5k
b2JqCjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDY3IDAgUgovSyA3MyAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzY4IDAgUiA3MCAwIFIg
NzIgMCBSXT4+CmVuZG9iago3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNzUgMCBSCi9QZyAyIDAgUgovSyAzNz4+CmVuZG9iago3NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA3NCAwIFIKL1BnIDIgMCBSCi9LIFs1IDc2IDAgUl0KL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago3NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgNzUgMCBSPj4KZW5kb2JqCjc5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3OCAwIFIKL1BnIDIgMCBSCi9L
IDM4Pj4KZW5kb2JqCjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAg
UgovSyA3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODAgMCBSCi9Q
ZyAyIDAgUgovSyAzOT4+CmVuZG9iago4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA3NyAwIFIKL0sgODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDgyIDAgUgovUGcgMiAwIFIKL0sgNDA+PgplbmRvYmoKODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDQyIDAgUgovSyBbNzggMCBSIDgwIDAgUiA4MiAwIFJdPj4KZW5kb2JqCjg2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4NSAwIFIKL1BnIDIgMCBSCi9LIDQx
Pj4KZW5kb2JqCjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg0IDAgUgov
SyA4NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODcgMCBSCi9QZyAy
IDAgUgovSyA0Mj4+CmVuZG9iago4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA4NCAwIFIKL0sgODggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg5
IDAgUgovUGcgMiAwIFIKL0sgNDM+PgplbmRvYmoKODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgODQgMCBSCi9LIDkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9Q
IDQyIDAgUgovSyBbODUgMCBSIDg3IDAgUiA4OSAwIFJdPj4KZW5kb2JqCjkzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MiAwIFIKL1BnIDIgMCBSCi9LIDQ0Pj4K
ZW5kb2JqCjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDkxIDAgUgovSyA5
MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTQgMCBSCi9QZyAyIDAg
UgovSyA0NT4+CmVuZG9iago5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5
MSAwIFIKL0sgOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk2IDAg
UgovUGcgMiAwIFIKL0sgNDY+PgplbmRvYmoKOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgOTEgMCBSCi9LIDk3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQy
IDAgUgovSyBbOTIgMCBSIDk0IDAgUiA5NiAwIFJdPj4KZW5kb2JqCjEwMCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTkgMCBSCi9QZyAyIDAgUgovSyA0Nz4+CmVu
ZG9iago5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5OCAwIFIKL1BnIDIg
MCBSCi9LIFs2IDEwMCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAz
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+
PgplbmRvYmoKOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDIgMCBSCi9L
IDk5IDAgUj4+CmVuZG9iagoxMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDEwMiAwIFIKL1BnIDIgMCBSCi9LIDQ4Pj4KZW5kb2JqCjEwMiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwMyAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNCAwIFIKL1BnIDIgMCBSCi9LIDQ5Pj4KZW5kb2JqCjEw
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwNSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNiAwIFIKL1BnIDIgMCBSCi9L
IDUwPj4KZW5kb2JqCjEwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTA2IDAgUgovUGcgMiAwIFIKL0sgNTE+PgplbmRvYmoKMTA5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyAyIDAgUgovSyA1Mj4+CmVuZG9i
agoxMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNiAwIFIK
L1BnIDIgMCBSCi9LIDUzPj4KZW5kb2JqCjEwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAxMDEgMCBSCi9LIFsxMDcgMCBSIDEwOCAwIFIgMTA5IDAgUiAxMTAgMCBSXQovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0MiAwIFIKL0sgWzEwMiAwIFIgMTA0IDAgUiAxMDYg
MCBSXT4+CmVuZG9iagoxMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDExMiAwIFIKL1BnIDIgMCBSCi9LIDU0Pj4KZW5kb2JqCjExMiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIDExMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDExNCAwIFIKL1BnIDIgMCBSCi9LIDU1Pj4KZW5kb2JqCjExNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIDExNSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDIgMCBSCi9LIDU2
Pj4KZW5kb2JqCjExNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBS
Ci9LIDExNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoxMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDIgMCBSCi9LIFsxMTIg
MCBSIDExNCAwIFIgMTE2IDAgUl0+PgplbmRvYmoKMTIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxMTkgMCBSCi9QZyA5IDAgUgovSyA0Pj4KZW5kb2JqCjExOSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTggMCBSCi9LIDEyMCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyMSAwIFIKL1BnIDkgMCBSCi9LIDU+
PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExOCAwIFIK
L0sgMTIyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjEyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTIzIDAgUgov
UGcgOSAwIFIKL0sgNj4+CmVuZG9iagoxMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTE4IDAgUgovSyAxMjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQy
IDAgUgovSyBbMTE5IDAgUiAxMjEgMCBSIDEyMyAwIFJdPj4KZW5kb2JqCjEyNyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI2IDAgUgovUGcgOSAwIFIKL0sgNz4+
CmVuZG9iagoxMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI1IDAgUgov
SyAxMjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjggMCBSCi9Q
ZyA5IDAgUgovSyA4Pj4KZW5kb2JqCjEyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMjUgMCBSCi9LIDEyOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDEzMCAwIFIKL1BnIDkgMCBSCi9LIDk+PgplbmRvYmoKMTMwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDEyNSAwIFIKL0sgMTMxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA0MiAwIFIKL0sgWzEyNiAwIFIgMTI4IDAgUiAxMzAgMCBSXT4+CmVuZG9iagox
MzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMyAwIFIKL1Bn
IDkgMCBSCi9LIDEwPj4KZW5kb2JqCjEzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMzIgMCBSCi9QZyA5IDAgUgovSyBbMCAxMzQgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjEzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA0MiAwIFIKL0sgMTMzIDAgUj4+CmVuZG9iagoxMzcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzNiAwIFIKL1BnIDkgMCBSCi9LIDExPj4KZW5k
b2JqCjEzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBSCi9LIDEz
NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzOCAwIFIKL1BnIDkg
MCBSCi9LIDEyPj4KZW5kb2JqCjEzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAxMzUgMCBSCi9LIDEzOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoxNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE0MCAwIFIKL1BnIDkgMCBSCi9LIDEzPj4KZW5kb2JqCjE0MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBSCi9LIDE0MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDIgMCBSCi9LIFsxMzYgMCBSIDEzOCAwIFIgMTQwIDAgUl0+PgplbmRvYmoKNDIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1AgMTcgMCBSCi9QZyAyIDAgUgov
SyBbNDMgMCBSIDUwIDAgUiA1MyAwIFIgNjAgMCBSIDY3IDAgUiA3NCAwIFIgNzcgMCBSIDg0IDAg
UiA5MSAwIFIgOTggMCBSIDcgMTAxIDAgUiAxMTEgMCBSIDExOCAwIFIgMTI1IDAgUiAxMzIgMCBS
IDw8L1R5cGUgL01DUgovUGcgOSAwIFIKL01DSUQgMT4+IDEzNSAwIFJdPj4KZW5kb2JqCjE0MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQyIDAgUgovUGcgOSAw
IFIKL0sgMTQ+PgplbmRvYmoKMTQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9Q
IDE3IDAgUgovUGcgOSAwIFIKL0sgWzIgMTQzIDAgUl0+PgplbmRvYmoKMTQ1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDQgMCBSCi9QZyA5IDAgUgovSyAxNT4+
CmVuZG9iagoxNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAxNyAwIFIKL0sg
MTQ1IDAgUj4+CmVuZG9iagoxNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE0NiAwIFIKL1BnIDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjE0NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9LIDE0NyAwIFI+PgplbmRvYmoK
MTQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNyAwIFIKL1Bn
IDkgMCBSCi9LIDE3Pj4KZW5kb2JqCjE0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAxOD4+CmVuZG9iagoxNTEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1MCAwIFIKL1BnIDkgMCBSCi9LIDE5
Pj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTcgMCBSCi9LIDE1MSAwIFI+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNyAwIFIKL1BnIDkgMCBSCi9LIDIwPj4KZW5kb2JqCjE1MyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgov
SyAyMT4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE1NCAwIFIKL1BnIDkgMCBSCi9LIDIyPj4KZW5kb2JqCjE1NCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9LIDE1NSAwIFI+PgplbmRvYmoKMTU2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNyAwIFIKL1BnIDkg
MCBSCi9LIDIzPj4KZW5kb2JqCjE1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAyND4+CmVuZG9iagoxNTkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OCAwIFIKL1BnIDkgMCBSCi9LIDI1Pj4K
ZW5kb2JqCjE1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcg
MCBSCi9LIDE1OSAwIFI+PgplbmRvYmoKMTYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNyAwIFIKL1BnIDkgMCBSCi9LIDI2Pj4KZW5kb2JqCjE2MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAy
Nz4+CmVuZG9iagoxNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE2MiAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4KZW5kb2JqCjE2MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcgMCBSCi9LIDE2MyAwIFI+PgplbmRvYmoKMTY0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNyAwIFIKL1BnIDkgMCBS
Ci9LIDI5Pj4KZW5kb2JqCjE2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyAzMD4+CmVuZG9iagoxNjggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTGJsCi9QIDE2NyAwIFIKL1BnIDkgMCBSCi9LIDMxPj4KZW5kb2JqCjE2
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY3IDAgUgovUGcg
OSAwIFIKL0sgMzI+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxNjcgMCBSCi9QZyA5IDAgUgovSyAzMz4+CmVuZG9iagoxNjcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTY2IDAgUgovSyBbMTY4IDAgUiAxNjkgMCBSIDE3
MCAwIFJdPj4KZW5kb2JqCjE3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MTcxIDAgUgovUGcgOSAwIFIKL0sgMzQ+PgplbmRvYmoKMTczIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzEgMCBSCi9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagox
NzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MSAwIFIKL1Bn
IDkgMCBSCi9LIDM2Pj4KZW5kb2JqCjE3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
SQovUCAxNjYgMCBSCi9LIFsxNzIgMCBSIDE3MyAwIFIgMTc0IDAgUl0+PgplbmRvYmoKMTc2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNzUgMCBSCi9QZyA5IDAgUgovSyAz
Nz4+CmVuZG9iagoxNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE3NSAwIFIKL1BnIDkgMCBSCi9LIDM4Pj4KZW5kb2JqCjE3OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc1IDAgUgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoK
MTc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE2NiAwIFIKL0sgWzE3NiAw
IFIgMTc3IDAgUiAxNzggMCBSXT4+CmVuZG9iagoxODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTGJsCi9QIDE3OSAwIFIKL1BnIDkgMCBSCi9LIDQwPj4KZW5kb2JqCjE4MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc5IDAgUgovUGcgOSAwIFIKL0sg
NDE+PgplbmRvYmoKMTgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxNzkgMCBSCi9QZyA5IDAgUgovSyA0Mj4+CmVuZG9iagoxNzkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTEkKL1AgMTY2IDAgUgovSyBbMTgwIDAgUiAxODEgMCBSIDE4MiAwIFJdPj4K
ZW5kb2JqCjE2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDE3IDAgUgovSyBb
MTY3IDAgUiAxNzEgMCBSIDE3NSAwIFIgMTc5IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1i
ZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKMTg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxODMgMCBSCi9QZyA5IDAgUgovSyA0Mz4+CmVuZG9iagoxODMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMTcgMCBSCi9QZyA5IDAgUgovSyBbMyAxODQg
MCBSXT4+CmVuZG9iagoxODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4
NiAwIFIKL1BnIDkgMCBSCi9LIDQ0Pj4KZW5kb2JqCjE4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgOSAwIFIKL0sgNDU+PgplbmRvYmoKMTg5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODYgMCBSCi9QZyA5
IDAgUgovSyA0Nj4+CmVuZG9iagoxODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkK
L1AgMTg1IDAgUgovSyBbMTg3IDAgUiAxODggMCBSIDE4OSAwIFJdPj4KZW5kb2JqCjE5MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTkwIDAgUgovUGcgOSAwIFIKL0sgNDc+
PgplbmRvYmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
OTAgMCBSCi9QZyA5IDAgUgovSyA0OD4+CmVuZG9iagoxOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5MCAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4KZW5kb2JqCjE5
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxODUgMCBSCi9LIFsxOTEgMCBS
IDE5MiAwIFIgMTkzIDAgUl0+PgplbmRvYmoKMTk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xibAovUCAxOTQgMCBSCi9QZyA5IDAgUgovSyA1MD4+CmVuZG9iagoxOTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NCAwIFIKL1BnIDkgMCBSCi9LIDUx
Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTk0IDAgUgovUGcgOSAwIFIKL0sgNTI+PgplbmRvYmoKMTk0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xJCi9QIDE4NSAwIFIKL0sgWzE5NSAwIFIgMTk2IDAgUiAxOTcgMCBSXT4+CmVu
ZG9iagoxOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE5OCAwIFIKL1Bn
IDkgMCBSCi9LIDUzPj4KZW5kb2JqCjIwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTk4IDAgUgovUGcgOSAwIFIKL0sgNTQ+PgplbmRvYmoKMjAxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTggMCBSCi9QZyA5IDAgUgovSyA1
NT4+CmVuZG9iagoxOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg1IDAg
UgovSyBbMTk5IDAgUiAyMDAgMCBSIDIwMSAwIFJdPj4KZW5kb2JqCjIwMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjAyIDAgUgovUGcgOSAwIFIKL0sgNTY+PgplbmRvYmoK
MjA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDIgMCBSCi9Q
ZyA5IDAgUgovSyA1Nz4+CmVuZG9iagoyMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIwMiAwIFIKL1BnIDkgMCBSCi9LIDU4Pj4KZW5kb2JqCjIwMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxODUgMCBSCi9LIFsyMDMgMCBSIDIwNCAwIFIg
MjA1IDAgUl0+PgplbmRvYmoKMTg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1Ag
MTcgMCBSCi9LIFsxODYgMCBSIDE5MCAwIFIgMTk0IDAgUiAxOTggMCBSIDIwMiAwIFJdCi9BIFs8
PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjIwNyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA2IDAgUgovUGcgMTMgMCBSCi9LIDE0
Pj4KZW5kb2JqCjIwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAxNyAwIFIK
L1BnIDEzIDAgUgovSyBbMCAyMDcgMCBSXT4+CmVuZG9iagoyMDkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwOCAwIFIKL1BnIDEzIDAgUgovSyAxNT4+CmVuZG9i
agoyMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAxNyAwIFIKL0sgMjA5IDAg
Uj4+CmVuZG9iagoyMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIxMiAwIFIKL1BnIDEzIDAgUgovSyAxNj4+CmVuZG9iagoyMTIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFsxIDIxMyAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjU1KT4+CmVuZG9iagoyMTUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNCAwIFIKL1BnIDEzIDAg
UgovSyAxNz4+CmVuZG9iagoyMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MjExIDAgUgovUGcgMTMgMCBSCi9LIFsyIDIxNSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwMjU3KT4+CmVuZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNiAwIFIKL1BnIDEzIDAgUgovSyAxOD4+CmVuZG9iagoy
MTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMgMCBS
Ci9LIFszIDIxNyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
MjU5KT4+CmVuZG9iagoyMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIxOCAwIFIKL1BnIDEzIDAgUgovSyAxOT4+CmVuZG9iagoyMTggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFs0IDIxOSAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjYxKT4+CmVuZG9iagoyMjEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyMCAwIFIKL1BnIDEz
IDAgUgovSyAyMD4+CmVuZG9iagoyMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgK
L1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFs1IDIyMSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMjYzKT4+CmVuZG9iagoyMjMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyMiAwIFIKL1BnIDEzIDAgUgovSyAyMT4+CmVuZG9i
agoyMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMg
MCBSCi9LIFs2IDIyMyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwMjY1KT4+CmVuZG9iagoyMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIyNCAwIFIKL1BnIDEzIDAgUgovSyAyMj4+CmVuZG9iagoyMjQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFs3IDIyNSAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjY3KT4+CmVuZG9iagoy
MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyNiAwIFIKL1Bn
IDEzIDAgUgovSyAyMz4+CmVuZG9iagoyMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFs4IDIyNyAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjY5KT4+CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyOCAwIFIKL1BnIDEzIDAgUgovSyAyND4+CmVu
ZG9iagoyMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcg
MTMgMCBSCi9LIFs5IDIyOSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9k
ZTAwMDAwMjcxKT4+CmVuZG9iagoyMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIzMCAwIFIKL1BnIDEzIDAgUgovSyAyNT4+CmVuZG9iagoyMzAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjExIDAgUgovUGcgMTMgMCBSCi9LIFsxMCAyMzEg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3Myk+PgplbmRv
YmoKMjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBS
Ci9QZyAxMyAwIFIKL0sgMjY+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyBbMTEgMjMzIDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNzUpPj4KZW5kb2JqCjIxMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMTAgMCBSCi9LIFsyMTIgMCBSIDIxNCAwIFIgMjE2
IDAgUiAyMTggMCBSIDIyMCAwIFIgMjIyIDAgUiAyMjQgMCBSIDIyNiAwIFIgMjI4IDAgUiAyMzAg
MCBSIDIzMiAwIFJdPj4KZW5kb2JqCjIzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIDI3Pj4KZW5kb2JqCjIzNSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyMzQgMCBSCi9LIDIzNiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyMzggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNyAwIFIKL1BnIDEzIDAgUgovSyAyOD4+CmVu
ZG9iagoyMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjM0IDAgUgovSyAy
MzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI1NyldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzkgMCBSCi9QZyAx
MyAwIFIKL0sgMjk+PgplbmRvYmoKMjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDIzNCAwIFIKL0sgMjQwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjQxIDAgUgovUGcgMTMgMCBSCi9LIDMwPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyMzQgMCBSCi9LIDI0MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjYxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI0MyAwIFIKL1BnIDEzIDAgUgovSyAzMT4+CmVuZG9iagoyNDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjM0IDAgUgovSyAyNDQgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2MyldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQ2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDUgMCBSCi9QZyAxMyAwIFIKL0sg
MzI+PgplbmRvYmoKMjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDIzNCAw
IFIKL0sgMjQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjUpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ3IDAg
UgovUGcgMTMgMCBSCi9LIDMzPj4KZW5kb2JqCjI0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyMzQgMCBSCi9LIDI0OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjY3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0OSAwIFIKL1BnIDEzIDAgUgovSyAzND4+CmVuZG9iagoyNDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjM0IDAgUgovSyAyNTAgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjUyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTEgMCBSCi9QZyAxMyAwIFIKL0sgMzU+PgplbmRv
YmoKMjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDIzNCAwIFIKL0sgMjUy
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzEpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUzIDAgUgovUGcgMTMg
MCBSCi9LIDM2Pj4KZW5kb2JqCjI1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyMzQgMCBSCi9LIDI1NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MjczKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoyNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI1NSAwIFIKL1BnIDEzIDAgUgovSyAzNz4+CmVuZG9iagoyNTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjM0IDAgUgovSyAyNTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI3NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDIxMCAwIFIKL0sgWzIzNSAwIFIgMjM3IDAgUiAyMzkgMCBSIDI0MSAwIFIgMjQz
IDAgUiAyNDUgMCBSIDI0NyAwIFIgMjQ5IDAgUiAyNTEgMCBSIDI1MyAwIFIgMjU1IDAgUl0+Pgpl
bmRvYmoKMjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTgg
MCBSCi9QZyAxMyAwIFIKL0sgMzg+PgplbmRvYmoKMjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI1NyAwIFIKL0sgMjU5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjYwIDAgUgovUGcgMTMgMCBSCi9LIDM5Pj4KZW5kb2JqCjI2MCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcgMCBSCi9LIDI2MSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MiAwIFIKL1BnIDEzIDAgUgovSyA0MD4+CmVu
ZG9iagoyNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU3IDAgUgovSyAy
NjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI1OSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjQgMCBSCi9QZyAx
MyAwIFIKL0sgNDE+PgplbmRvYmoKMjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI1NyAwIFIKL0sgMjY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNjEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjY2IDAgUgovUGcgMTMgMCBSCi9LIDQyPj4KZW5kb2JqCjI2NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyNTcgMCBSCi9LIDI2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjYzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI2OCAwIFIKL1BnIDEzIDAgUgovSyA0Mz4+CmVuZG9iagoyNjgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU3IDAgUgovSyAyNjkgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NSldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjcxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzAgMCBSCi9QZyAxMyAwIFIKL0sg
NDQ+PgplbmRvYmoKMjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1NyAw
IFIKL0sgMjcxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjcpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcyIDAg
UgovUGcgMTMgMCBSCi9LIDQ1Pj4KZW5kb2JqCjI3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyNTcgMCBSCi9LIDI3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjY5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI3NCAwIFIKL1BnIDEzIDAgUgovSyA0Nj4+CmVuZG9iagoyNzQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU3IDAgUgovSyAyNzUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzYgMCBSCi9QZyAxMyAwIFIKL0sgNDc+PgplbmRv
YmoKMjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1NyAwIFIKL0sgMjc3
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzMpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3OSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc4IDAgUgovUGcgMTMg
MCBSCi9LIDQ4Pj4KZW5kb2JqCjI3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyNTcgMCBSCi9LIDI3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
Mjc1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjEwIDAg
UgovSyBbMjU4IDAgUiAyNjAgMCBSIDI2MiAwIFIgMjY0IDAgUiAyNjYgMCBSIDI2OCAwIFIgMjcw
IDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc2IDAgUiAyNzggMCBSXT4+CmVuZG9iagoyODIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MSAwIFIKL1BnIDEzIDAgUgov
SyA0OT4+CmVuZG9iagoyODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgw
IDAgUgovSyAyODIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI1NSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODMg
MCBSCi9QZyAxMyAwIFIKL0sgNTA+PgplbmRvYmoKMjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI4MCAwIFIKL0sgMjg0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjg1IDAgUgovUGcgMTMgMCBSCi9LIDUxPj4KZW5kb2JqCjI4NSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODAgMCBSCi9LIDI4NiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NyAwIFIKL1BnIDEzIDAgUgovSyA1Mj4+CmVu
ZG9iagoyODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgwIDAgUgovSyAy
ODggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2MSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODkgMCBSCi9QZyAx
MyAwIFIKL0sgNTM+PgplbmRvYmoKMjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI4MCAwIFIKL0sgMjkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjkxIDAgUgovUGcgMTMgMCBSCi9LIDU0Pj4KZW5kb2JqCjI5MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyODAgMCBSCi9LIDI5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjY1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI5MyAwIFIKL1BnIDEzIDAgUgovSyA1NT4+CmVuZG9iagoyOTMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgwIDAgUgovSyAyOTQgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NyldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTUgMCBSCi9QZyAxMyAwIFIKL0sg
NTY+PgplbmRvYmoKMjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MCAw
IFIKL0sgMjk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjkpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk3IDAg
UgovUGcgMTMgMCBSCi9LIDU3Pj4KZW5kb2JqCjI5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyODAgMCBSCi9LIDI5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjcxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI5OSAwIFIKL1BnIDEzIDAgUgovSyA1OD4+CmVuZG9iagoyOTkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgwIDAgUgovSyAzMDAgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDEgMCBSCi9QZyAxMyAwIFIKL0sgNTk+PgplbmRv
YmoKMzAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MCAwIFIKL0sgMzAy
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzUpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMTAgMCBSCi9LIFsyODEgMCBSIDI4
MyAwIFIgMjg1IDAgUiAyODcgMCBSIDI4OSAwIFIgMjkxIDAgUiAyOTMgMCBSIDI5NSAwIFIgMjk3
IDAgUiAyOTkgMCBSIDMwMSAwIFJdPj4KZW5kb2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA0IDAgUgovUGcgMTMgMCBSCi9LIDYwPj4KZW5kb2JqCjMw
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMgMCBSCi9LIDMwNSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU1KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNiAwIFIKL1BnIDEzIDAgUgov
SyA2MT4+CmVuZG9iagozMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAz
IDAgUgovSyAzMDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI1Nyld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDgg
MCBSCi9QZyAxMyAwIFIKL0sgNjI+PgplbmRvYmoKMzA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDMwMyAwIFIKL0sgMzA5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzEwIDAgUgovUGcgMTMgMCBSCi9LIDYzPj4KZW5kb2JqCjMxMCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMgMCBSCi9LIDMxMSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMiAwIFIKL1BnIDEzIDAgUgovSyA2ND4+CmVu
ZG9iagozMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAzIDAgUgovSyAz
MTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2MyldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTQgMCBSCi9QZyAx
MyAwIFIKL0sgNjU+PgplbmRvYmoKMzE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDMwMyAwIFIKL0sgMzE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNjUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjMxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzE2IDAgUgovUGcgMTMgMCBSCi9LIDY2Pj4KZW5kb2JqCjMxNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzMDMgMCBSCi9LIDMxNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjY3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDMxOCAwIFIKL1BnIDEzIDAgUgovSyA2Nz4+CmVuZG9iagozMTgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAzIDAgUgovSyAzMTkgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OSldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzIxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjAgMCBSCi9QZyAxMyAwIFIKL0sg
Njg+PgplbmRvYmoKMzIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMyAw
IFIKL0sgMzIxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzEpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjMyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIyIDAg
UgovUGcgMTMgMCBSCi9LIDY5Pj4KZW5kb2JqCjMyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzMDMgMCBSCi9LIDMyMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjczKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMyNCAwIFIKL1BnIDEzIDAgUgovSyA3MD4+CmVuZG9iagozMjQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAzIDAgUgovSyAzMjUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDIxMCAwIFIKL0sgWzMwNCAwIFIgMzA2IDAgUiAzMDggMCBSIDMx
MCAwIFIgMzEyIDAgUiAzMTQgMCBSIDMxNiAwIFIgMzE4IDAgUiAzMjAgMCBSIDMyMiAwIFIgMzI0
IDAgUl0+PgplbmRvYmoKMzI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzMjcgMCBSCi9QZyAxMyAwIFIKL0sgNzE+PgplbmRvYmoKMzI3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNiAwIFIKL0sgMzI4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyNTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI5IDAgUgovUGcgMTMgMCBSCi9LIDcyPj4KZW5kb2JqCjMy
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYgMCBSCi9LIDMzMCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU3KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMSAwIFIKL1BnIDEzIDAgUgov
SyA3Mz4+CmVuZG9iagozMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI2
IDAgUgovSyAzMzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI1OSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzMg
MCBSCi9QZyAxMyAwIFIKL0sgNzQ+PgplbmRvYmoKMzMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDMyNiAwIFIKL0sgMzM0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNjEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzM1IDAgUgovUGcgMTMgMCBSCi9LIDc1Pj4KZW5kb2JqCjMzNSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYgMCBSCi9LIDMzNiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjYzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIKL1BnIDEzIDAgUgovSyA3Nj4+CmVu
ZG9iagozMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI2IDAgUgovSyAz
MzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzkgMCBSCi9QZyAx
MyAwIFIKL0sgNzc+PgplbmRvYmoKMzM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDMyNiAwIFIKL0sgMzQwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNjcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjM0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzQxIDAgUgovUGcgMTMgMCBSCi9LIDc4Pj4KZW5kb2JqCjM0MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzMjYgMCBSCi9LIDM0MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjY5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM0MyAwIFIKL1BnIDEzIDAgUgovSyA3OT4+CmVuZG9iagozNDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI2IDAgUgovSyAzNDQgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MSldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDUgMCBSCi9QZyAxMyAwIFIKL0sg
ODA+PgplbmRvYmoKMzQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNiAw
IFIKL0sgMzQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzMpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ3IDAg
UgovUGcgMTMgMCBSCi9LIDgxPj4KZW5kb2JqCjM0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzMjYgMCBSCi9LIDM0OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjc1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgMjEwIDAgUgovSyBbMzI3IDAgUiAzMjkgMCBSIDMzMSAwIFIgMzMzIDAgUiAzMzUgMCBSIDMz
NyAwIFIgMzM5IDAgUiAzNDEgMCBSIDM0MyAwIFIgMzQ1IDAgUiAzNDcgMCBSXT4+CmVuZG9iagoz
NTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1MCAwIFIKL1Bn
IDEzIDAgUgovSyA4Mj4+CmVuZG9iagozNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzQ5IDAgUgovSyAzNTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI1NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNTIgMCBSCi9QZyAxMyAwIFIKL0sgODM+PgplbmRvYmoKMzUyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sgMzUzIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyNTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU0IDAgUgovUGcgMTMgMCBSCi9LIDg0Pj4KZW5kb2JqCjM1
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkgMCBSCi9LIDM1NSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjU5KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNTcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NiAwIFIKL1BnIDEzIDAgUgov
SyA4NT4+CmVuZG9iagozNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzQ5
IDAgUgovSyAzNTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2MSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTgg
MCBSCi9QZyAxMyAwIFIKL0sgODY+PgplbmRvYmoKMzU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDM0OSAwIFIKL0sgMzU5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzYwIDAgUgovUGcgMTMgMCBSCi9LIDg3Pj4KZW5kb2JqCjM2MCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkgMCBSCi9LIDM2MSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNjMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MiAwIFIKL1BnIDEzIDAgUgovSyA4OD4+CmVu
ZG9iagozNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzQ5IDAgUgovSyAz
NjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NyldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzY1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjQgMCBSCi9QZyAx
MyAwIFIKL0sgODk+PgplbmRvYmoKMzY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDM0OSAwIFIKL0sgMzY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNjkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjM2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzY2IDAgUgovUGcgMTMgMCBSCi9LIDkwPj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzNDkgMCBSCi9LIDM2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjcxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM2OCAwIFIKL1BnIDEzIDAgUgovSyA5MT4+CmVuZG9iagozNjgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzQ5IDAgUgovSyAzNjkgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MyldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzcxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzAgMCBSCi9QZyAxMyAwIFIKL0sg
OTI+PgplbmRvYmoKMzcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM0OSAw
IFIKL0sgMzcxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzUpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMTAgMCBSCi9LIFsz
NTAgMCBSIDM1MiAwIFIgMzU0IDAgUiAzNTYgMCBSIDM1OCAwIFIgMzYwIDAgUiAzNjIgMCBSIDM2
NCAwIFIgMzY2IDAgUiAzNjggMCBSIDM3MCAwIFJdPj4KZW5kb2JqCjIxMCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAxNyAwIFIKL1BnIDEzIDAgUgovSyBbMjExIDAgUiAx
MiAyMzQgMCBSIDI1NyAwIFIgMjgwIDAgUiAzMDMgMCBSIDMyNiAwIFIgMzQ5IDAgUl0+PgplbmRv
YmoKMzczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzIgMCBS
Ci9QZyAxMyAwIFIKL0sgOTM+PgplbmRvYmoKMzcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0gyCi9QIDE3IDAgUgovUGcgMTMgMCBSCi9LIFsxMyAzNzMgMCBSXT4+CmVuZG9iagozNzUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3NCAwIFIKL1BnIDEz
IDAgUgovSyA5ND4+CmVuZG9iagozNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAov
UCAxNyAwIFIKL0sgMzc1IDAgUj4+CmVuZG9iagozNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM3NiAwIFIKL1BnIDEzIDAgUgovSyA5NT4+CmVuZG9iagozNzgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3NiAwIFIKL1BnIDEz
IDAgUgovSyA5Nj4+CmVuZG9iagozNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAov
UCAxNyAwIFIKL0sgWzM3NyAwIFIgMzc4IDAgUl0+PgplbmRvYmoKMzgwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzkgMCBSCi9QZyAxMyAwIFIKL0sgOTc+Pgpl
bmRvYmoKMzc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDM4
MCAwIFI+PgplbmRvYmoKMzgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzODEgMCBSCi9QZyAxMyAwIFIKL0sgOTg+PgplbmRvYmoKMzgxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1AKL1AgMTcgMCBSCi9LIDM4MiAwIFI+PgplbmRvYmoKMTcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRG9jdW1lbnQKL0xhbmcgKGVuKQovUCAxNiAwIFIKL0sg
WzE4IDAgUiAyMCAwIFIgMjIgMCBSIDI0IDAgUiAzNyAwIFIgMzkgMCBSIDQwIDAgUiA0MiAwIFIg
MTQyIDAgUiAxNDQgMCBSIDE0NiAwIFIgMTQ4IDAgUiAxNDkgMCBSIDE1MCAwIFIgMTUyIDAgUiAx
NTMgMCBSIDE1NCAwIFIgMTU2IDAgUiAxNTcgMCBSIDE1OCAwIFIgMTYwIDAgUiAxNjEgMCBSIDE2
MiAwIFIgMTY0IDAgUiAxNjUgMCBSIDE2NiAwIFIgMTgzIDAgUiAxODUgMCBSIDIwNiAwIFIgMjA4
IDAgUiAyMTAgMCBSIDM3MiAwIFIgMzc0IDAgUiAzNzYgMCBSIDM3OSAwIFIgMzgxIDAgUl0+Pgpl
bmRvYmoKMzgzIDAgb2JqCls0MCAwIFIgNDQgMCBSIDQ2IDAgUiA0OCAwIFIgNTEgMCBSIDc1IDAg
UiA5OSAwIFIgNDIgMCBSIDE5IDAgUiAyMSAwIFIgMjMgMCBSIDI2IDAgUiAyNyAwIFIgMjggMCBS
IDMwIDAgUiAzMSAwIFIgMzIgMCBSIDMzIDAgUiAzNCAwIFIgMzUgMCBSIDM2IDAgUiAzOCAwIFIg
MzkgMCBSIDQxIDAgUiA0NSAwIFIgNDcgMCBSIDQ5IDAgUiA1MiAwIFIgNTUgMCBSIDU3IDAgUiA1
OSAwIFIgNjIgMCBSIDY0IDAgUiA2NiAwIFIgNjkgMCBSIDcxIDAgUiA3MyAwIFIgNzYgMCBSIDc5
IDAgUiA4MSAwIFIgODMgMCBSIDg2IDAgUiA4OCAwIFIgOTAgMCBSIDkzIDAgUiA5NSAwIFIgOTcg
MCBSIDEwMCAwIFIgMTAzIDAgUiAxMDUgMCBSIDEwNyAwIFIgMTA4IDAgUiAxMDkgMCBSIDExMCAw
IFIgMTEzIDAgUiAxMTUgMCBSIDExNyAwIFJdCmVuZG9iagozODQgMCBvYmoKWzEzMyAwIFIgNDIg
MCBSIDE0MiAwIFIgMTgzIDAgUiAxMjAgMCBSIDEyMiAwIFIgMTI0IDAgUiAxMjcgMCBSIDEyOSAw
IFIgMTMxIDAgUiAxMzQgMCBSIDEzNyAwIFIgMTM5IDAgUiAxNDEgMCBSIDE0MyAwIFIgMTQ1IDAg
UiAxNDcgMCBSIDE0OCAwIFIgMTQ5IDAgUiAxNTEgMCBSIDE1MiAwIFIgMTUzIDAgUiAxNTUgMCBS
IDE1NiAwIFIgMTU3IDAgUiAxNTkgMCBSIDE2MCAwIFIgMTYxIDAgUiAxNjMgMCBSIDE2NCAwIFIg
MTY1IDAgUiAxNjggMCBSIDE2OSAwIFIgMTcwIDAgUiAxNzIgMCBSIDE3MyAwIFIgMTc0IDAgUiAx
NzYgMCBSIDE3NyAwIFIgMTc4IDAgUiAxODAgMCBSIDE4MSAwIFIgMTgyIDAgUiAxODQgMCBSIDE4
NyAwIFIgMTg4IDAgUiAxODkgMCBSIDE5MSAwIFIgMTkyIDAgUiAxOTMgMCBSIDE5NSAwIFIgMTk2
IDAgUiAxOTcgMCBSIDE5OSAwIFIgMjAwIDAgUiAyMDEgMCBSIDIwMyAwIFIgMjA0IDAgUiAyMDUg
MCBSXQplbmRvYmoKMzg1IDAgb2JqClsyMDYgMCBSIDIxMiAwIFIgMjE0IDAgUiAyMTYgMCBSIDIx
OCAwIFIgMjIwIDAgUiAyMjIgMCBSIDIyNCAwIFIgMjI2IDAgUiAyMjggMCBSIDIzMCAwIFIgMjMy
IDAgUiAyMTAgMCBSIDM3MiAwIFIgMjA3IDAgUiAyMDkgMCBSIDIxMyAwIFIgMjE1IDAgUiAyMTcg
MCBSIDIxOSAwIFIgMjIxIDAgUiAyMjMgMCBSIDIyNSAwIFIgMjI3IDAgUiAyMjkgMCBSIDIzMSAw
IFIgMjMzIDAgUiAyMzYgMCBSIDIzOCAwIFIgMjQwIDAgUiAyNDIgMCBSIDI0NCAwIFIgMjQ2IDAg
UiAyNDggMCBSIDI1MCAwIFIgMjUyIDAgUiAyNTQgMCBSIDI1NiAwIFIgMjU5IDAgUiAyNjEgMCBS
IDI2MyAwIFIgMjY1IDAgUiAyNjcgMCBSIDI2OSAwIFIgMjcxIDAgUiAyNzMgMCBSIDI3NSAwIFIg
Mjc3IDAgUiAyNzkgMCBSIDI4MiAwIFIgMjg0IDAgUiAyODYgMCBSIDI4OCAwIFIgMjkwIDAgUiAy
OTIgMCBSIDI5NCAwIFIgMjk2IDAgUiAyOTggMCBSIDMwMCAwIFIgMzAyIDAgUiAzMDUgMCBSIDMw
NyAwIFIgMzA5IDAgUiAzMTEgMCBSIDMxMyAwIFIgMzE1IDAgUiAzMTcgMCBSIDMxOSAwIFIgMzIx
IDAgUiAzMjMgMCBSIDMyNSAwIFIgMzI4IDAgUiAzMzAgMCBSIDMzMiAwIFIgMzM0IDAgUiAzMzYg
MCBSIDMzOCAwIFIgMzQwIDAgUiAzNDIgMCBSIDM0NCAwIFIgMzQ2IDAgUiAzNDggMCBSIDM1MSAw
IFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAwIFIgMzY1IDAg
UiAzNjcgMCBSIDM2OSAwIFIgMzcxIDAgUiAzNzMgMCBSIDM3NSAwIFIgMzc3IDAgUiAzNzggMCBS
IDM4MCAwIFIgMzgyIDAgUl0KZW5kb2JqCjM4NiAwIG9iago8PC9UeXBlIC9QYXJlbnRUcmVlCi9O
dW1zIFswIDM4MyAwIFIgMSAzODQgMCBSIDIgMzg1IDAgUl0+PgplbmRvYmoKMzg3IDAgb2JqCjw8
L0xpbWl0cyBbKG5vZGUwMDAwMDAzOCkgKG5vZGUwMDAwMDI3NSldCi9OYW1lcyBbKG5vZGUwMDAw
MDAzOCkgNDQgMCBSIChub2RlMDAwMDAwNDApIDQ2IDAgUiAobm9kZTAwMDAwMDQyKSA0OCAwIFIg
KG5vZGUwMDAwMDI1NSkgMjEyIDAgUiAobm9kZTAwMDAwMjU3KSAyMTQgMCBSIChub2RlMDAwMDAy
NTkpIDIxNiAwIFIgKG5vZGUwMDAwMDI2MSkgMjE4IDAgUiAobm9kZTAwMDAwMjYzKSAyMjAgMCBS
IChub2RlMDAwMDAyNjUpIDIyMiAwIFIgKG5vZGUwMDAwMDI2NykgMjI0IDAgUiAobm9kZTAwMDAw
MjY5KSAyMjYgMCBSIChub2RlMDAwMDAyNzEpIDIyOCAwIFIgKG5vZGUwMDAwMDI3MykgMjMwIDAg
UiAobm9kZTAwMDAwMjc1KSAyMzIgMCBSXT4+CmVuZG9iagozODggMCBvYmoKPDwvS2lkcyBbMzg3
IDAgUl0+PgplbmRvYmoKMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMTcgMCBS
Ci9QYXJlbnRUcmVlTmV4dEtleSAzCi9QYXJlbnRUcmVlIDM4NiAwIFIKL0lEVHJlZSAzODggMCBS
Pj4KZW5kb2JqCjM4OSAwIG9iago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAxNSAwIFIKL01hcmtJ
bmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAxNiAw
IFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5
RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRvYmoKMzkwIDAgb2JqCjw8L0xlbmd0aDEg
NDUwOTIKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMTI3ND4+IHN0cmVhbQp4nO18CXgU
VfbvuffcW1tv1Ul3J52ll4ROCBESEhIMi7TIHkRERLZgs4UdIouKAQkzo+LCAINAQJRFBhERI/BX
waCI0VGEAUaig4joAKPjtMj4EDEkN+9VdYLozHz///u+//ve+97Xv5NU3a6qrrr3nHPPVtUFBADs
UAUIkdvuyCuYMcE6G4A8CQDDxs8YW3HOGXkVgEQBYMf4e+cGbtrbUQHgvQDo0PKKSTNG0WkXAWi1
sX/S2DkVIIMMAMbx1knT55dP2b4/A6B4I0C79yZPHDuh7dSB3QDIaAAonjx54lj7S6kBAHIjALSZ
PGPu/ZEn/Y8BjJ0MMKh2+qzxYxcsWbIEwBEGyI7MGHt/hfeS1B4ArgBAYObYGRNDO25+EAB7ARBR
MWvO3OZTMBKAJBv7K2ZPrFgwdvOXAHI1gPwcAFBQgDY3AwIBSHwJB0Eu3A9WoKBDGIyRfUODoAAD
BBPNfzbO9y9AAOQZIh1AD/4w+8cCxxFjy/VIfMncQse8tvcb+v3djm7fg18x93zecLykdf3D7Mad
jiPqJCBGz1rPzVbRWuAAvJCvBSC+2Bo/hnKaAEAtCqLEKGXGsWGAcOs1B5f3ngABCFwlkku4yDp5
BjkbAdLc3NxygHEFY2SuGAfABQwM2WVAABhQCEAIciAXiuBG6AF94U64C6ZABTwAD2YkXCXmeYxj
2kIutDePuRlK4S4YC9NgtnkMNDc3n/339PXjyS/+klP/Cq/KEmdICdwQ0GtoqP+EmvDtwwPvjQi2
v+EXHwO6HKiBwTW2+YHXmpsHD2epfEQNT6vBkFLDQplf/LudX7S/oXTw8MBrpG3vXi2n7R3p1f6G
0juG19CQ8anXiGCw/Q29e5n7jKvW8FAND/WP1ATGTw48pj+W2eUxfWIXQx9lGGlwlKkAJB/mtrQJ
eGBMS9vQvGEtbYQAFLe02XVtDsnga2lL4AOAXjARpsJYGAbz4A4YCzNhDrSHnjALpsMEGAYTYTbM
gSkwC2ZCAAqgAxRC5599K3Dte4Fr32td/+vjboFZUAHzYTZMgUkwGeZCANrCeMgxr5AP+VAIARgH
880zToG5MAfmwmyYCGNhBtwAAegPM2E8dIAA3AzTYToEYMi1c80xP02EOWbf74WJMAE6gPZfuGrx
tasOhbFwL8yAqea4J5n9GAuT/zev+PPRj4fJ5vgnmUcGYKw5ogBMMTlbAfNgHEyHKTAeAjABZsEM
GGvu0wBIOSkk5VALfwMg3WEzNKAfKFAoJ+XmegcZClGohXGknCxmD5GhpJzMYFuAknJYxI4Y85IU
wji4BwBCbAuphX1wHsrJYrKU9+MjjaNbZi+Fy/xtcpGX0BIYzmaw7mwXW8x2kXIyj5WzxVDDylkJ
Pc7Ws0p2lFXCcKNnZKDxb/QD1pEBJBPW0XWkF/GSXvQIvGX2vwdZR7ryD/gHUA/1ZDDsgB1wH9XI
H8h3JI8MJ7tIJlyGy8RP8kgRLSIXyJekEKrhOA7nGqyDZSQBqqEWjsB5OA/fwRwGpByW8Xqay+vh
bfgCPobzADCVGBYoHdvzel7PL8I2mApR+IJQXi+55CArp1cgSn5Nt9IrJJNQQkkC8aMfxuARFmF/
YI9C1OAOoViIfuyJhTjaOILXk3WwDr6Qysl8FjGp0vBC9G36Gj0Cb8BpqDeuTkfTSroOTpOdZB9J
AICHyE4WkcexVFgnrWPD4YLBGzhOj5B1ZLDJj8fhcakjXGYSXMSBJMK2GRyDEH+LAAnKA6QEWE0G
yL+GbQDYGSrBBQDvE+BvxYgAUaR0WM2y8RmIEkoXtvKNzIcjtATHwXqTVpLXYCW8BnNM45x1829o
FckCAUhC4AQkbUgQugAnbaABkGSCB5BktGzLMI8z2kgC5n4/vA5IfDABkKSbe9PAC0hSDftCUswt
XnOZbC6TzKXHXLqJC+zAidv8ZLSRJJrtBHPpIHZYCJw4zE9GG4mNWOEJ4MRmbrPBAWDESiwwAri5
B4kVqoARC9EgC7i5B4kFwsDMLUhU85uKuZTBai6Nb0i71nTgNycSyRwXN5fMPArNEVFzCzGXEG5e
iM03oRDYePUG3ijw6g3YIPDHK335jwvxSl/8oQEvC/xe4CWB/+N1/E7gPwReFPitDy8I/Caq8W8E
RjWMhtnfv9b43wvwaw3/1oBfrfDwrwR+2YB/bcDzKzz8vMBzAs8K/IvALwR+LvCMwM8a8PSnyfz0
BPw0GU9t9PFTE/CTkyH+SQOeDOGfj4f4nxvw449c/GMPflSv849cWK/jiQ8t/EQAP7Tgn46H+J8a
8PgKDz8ewmNPWvmxTDz6Rxc/moV/PJLA/+jCIwl4eIWHH07HD1x46P3X+SGB779Xxt9/Hd+vYu+F
m/8Q4u+V4Xth9ocQvivwnQlYt1zndQLfTsODAt8SeODNLvxAA775Yip/swu+sT+Fv1GA+2udfH8K
1r7u4LVOfH2flb/uwH1W3LvCw/cKfE3gq258JQH/Q+AegbsF7krCl71Y48GXXkzlLzXgzhdT+c4G
fHGFh7+YijtWePiOhfiCwO1Z+LzAbQKfE7hV4O813CLw2c12/qzAzXbcHGabNvr4pgbcuMLDN/pw
wwoP39CAzzxp5c+k4dMC1z/1Ol8v8Kl1Zfyp1/GpKrZuWYivK8N1YbZWYPWaDrxa4JoOuHqFh6/2
hZtx1ZNWviqAT1px5QoPX1mKv1vh4b8TuGK5zld4cLmOy0L4W4FLBT4h8HGBjwl8VOCSR0J8icBH
QviwwIcE/qYAf70afyVwscAqLy7S8EGBCwUuEFjZgA804HyB9927ld8n8N6tOG9uKp/XgHNTcU4D
zl6I9wismHUDn3UDzmzAGQ04vQGnCZwqcIrAyeOtfHIBThJYXoATJ2h8osAJGk4Is/HjND7eiuM0
HBtx87GrMUKcPOLGuzUcI7BM4Gji5KMFjhqZykcJHEmcfGQqjhA4vAHvEjiMOHm4eZjAOwUO9eEd
Lhxyu5cPacDbiZPf7sXBt3n54Aa8bZCT3+bFQU681YcDS118oBtLBzh5qQsH9LfzAU7sb8d+Ddi3
j4v3dWMfF/ZuwF632HkvB95ix543h3jPBryZOPnNIQz3cPCwwB432XkPB95kx+7dbLy7B7vZsOsE
7CKwxIU3CuyciMVFKbw4hEWdXLwoBYsOsE6ajXdyYacqVlhg5YUuLAyzAit2zN/KOwrMJ06evxXz
rNghEdvf0IW3b8Ab3CF+QxfMnYDtJmCOwLZuzE5y8mwfZgUw5MM2mU4ezm3jw0wnZoCNZzRg0IHB
MAu40K+hz4fpaV6eHsI0RyJP82LaawTCK1iqDVO8pTxlIXqJk3tLMVlgkhM97hD3NKCbOLk7hK4J
mOjEBIFO4uROgfoEdNh17khExwFm19FexWzEyW0NaC1Ai2bjFg9aqphmQy3MVIGKQFmgxDUuCeQa
8jBjDYgTkBInpwIJ2DhxItiQvEYmPLSU5P7/Afi/3YH/g0g3orLQL2iLScehERpJFski3ckdZBp5
kXxCS+lOegFvMmnH9cQUprDfc8Zv4yv5O/wfUmkLbZPq5AHyJvlrJVtZqlJ1lXpQFarQPv5nskQs
L1ouW2+xVlv/Yutne9y2x7bH7rEX2jfbzzvaOe533O/Yo0f0vU7irEqIJHZL/MF1RwutilOc4hSn
OMUpTnGKU5ziFKc4xSlOcYpTnOIUpzjFKU5x+m+iF+IUpzjFKU5xilOc4hSnOMUpTnFyveBW3ROM
X1GI1aycbwEEGfy1wEgWAEgk6xWi8Ecpg7y6E9GOoJ+InojmJzqDzlDQGSxn0DgHUxvPi9Wy/cp3
s6UcAA49m8/Kb/OLYIEkSIVsKITx4aJUS0qK12tJTk4NwdPWDk9nrG37dIr0tHVtckJ1Wsr6Tt6O
uakqKm5VVRwdFb+aqzhCnfRP66KXovqFyxecJc6Eko6gnyu41O2cuUW/kF96x3BZ598Y/yMySIbk
dnkKC4qLOmVlF3jcLikzI6uoUzHJJIXB6z4nXXecVNh30K39+g28te++jz7at+/jj5tCp/H3n11d
uq++fp/x32/QoH79bh1EJ1fOnlNZOWd25bY/799/6tT+2pONH0q2k/v3f/LJ/v0nty2YPWfhwjmz
Fxi/V6sR3yGTEsAG/rADtsjP2mXCFLA4mW7XGxvrChJKjIE0RvNJMIsWdUroHJSo25WATHy89ncr
q0lOVdUi8d0PZP+pU+St778RXU+fFl2MM28R39Er5pnTwjbYIj1rt8maUwK06yfqCqKtp00sTijq
RLODngS3i8pbqqqqqkhO9crfrRXfXSDvnj5N3vnme9Hj1Clxyw/GWU8C8FOcgQUywjrI+JxKtnKF
QQLVJKt+oltdY7e6jpB3qVtjt7p84gy6g85MZ7Ao6MTjVGu6fKHpMtU4a7oUbbpErVFqNc45i9TS
s/QMICS8Sl+A7YwA00/UdQT9UjQ/MegMzqJzm56gZ8Rp4+jjALSE/BoQnK/CNkooJDK9MdoR8mIH
HyeTRTX5tVho/KKtuSeN8npASHyVwlJGgWBenTn0S4fzSSHJpPbPmv5xmtf/OMP4Jc+45rM8r0UX
M8OJ6g4H7nCvd1Qng8eaJHkSXMl6Y9S4ln7OULR8omdlZkhO3VAQokMwAE5ziTunLFgwdeqCyqlk
sTggPhEnxQESJtkki4RplCSfPy++Eue/+ooki6ViBllJ5pC5ZKWYYYzvSwDOeD1o0Dbsxp2M7uRL
ZdipKslSCkIyJxb9RF20LjbigkvmBAs6uTnDnMGLZKh4lowiM8nQq1Gi4Tv9iNTvapG4DAQ2A7Az
/CIkw+PhHEhnnCURT3I65yzEk8G+3GHZkbCewUs02c3BrnjcJNWOXv3T0hrb0OF7AZsP3DiirvFE
1FlS4iy5dnVnSUlsatm/cSaVtMyucBZNaudpl4QI9iSenJSUlJwBGUkZyUVQlFSU3BMG8D5JfZId
ZVBGjH6Tm0hRJ4OXsvMmUhhgbpck00F0xdW3abB/n6XzRn70wK/EA8RKch48RFLFeZJKvuj5YK8p
VbcOJP1y20c/fODDl4HAo81n2QV+EdrCwHAuuHckqqu1l207pMBq/8tpOxJrMtdL1TmeRK8LdK8n
S/eg3+UPqL4cvfFcXWP0RDTBsBum4bh0rvFSVBffX9AvlOQTH3G7WDAjK9vpIzFbkEuKYo2f9Rn3
rXla7BD75nx5z/T6SWuffe7ZdZtX/PaxB8veGDP78+kkkwQfw1D2W6s++zIUIjnFnaeOL59yZVTZ
sDHtckhKIPDmgV8/BxRGm78xrQcKNrglHCBBG9ogiGgLAVrknZzgUpVYNUiRFGZ12fXGE93qogWm
SM6d6BYtSGgRCGuxdSoJYtBZaExEZ9BJvxMjydYw2VFfL55smsqqm5bhzsYh4m/iItHJACDwTPNZ
Tnk9pEP3cAaT01el7JD11c5Vrh3yLht9CZbaqn2YASTJo/lB9+mf1jVG6/QLLbPirwbTxLmEEnM2
ug3WgNsFP+OewbSTuL/p3htG5BMnyRf/IT5Z9GPlA6fGPrFp0xN31E7n9eL8l1ab+PbSd+JCxwKS
16fPo/PuXZLb3vil7MLmszzBnKWZkAd9w22Trdk7QNrhg5r2OxLW+6rzk92qFdukONqluLPUlNRs
THFkBdvk643noo2mi0hodRCXoud0Q8Yl+dd7hFAHUtSpTTCmhzHhB9oUdSpObD0gM0Oi70+fO3f6
tNmzxYIlj5EU4iQOkvL4kuqnxEnxmTgtPn7qu/GjR44bN3L0eLr+3pkz582bOWveopzti/a/+84b
i7bntNu//LOzZz9bvp/cOSISGTHi7ohhgZYCMD+/COkQhH7h7PQUTpnkdcATPn2FY5V1U+JS3+MB
iaskxQsq9Tj8QH0kQzfEfsLQ3xYFzoteMvT3G2dJSVJJPgkWdSru8fM5VmCMzUHsxM2DziB9R6zp
OTVcUhQZdntt+fz3yi4RGDQm3KudWEOmiDXkSschi8Z16TS6Q5/bbulJurRr+4c3xz01ouSm0vZv
ifVGvzUAKZvXgwwaiHAY0iUup0sS19IVjUtcNdo0nSFJZ6ikI0MtXdUYw5DGYKfClkpUUxWZM0pA
ldCin9jlR1JWl2SMpds5Y2QxnVZMnZZjf6Y3v7bFMDtVyVqeNkwr1xbBIrJIWaTO1R7TNmhvam9q
R7Wj2hlNT1DSVL81pLRTA9b+rA/vq/RTh+MINozfJU3GKaycT5Ii1rlQSR5g83ilMld9lD3MH1Ye
Vdey1XyVsk59RdmrfgDvkHfoB/JB5Yh6Ej4iH9GTcr3yiZpnGjQMEpOQ9WnaerdYSHPIBzRHLGza
RtYeJrq4yOsbcmmIDjG0uRaAP8rrQQEnBGBwOJQAex1vSHtTlqp7kyWQMcFndajJqUxGj8/qceuy
x4tBvTFaYARXziRD4teEHr0ULckPq5ChZ+RlDM5gpIy0mCtnYmsjZs1yiDOm35gwasyYUfV/mTtv
7ry/0H4LlohPxUdNi2lP0pkklePKwYNuvV3UNc0ZN37sWDGfetscXPrnE7y+9uiMtUCgvPksH80v
ghe6hlOsugoetOlez07Ud6rrsTolsb0VpNwUvbGuoNVtijr9nVif8/fkpd6dSklZyE4yY76zwJPk
7EAyM4wYp7CguDMfPfWvC8XjYiDZQ+Yt/OvUacfm/DEa/eOcY9OGdL6RbCITSTnZdGNn8UH/XuLK
V1+KK736AzV4KpWYPE2CDmE3HFCXkgMehXo04O31DuBRMebJnSUlrZzL3zXYS0gZcbbMcBIMsKRY
VCSxHEK7Pxb98co3Td+T1WQoufW+KeXlU+4XNaJGTGW7Gu/5+sxnX5HMsXMniivPPS9+mDh3rOHL
awHYF7weLJAfdrED0hv0ACxVDmiEqzJ6AK2mGOvqWmWX/4puG2yrsCEpSzTdeYxqmaNpNp3UtJZu
uXqK14vT4mtxWmyPxUPGNT7g9aBCbth57RqcmBfQYhcwIrLY6S2DLRWWn53+2snFotZTNz3SItkG
0xKVhkPeFE+rcFP2pl0Tb5ov1dvRWgh5ie2lXJ/eGL10rtGI2+rM8Ei/0CpoQ9a77vYTUhaSWKuk
2c8lbbgn3rBcHPq9Ke5a8qtVxDl/4Q8L/vrjxdPdJuX8nQ6f1aePKfIp5BlD5H37iOZvvxHCoZMM
4yfMJi+ke8zYaXE4UeEUEd5SJU6YpBAPoCXGDdNTdosWJJXkh4d5uEfSrd2wqzwQS+VROJyXybNw
kmEFpMlyxLoI75cXyRXWh9jD0nY5KZsW0K5KT1qqDKUj+HDlbiVCy/kMpYLezyuVRcpjfKnygpJY
ZnKYBFUSJM5gLVlMc8mbTR3RK3xNOw1GN52hwabujRfowKY912sKh6SwxZAgIx4ElPTGOiPQOxeL
bWOnMpXg6iBxOvY92dB0K/wxXIjFsiLTYkIVY4VU1VRSrGlqSJMpgoLwloWrClLCNakj0zoC2vTG
mBGJcaTOmVTyU56kXLOuIzJ2OZCQsnC5Sh2KQ/VTt+xX/Kpby6U9aD96Gx0oD9TuoiPkEdpkOkue
pa2iy5Xl6vO0Rq7RUhhhCHYP8aJub0dC2IUU4W0kjH2VYcoIdbB9MpmEE5WpasT+kPKYukZJLoOy
RIN3RmSYaTLwazKUDCN/E0+KbZfENrGS1zd+gf6GXNar8RSGrta28JBfNmfCgnC6XGz8Ur1YkqWQ
Mfi3FC4RmXZkcsfYrDAD19ioS66Ll5g5VplAWbiTJoHFK91I+pIB0jAyQhpsmUQmSxHLPvKKZPfS
FPkmWij3p7fRsHwnHSmX0ymyxRQ8MSRldnsn9ZMZYkjTF2aPgUFDLoNG860B5c1npfKWXKMgnCjt
TICd1vUJ1clqe0dnbO/O/UWuEbaANylR9+Z5e3g5KSMtE8fI3rA173DqgOU1Bw/WvHzw4MtkMqkW
k0W1WCsmkbXspGiM/l00Evb3KGEkSUwQq8RqMYGsJ1PJNLI+ZjVNT6RBInQMe6w7ZctOWKom2mSi
6O2ZRfEAumKOp9VumunHLnATY9iGO2HBTGPoLTa0li4i6aSjOCrOCrGILK6veOCBCl7f9PXfm5oa
2Bvi7hkTJkw3qwn1Ji8ckArjwik2z07Qd8rrodqeZteILdHbXuuc2J7lprUabWMKt1iZkvzwDYoV
0r1WPT0b8tKHWe+wlVsjtvus99kqbDbZOsIywjbCNTx5qmWK7X6rUkbKeOY1hrmoTIImLz0tvFzm
E8tEOVlLJpFpZNXHh0h7sUKcrTn4xp6XDx5MJdVkusEuMVmsaBRPjhY1EhON0YvNMb62+B4wfU8a
PBIuSE2had50T5InOT0pyRPyerRE2KlKO61LkzRPYjLqaV4JmE1GT5Kuyh4LpseMVNRZklTSMjEN
LpcklJRcX8JwJpWMyNiVnGbMSn9qcqo3JSU1NSWt2F3s6e3u7RnmHuYZ7JvonuiJ+BzXggAvDTqv
RbVJiUHsQDLpmflTpszfLBbRgSSbJC5bftvC8HFR/krne8Zgj5GTyoeLxeJy0we8/t2PnnyjfcKi
xWI4mVMxBAisbD7L2/OLkA3PhdtBiLmSnZrF52du8jZzv52808l2htY7q9v6NIs/VYZUr90lezPa
6p9G605E64yYpSXXiurivH7+WiiTHx5akUNK0kt8Jf6SwADfAP+AwHCtLH20b4x/TGBkcGrarPRZ
vln+yYFZgZnBuZa51rm2Bf4FgQXB1ZY11qd86/zrA+uCWy1brVtt29O3+7b7twe2B9uWGc7d8DhG
nO9vzenaZDs9LKaueSQW9hcw9kHl15Mf+82IeVt+/JM4JT78rfjLsmXEsuDBh0ctWfX5URIg9krC
+FZR1/nGgYO73ZIcLDhc+8M/iotI74G3Dh3UZ6AvmP+nXWcuhoAYkTGfakbGhWG7FDPtN6IHbuSK
fqK0RhtaWmMfOmr4XuAQvnGEOePzLkUL8smusPqTn9Z4RDjFIqEbPvrqILbLsHfNZ/nbvB6cUBhO
cloUyoAfsFersDRB8WglhsdLuGZDCi4ZZj7/lXBiReKGxFgEEMtmnMGWuVBLFs9/9LH5ZLE4KPaJ
18VBXt+4eO+GDXtxUeNi8bY4RIpJdyDQHUBZafgcMiM8QEqXFZmnM64oslZs0RhnajHnzFJMkWrF
qoZIaTpSK1hJOoA1pHGKkuGKFKtFU5XYG4UsMtgMbqhDDY6MKq2xGAuryRcw+HK41UUV/GsP9c8e
i4QPo+amOnVxnetaSAtoAa0L7UG78B68UMvX8rWwSWPoGD5We42+rNVoNVoKpxpXFVXlFsnqocmY
xLzcrbjUFEuKNZu2xWzWloeUdtY8ezEtxgJWwPOlfDlfKVA7acWWHvb+2If1473VARYjFxhJR+Kd
7E4+RBoiD1FGqndayqyzYBaZRWfiZDZZnqhMVqdpMy1TrLOs9+F9yv3qvZb7rUvkh5RHra/SffgK
e42/rLxhLW11iUZEYSy6k3sIJUDmECCUzBQbRS/xD3FJ9OL1V99m3Y3/hlw26+oKw9cMbz7L3mGV
oEEIng63UyXw+i3wp6Sj0gb7MWfgsP+DtA2Zh5zVVshMwmSbarN096PN1TVLb4zWXYoWFDhj5v6c
mVX+9cLlCyUtM3VgXnb3QPdgj+xbA7cGywJlwZmBmcEHAw8GK7KfCDwRfDrwdPDFwIvB/YH9QXeB
L99/iy/sv8M32D/eF/E/5Kvyr/Qt92/2bfTv8tX4dWOGtmbh3UnIGSyyE7MM2yZY+LNSC91ccc+o
2yc+ZuSm/fYs3nmSOEjGhw//ds67d875ai7JIzZyZeCAXreumJHzSNPireVlH2x+57W0O2/r0IE4
09K/Nd6603yWj5FcYIE0uDGcKm2yHnPAJne141Dqs8nHvNgzIZxsVW0pummOCy7FgjCzvnEhf89t
vojPSFtaawFulweNnNrwKpkZWdnuoDOIMGf+/DlzKisrB+yZd5Ro4vLReXsGiHWk/MttGzdue37D
hudp/bgy8apoEk3i1bJxmyWXEcUYsipileCFzuEUOExOMPth2wltk5NtSjrkrE6Re9rA1fXnGdWl
C/r3F/L33J26yMimfrJyZlx9XW7FivqvvG31c8+tHromPPTFu8RxsZ0MI3nDX2DdxacF+S89/fRL
BR3FKb+fdCZu4iad/Yb2jG4+y+2SC/QYr5I2wTG7cxM/plTbD5Fn0cXARsMpPS1dDV4Z2mKkM+cu
nYvq537ilRkTmfI0+lJY4MHrmbfVKNoO2DXvqLhMtKNzd282eDd7/nyspcN/jG4eP5r0J0iQ9C9r
fN/gnvEf02uuMeP9PqlwSzgI7j8T9bBygm+wko+TNyQcslanpbqp4rZBL2pzdE0z+1d3XenH4NwF
Iw9N75FudNIdNEtU1zEtADymeVxrfN22/ol7vlm4SCwSx8RLpJRkEIV0F8vvi0z+lU4Lyx988JZe
IprfkRSRJJJAuoiDK8sXzptpSDUbAJdKLkiE28NpOidWZZNENsCzdmm3RhNlkFVus/V2WFyxcmur
T7AYtq9btLFbXV0sxT9X0BjVLxh3BfJJmFfJVQotI+7MDCmdxDxFprOwqFNxIS59d2A3UiD+KNbt
2nX4I8n19869BjVD40aMEBj06kumXEUfbmfzIQ3aQmk4K82B4D7sOeHdkJC+yXpMPWTbnbkp4RM4
hllWsNnD7kBPqWtOq0Uw+nIuJmXx/QXDmefvua1dpF1LNp8BRZ0MKScVmd7lp+IfXldmw60Dds07
Ii4R65F5uwaQyeIFUTulbvyYPaNqtkRnLbh/TsWCBW+MG01uabhKbh49fmujU3wnzgaCJKm4aN0W
lLasXrdhy6rVW4DADgCeILkgCYrCyTYGRDuVcMx9SH/WTqgN+jptNoduBNSxmdwteumcGcPm74l4
q7wx9SxydsrKjs0ck5PGhPbwBFFt0939OlRUGVP39ldmHnyfbm8aNousXTkzJTP7xbVNJyVX07Zx
ZRfMd3kBNXph3BXLCdul07CbPUs5sTHQFb2xW7SgpdYQVgerEbVCrVLZTz5+Byk3riHWscjVjZJL
fNoyrvmSCzR4IuwyM9rd8GxrSmsD/ecp7TkjpY140cu83Ct1lftjf3kklknD5bvNpHYR3svulSrl
JfgQe4Q/Lm/AVXy19JS8F1M81MO7KL1oXz5AGUbLlEk0Qify+2gFvZcvUB6hS/jjyu/oGv6U4v55
cruDlJP1ZGPTaTpIDBKlYp3kanyZPNUkmjaTD0X72BhauOJ7FZ6lRrev3bEJq4N5hFfwKt7CCJMJ
kuvHqDFrtgPIe1glhGBKOCfVnaAyGQKSnOw4FTiWiYd8u9MSZXAlWBWb1M9lS+jnT7Wl61l6Y2mN
w7hjkW7MnsZuRggUq/fmdet2zrgjWOAscRrBdT4JO/zZ+dmDsyuyq7KXZ7+ULZcRU+5uUwFanU7Q
GbNUzpaKdoGH7ev1esVbh0Q1IX0Glc+iojo8ZFKFqCaTe74wae4u3Dp5xoWzTcNoP1tayn3Ttm1o
+oT22zft+aebTrLIlrsjFdCqs6zyn3R297/W2XP/uc66/xOdfWpFq86yyBZDZVtsaDarNPPQ9uFE
aVMCbLIeMvLQno6B2NPd9Rd56CudE3t4+xoR5PUV8+tTUPrWfQsX3jdvwYJ5JEh6i9fFGfGZ2Ev6
YuULmza9YPwTEO+JqIiK98iNxEVcxqtGKewQw/gYVmn6ma7h9J/8zCF7NfkMd6en9LSETW9znVfW
z537pasJXWNFiz9OvK6jNMHgyXUueYtxq3bO/Pmbm/ZI2pbrHDJ2Nny06WlMWWGUVYITOoc9Trsq
yYAHLE/aD6m7ZU2ygaInGGqXaKidYt4oM+e6cR+pzrwbnU9+KaYkjOaV5T22yuhP790LE9q1xTyP
++XfNzWyyGszJyI3dGRq81k2jlVCNnwaDtus1G4p9vl9XJIVlTOt2O/3hWI5lxkpuA67TyRvcLIN
oUM/5V13pA6xu+TBGbe2NWz3iei5n2de3xuxQ0LSz2/i2VvyS8Vi5JdjVFXVVIvFarGpDp6ZYk2x
pdiTHTcoHdQOWgdLB2sHW06gROmqdtW6WrpYu9hK1QHaAMsAaz8zC9+n7FP3afss+6z7bCG7ZJft
il21azZLZ1uPnLtzVCNOvi4xY55f3myLJWbFxrRLmvPR3eXjS8f2IIlviCuiYdY3C6d9MXfK1P4z
enx74FLj+E9Yd3ExP7+wKLeDRc3c+MLuPZmZRO/UqUtJfp5N8W3+/a4dPoOvqQC4hT8DiTAjnGLn
igM3OcluZRNoikWlKgObnmAf6oqZktIa3UhHnMYiwfTLdtMv1/3kl+uil7oZZsUwKck9oEei8VpI
dOgO52A6GAe7IzSCsYEapt7l6UqcwYysIsNdO2khuUcsu2n0a+LIiZd37eLPiIPNIEKDOjfDyyfI
KQLkJiCwsfksl1jErLSnOhCI9ZTrWFK1TnYnSBQSHTZnX2oDPSUWg8XM3bmCn2xGapURGyY6g26X
Ue1IijH3WlSWtZFMpnanp2+HiirDBN/+HzMOfkD20B0Vo8Q3HR65LzUza8damnN142bTbhDwA3Av
i4AEH4az0bibTNMJ5cYKqQSSke1JIYpwhkvcqDkykPUTezaAH2jLjZ1owb+pNpLwAuO9mjrVaYDm
0zAdRstpFV1ON9KaFjpAD9Bj9Bj93KSL9CL1cqDEhhpzQyJJwxSWBW1ILuawYuhESrCE5St9oA/p
j/1ZRLlfeoQswUf4Emk1rCZrcS1bxddJ2/AVshfbtOZaJOgn5SSJeMgk0VfcxyKNDShd3WiMvh+A
nM4iYCW/+kUO3CmWA3cycuBORg7c6d/mwGf+ZQ5sVAT+O9Lfv7q1gFZEi3i+1tdMdO/WpmuLNJN9
vIbXaAfoAX5cO6Z9Tj/n32pJHupCF0vguqTLupKgujSPJYu0obk8R2qn5KptLCFrnr0Iikgn2pV3
kbrInZUbrT3sfWks5e2r9LOOwGFsmDJKHWoZYb3bXk4jbByPSBE5okzQIpZ5tILN4RVShVyhzNUq
LI+QJdJvlEfVhy2PW5fZn1Sesi63b6XP41b2PP+98ry61bLd+grZK72i7LW+S+rwEHtfqqcn8WP2
CT+v/E39q+Vr6yhTWKnE+CNBCwn2I6Nr95Pc2v1ktDgp5u+vFfNZpLERWROjjVc3Im0ULdqrsQhY
yPxwHy3dAhY1XVHBWGmqJEtKuixLLN1Q3XSKkrFixtuZaTohEFIlBMbIGU02W4TLxGJtlZ2jxUyU
1rh+iuHrTtRdq7L/10X4CaBD1dGvBjBPLcRu6i04UB2Co9VxOF2dgw+oi7EKl6rL1DWwHJfjGmm9
ukHdiC+pNWjQm6pBB/AAHlWPqsfwGJ5Rz6if4+f4rfqt+gNcxB+kZrUAqZVZFdQSaRpLUxI1v60N
zWW5ShutE+3KuiqdtHxbL1rKSpVe2izbw1BFl7FHpWVKlbYGVtF1bK20TlmtPSfV0DfZm4qhV0fZ
UeWA9jEco2fYn6UzyjHtS/icfsu+kr5VPtd+hMtSlzIoU02hqabUyB/EdFJ5/itSKaaTbeKhxh/F
Q7Q7zRR7yMCmM01vkXHiGWPeeUUfnsAi4CDF4Vsc6eDgzGK1od14iuWXRsgBDmO6OUJ2jeoctA3K
Jwi7dYfdoiqGRVIZ6K1Cu05e5oQzDVSsamaUOv6txJJKZMUU1ZafDFaYDqYT6Vz6MK2iT5pGa891
RutEi9FKZkRFzrnEZa54iJu7JbfchreR2sjGHLsRi6ViucRe4ugNvckAHMB6897SJDpRepg+zB+W
ltiW2NfQ1Xy1tNa21r6Nbsft7Hn7847/ILX4GqtRa7Q3LXtte+3v0Q9sH9jfd3xEz9OSa4bNTmIP
sPQgXlJO2hMg5SKn7/6njlaMuiNJY5EmhV65Wvz6qr93KfUDMZ5IYX1YBFR4NJyipFOkaJi8kLIJ
duMmrhhzACTtf5l3v+SQaFnd4QLntfuqP3/uLtxrBB0mT6Hl8nx6r/wbeaWsADoUnehUR53pXLdk
YY6SZylRelgGKHdbfqs8o7yM+5UDeFQ5hmeUsxhVvOZA3EbKW0SC8/B40y46qNFDBzV9wCINTeua
oYGWG0+rkV38FA6BdMgM60RPtUIiey7V+lyiDxy+2CNmJ6KfRvUDZv5K3IYjzM4yyAj7i4wwLclj
UGFBMT81dXdk2jK7IjueGjN8x7hpuyLTljlk49Ow53HIpcG9u0iIUvdb77jWLDWfmKNWfopeiT3d
9hxs/cXTbe7gSU4bBL0SjVUJJKNKkA19womQqto89pxk16I0yRbs7c8c2tZIIaMFl7odPny4sdvh
jhB2JqcFNgV1usGW/axbDu5O8eV1O1dQYMQierSgIN8oDchGbaCoU+fiwmDrp2u3ls1qQedYucDn
I+vKyz8iCWbTLB2IcqN8UF5u1A9S03oNGvTqXcPNRqyS0FpNuGs4UMgF4D3NLM8LY8KJkldlNrBZ
yCKHakvs7XYOTWntfWO3w6Z2hBM9Kk2wb6KnNb6BwbMubbduNfrf2C2qfxMrcoSdF1MPpNakVqVW
pVakRlLDqQoxHxnD64seP5U9TholwQHvlnahQqwR08Samhqj+iE+JW2MCsjV63r9ErAjUN76bnv6
/j+/715h0LO1jdugBrfBFqMt7TGegwTAITALNThOowB8BYzjK+BLvgI28xXwKF8Bo/kKeKb1+3wF
LPx379VnW4znfgCkjqBJXqjlZ6Bc2gK1/L7Yv7Tip36axxVCLfdCrXwZaqVdUCsdgXJ+OraWcqCW
vw0r+TzQpEXG3SgA5UOjZv+fg5fDcL4PdrA3zPVoPgOGYyVkm+1dsIO+YeRBAHxIrK0Mg+3Gdr4o
9j2TJ9/BDvY2TMUPIZXvgo28M/jlCdCP54CfdwYv22ZYk+vG0sLLOOKII4444ogjjjjiiCOOOOKI
I4444ogjjjjiiCOOOOKII4444ogjjjjiiCOOOOKII4444ogjjjjiiCOO/1cQ/71DHHHEEUccccQR
RxxxxBFHHHHEEUccccQRRxxxxBFHHHHE0QrJeB/bBcj9n+6bZFEKZW5kc3RyZWFtCmVuZG9iagoz
OTEgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9BQUFBQUErRGVqYVZ1
U2Fucy1Cb2xkCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5ODQK
L1N0ZW1WIDkxLjc5Njg3NQovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAovRm9u
dEJCb3ggWy0xMDY5LjMzNTk0IC00MTUuMDM5MDYgMTk3NS4wOTc3IDExNzUuMjkyOTddCi9Gb250
RmlsZTIgMzkwIDAgUj4+CmVuZG9iagozOTIgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2Ny
aXB0b3IgMzkxIDAgUgovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL1N1YnR5cGUg
L0NJREZvbnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8L1Jl
Z2lzdHJ5IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9XIFsw
IFs2MDAuMDk3NjYgMCAwIDM0OC4xNDQ1M10gOCBbMTAwMS45NTMxMyAwIDAgNDU3LjAzMTI1IDQ1
Ny4wMzEyNSAwIDgzNy44OTA2MyAwIDQxNS4wMzkwNiAzNzkuODgyODEgMzY1LjIzNDM4XSAxOSAy
NyA2OTUuODAwNzggMzQgWzU4MC4wNzgxMyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4Njcy
IDgzMC4wNzgxMyA2ODMuMTA1NDcgNjgzLjEwNTQ3IDgyMC44MDA3OCAwIDAgMCA3NzQuOTAyMzQg
NjM3LjIwNzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4NTAuMDk3
NjYgNzcwLjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDAgMTEwMy4wMjczNF0g
NjggWzY3NC44MDQ2OSA3MTUuODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2NzguMjIyNjYgNDM1
LjA1ODU5IDcxNS44MjAzMSA3MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2IDM0Mi43NzM0
NCAxMDQxLjk5MjE5IDcxMS45MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkzLjE2NDA2IDU5
NS4yMTQ4NCA0NzguMDI3MzQgNzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMgNjQ1LjAxOTUz
IDY1MS44NTU0NyA1ODIuMDMxMjVdIDk3IDMyMjkgODM3Ljg5MDYzIDUwMzcgWzgxMC4wNTg1OSA3
NDEuMjEwOTRdXQovRFcgMD4+CmVuZG9iagozOTMgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29k
ZQovTGVuZ3RoIDM0ND4+IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5NF5AeQpBJCIhAkFn2oNB9A8ECR
ikHGWeTvK2ZoInUB0hnu+F4zI7IyL23vufhwY1OB521vjYN5vLkG+BW63jKluekbvxK+m6GemMjK
vLrPHobStiOLY87FJ3T97N2db1IzXmHLxLsz4Hrb8c0lq7ZMVLdp+oEBrOeSJQk30DKRvdbTWz0A
F9i2Kw1Y3/v77pJVT8XXfQKukRWlaUYD81Q34GrbAYullDLhcVEURcLAmn/fj9R1bZvv2qE6SHgs
pZYJ0pEoIjoTnZDUCSk4ImlNVCAFKVJ0QNorpMN5oewlT3istdKYZ3V+5HjGpuNlRp7koiSSWmPl
ZB0SkWeoqHj+S4dFihySMqQz96QMSRnRxfekjCIq5pRcJyxWQbqQCtKloThJuV6AIi//dtmBx+Ca
m3NgPS4KDmsZU2/hsUvTOC1dy/MLuGytPAplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlw
ZSAvRm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xk
Ci9FbmNvZGluZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFszOTIgMCBSXQovVG9Vbmlj
b2RlIDM5MyAwIFI+PgplbmRvYmoKMzk0IDAgb2JqCjw8L0xlbmd0aDEgNDc0NzYKL0ZpbHRlciAv
RmxhdGVEZWNvZGUKL0xlbmd0aCAxMzA4Nj4+IHN0cmVhbQp4nO19CXwUVdbvuVttvVYv2ffOQtgS
EgIEUNoIyKZGBSRoMEAIiyJoBITIhEUSIjCsCYgRogJiUIyImEDcIwqBGR2IDgPzOUoUl4iMw7iE
7pv3bnWCwZl53zfvvd/v+7336/9JV1Wqu2+dOvfcs91bCSAAsMIyIFBw6x1pGfcN+doCgLYAwMTp
c6fOj12WtQ4AtQHArukLH4qD2dHZAMwOgHjR/JlzH+i/cA4A3gAA+2ZOLZ4PMsgAID5vnnnf4qKY
r/4YD5DZCjDg8KwZUwtT8sbdCoDuBoABs2bNmGrZGZkAgAb9z/YTZ8196OHtof0YwJwagFtO3zdv
+tSaI/sHA5gfBki5b+7Uh+eHJUgPAMBPABB3/9S5M+Lzr/sagAwFQKfnzyt+qOMsTAZAYeL9+Q/O
mD9E/isAyHYANgsAMCiAOzqAAAJwvkLGQy+YBWbAYIfHQQGgbhwCClAgYKDjj6K9fwIEIM/l0QBW
/uNH7bdZ88SZ7nC+YpzBU+rxl3OK77EN/TvEKsY7f2n/MLtr/+NHvnHWPPUcgOCsq21qRRuAAbBM
9jgAignsycdQhB0A2CQRolCMKQAQL4C365q5RSMKwQtxV4jk4i60XZ6LzhcA6viko/MD4grizlwB
CYALKIi+i4M4oMY+FQbBYLgOcuFOWALPwUvwKnyc4LiCrpCODuMTSdDL+MQNcDtM7fYJEJ/oOP8r
ejtAX68JeynspV/L6B/xqiwxSjCC3nH2Opw0urDOe9ukuPfz4vv0/tWvcXY5rg5y6yyL4+o7OnIn
0UiWV8ei6kiSUkeTPJ/+qzc/7dN7bO6kuDr/iOGdrY4oGN6n99g7JtXhJPHb8Lz4+D69Rww33hMX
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
yyLtRmn+H1mWohHKdHvomACnL7zcIDj/uaFBVPy6eHz1RcE0OiDqf4JHySe5IBX6wGRvWNrI0F5K
T3ukW4noqUKspCTGqAnJ4/r+wmpThtgaj0F4QyNjPc8l6qgc+rze8yU7bA2RExvDo+NFuSkjQ3hk
e1uGva1Tzp3yHDhg4FVmu6TerYDMMt0eUUQWAr4zKuWWlfvrpt+MD4gb6pQ++bmhQXJ1ynlClDNF
3E7X7XV1A/4KAOhJ4/+vBP550Zp//H9B8nZ4QLoOluNMeJfEQh2JhV3ivHQQzuA1sAOfh0K8Bs7i
AwAsFMpZKHzKQqGKhUI1C4VCFgo7WCisZ6Gwl4WCcQV8QKxMDUC00/16bDHY2VI4xqqgWEqFY8wK
x+h2OCZlQrFE4Ri+W7w6qtgwOEYXwDHpAhxjPjgmjYNiekqsmQBg6+EYc0E5Pd/Rzs7CAdGm/JWY
b/3PQS9ACXPBYVoEDzAXPEDb4AH8IaSJY+aAwzgb3sLZHWfp04FjuRkOi/P0c+Pzh8XnyBg4THvB
POKBgcwB+2kjXCetgYm0EYaIY5op4oZ/HwoIH/2v8WtZdkH0z//O9f5vQTqIwv87rx9EEEEEEUQQ
QQQRRBBBBBFEEEEEEUQQQQQRRBBBBBFEEEEEEUQQQQQRRBBBBBFEEEEEEUQQQQQRRBBB/Pv4V88p
BBFEEEH874IC1F37wuvE/r+bryCCCCKIIIIIIogggggiiCCCCCKIIIIIIoggggji3wdbCWlME3+n
D0BuhLT/AfiHDZIKZW5kc3RyZWFtCmVuZG9iagozOTUgMCBvYmoKPDwvVHlwZSAvRm9udERlc2Ny
aXB0b3IKL0ZvbnROYW1lIC9CQUFBQUErRGVqYVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4y
MjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTgu
Mzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3
OTMuNDU3IDEyMzIuNDIxODhdCi9Gb250RmlsZTIgMzk0IDAgUj4+CmVuZG9iagozOTYgMCBvYmoK
PDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0b3IgMzk1IDAgUgovQmFzZUZvbnQgL0JBQUFBQStE
ZWphVnVTYW5zCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQov
Q0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9T
dXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUz
MSA3NzkuNzg1MTYgMjc0LjkwMjM0IDM5MC4xMzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3
Ljg3MTA5IDM2MC44Mzk4NCAzMTcuODcxMDkgMzM2LjkxNDA2XSAxOSAyNyA2MzYuMjMwNDcgMjkg
WzMzNi45MTQwNiAwIDAgODM3Ljg5MDYzIDAgMCAwIDY4NC4wODIwMyA2ODYuMDM1MTYgNjk4LjI0
MjE5IDc3MC4wMTk1MyA2MzEuODM1OTQgNTc1LjE5NTMxIDc3NC45MDIzNCA3NTEuOTUzMTMgMjk0
LjkyMTg4IDI5NC45MjE4OCA2NTUuNzYxNzIgNTU3LjEyODkxIDg2Mi43OTI5NyA3NDguMDQ2ODgg
Nzg3LjEwOTM4IDYwMy4wMjczNCAwIDY5NC44MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45
MzM1OSA2ODQuMDgyMDMgOTg4Ljc2OTUzXSA2OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0
NjkgNjM0Ljc2NTYzIDYxNS4yMzQzOCAzNTIuMDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcu
ODMyMDMgMjc3LjgzMjAzIDU3OS4xMDE1NiAyNzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2
MTEuODE2NDEgNjM0Ljc2NTYzIDYzNC43NjU2MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4
NCA2MzMuNzg5MDYgNTkxLjc5Njg4IDgxNy44NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45
MDIzNF0gMTE1IFs4MzcuODkwNjNdIDEyMSBbMzE3Ljg3MTA5XSAxNTMgMzIyOSA4MzcuODkwNjMg
NTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSAwIDk2Ni43OTY4OF1dCi9EVyAxMDAwPj4KZW5kb2Jq
CjM5NyAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMzM3Pj4gc3RyZWFtCnic
XZLJboMwEEDv/gofk0PkBZIUCSEFKBKHLirNBxAYKFIxyDgH/r7yTBapB2w9MzN647HIyrw0g+Pi
005NBY53g2ktLNPVNsAv0A+GKc3boXE3wrUZ65mJrMyrdXEwlqabWBxzLr6gHxZnV745tdMFtkx8
2BbsYHq+OWfVlonqOs+/MIJxXLIk4S10TGRv9fxej8AFpu3KFowb3Lo7Z9Uz4nudgWtkRTbN1MIy
1w3Y2vTAYimlTHhcFEWRMDDtv/8RZV265qe2GB0kPJZSy8STypGCE5KWRDnSIUU6RUhHyksVUUR0
RIqIcqQs8jW1VjphsQrS0NulMkC7m8fhbvVs4gVLyIzs9lhXviIpEtEpSYYkST4h+QT7ex9+22s8
DClyTz0eFPmohPtNk5a8aZGIvz8/58dwmqu1YBw+BhyIH8Vg4PFe5mn2Wf77A2zyp8UKZW5kc3Ry
ZWFtCmVuZG9iago1IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNlRm9u
dCAvQkFBQUFBK0RlamFWdVNhbnMKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9u
dHMgWzM5NiAwIFJdCi9Ub1VuaWNvZGUgMzk3IDAgUj4+CmVuZG9iagp4cmVmCjAgMzk4CjAwMDAw
MDAwMDAgNjU1MzUgZiAKMDAwMDAwMDAxNSAwMDAwMCBuIAowMDAwMDUwMjAxIDAwMDAwIG4gCjAw
MDAwMDAyODcgMDAwMDAgbiAKMDAwMDEwNjc0NyAwMDAwMCBuIAowMDAwMTIxNzA2IDAwMDAwIG4g
CjAwMDAwMDA2OTIgMDAwMDAgbiAKMDAwMDAwMDMyNCAwMDAwMCBuIAowMDAwMDIzMTE2IDAwMDAw
IG4gCjAwMDAwNTA0NjQgMDAwMDAgbiAKMDAwMDAzMDEwNiAwMDAwMCBuIAowMDAwMDMwMTgzIDAw
MDAwIG4gCjAwMDAwMzAyNjIgMDAwMDAgbiAKMDAwMDA1MDcyOSAwMDAwMCBuIAowMDAwMDQ0OTc3
IDAwMDAwIG4gCjAwMDAwNTA5NzEgMDAwMDAgbiAKMDAwMDA5MzU1MiAwMDAwMCBuIAowMDAwMDkw
OTYzIDAwMDAwIG4gCjAwMDAwNTExMTcgMDAwMDAgbiAKMDAwMDA1MTA0MCAwMDAwMCBuIAowMDAw
MDUxMjU5IDAwMDAwIG4gCjAwMDAwNTExODIgMDAwMDAgbiAKMDAwMDA1MTQwOSAwMDAwMCBuIAow
MDAwMDUxMzMxIDAwMDAwIG4gCjAwMDAwNTI0MzEgMDAwMDAgbiAKMDAwMDA1MTcwMSAwMDAwMCBu
IAowMDAwMDUxNDczIDAwMDAwIG4gCjAwMDAwNTE1NDUgMDAwMDAgbiAKMDAwMDA1MTYyMyAwMDAw
MCBuIAowMDAwMDUyMzIyIDAwMDAwIG4gCjAwMDAwNTE3ODIgMDAwMDAgbiAKMDAwMDA1MTg1NCAw
MDAwMCBuIAowMDAwMDUxOTMyIDAwMDAwIG4gCjAwMDAwNTIwMTAgMDAwMDAgbiAKMDAwMDA1MjA4
OCAwMDAwMCBuIAowMDAwMDUyMTY2IDAwMDAwIG4gCjAwMDAwNTIyNDQgMDAwMDAgbiAKMDAwMDA1
MjYyMSAwMDAwMCBuIAowMDAwMDUyNTQzIDAwMDAwIG4gCjAwMDAwNTI2ODUgMDAwMDAgbiAKMDAw
MDA1Mjg2MiAwMDAwMCBuIAowMDAwMDUyNzg0IDAwMDAwIG4gCjAwMDAwNjQxNzkgMDAwMDAgbiAK
MDAwMDA1MzcyMSAwMDAwMCBuIAowMDAwMDUzMDE5IDAwMDAwIG4gCjAwMDAwNTI5NDEgMDAwMDAg
biAKMDAwMDA1MzI3OSAwMDAwMCBuIAowMDAwMDUzMjAxIDAwMDAwIG4gCjAwMDAwNTM1MzkgMDAw
MDAgbiAKMDAwMDA1MzQ2MSAwMDAwMCBuIAowMDAwMDU0MDU0IDAwMDAwIG4gCjAwMDAwNTM4ODAg
MDAwMDAgbiAKMDAwMDA1MzgwMiAwMDAwMCBuIAowMDAwMDU0ODMzIDAwMDAwIG4gCjAwMDAwNTQx
OTcgMDAwMDAgbiAKMDAwMDA1NDExOSAwMDAwMCBuIAowMDAwMDU0NDM1IDAwMDAwIG4gCjAwMDAw
NTQzNTcgMDAwMDAgbiAKMDAwMDA1NDY3MyAwMDAwMCBuIAowMDAwMDU0NTk1IDAwMDAwIG4gCjAw
MDAwNTU2MjggMDAwMDAgbiAKMDAwMDA1NDk5MiAwMDAwMCBuIAowMDAwMDU0OTE0IDAwMDAwIG4g
CjAwMDAwNTUyMzAgMDAwMDAgbiAKMDAwMDA1NTE1MiAwMDAwMCBuIAowMDAwMDU1NDY4IDAwMDAw
IG4gCjAwMDAwNTUzOTAgMDAwMDAgbiAKMDAwMDA1NjQyMyAwMDAwMCBuIAowMDAwMDU1Nzg3IDAw
MDAwIG4gCjAwMDAwNTU3MDkgMDAwMDAgbiAKMDAwMDA1NjAyNSAwMDAwMCBuIAowMDAwMDU1OTQ3
IDAwMDAwIG4gCjAwMDAwNTYyNjMgMDAwMDAgbiAKMDAwMDA1NjE4NSAwMDAwMCBuIAowMDAwMDU2
NzU2IDAwMDAwIG4gCjAwMDAwNTY1ODIgMDAwMDAgbiAKMDAwMDA1NjUwNCAwMDAwMCBuIAowMDAw
MDU3NTM1IDAwMDAwIG4gCjAwMDAwNTY4OTkgMDAwMDAgbiAKMDAwMDA1NjgyMSAwMDAwMCBuIAow
MDAwMDU3MTM3IDAwMDAwIG4gCjAwMDAwNTcwNTkgMDAwMDAgbiAKMDAwMDA1NzM3NSAwMDAwMCBu
IAowMDAwMDU3Mjk3IDAwMDAwIG4gCjAwMDAwNTgzMzAgMDAwMDAgbiAKMDAwMDA1NzY5NCAwMDAw
MCBuIAowMDAwMDU3NjE2IDAwMDAwIG4gCjAwMDAwNTc5MzIgMDAwMDAgbiAKMDAwMDA1Nzg1NCAw
MDAwMCBuIAowMDAwMDU4MTcwIDAwMDAwIG4gCjAwMDAwNTgwOTIgMDAwMDAgbiAKMDAwMDA1OTEy
NSAwMDAwMCBuIAowMDAwMDU4NDg5IDAwMDAwIG4gCjAwMDAwNTg0MTEgMDAwMDAgbiAKMDAwMDA1
ODcyNyAwMDAwMCBuIAowMDAwMDU4NjQ5IDAwMDAwIG4gCjAwMDAwNTg5NjUgMDAwMDAgbiAKMDAw
MDA1ODg4NyAwMDAwMCBuIAowMDAwMDU5NDYwIDAwMDAwIG4gCjAwMDAwNTkyODUgMDAwMDAgbiAK
MDAwMDA1OTIwNiAwMDAwMCBuIAowMDAwMDYwNTIwIDAwMDAwIG4gCjAwMDAwNTk2MDUgMDAwMDAg
biAKMDAwMDA1OTUyNSAwMDAwMCBuIAowMDAwMDU5ODQ4IDAwMDAwIG4gCjAwMDAwNTk3NjggMDAw
MDAgbiAKMDAwMDA2MDMzMSAwMDAwMCBuIAowMDAwMDYwMDExIDAwMDAwIG4gCjAwMDAwNjAwOTEg
MDAwMDAgbiAKMDAwMDA2MDE3MSAwMDAwMCBuIAowMDAwMDYwMjUxIDAwMDAwIG4gCjAwMDAwNjEz
MzQgMDAwMDAgbiAKMDAwMDA2MDY4NSAwMDAwMCBuIAowMDAwMDYwNjA1IDAwMDAwIG4gCjAwMDAw
NjA5MjggMDAwMDAgbiAKMDAwMDA2MDg0OCAwMDAwMCBuIAowMDAwMDYxMTcxIDAwMDAwIG4gCjAw
MDAwNjEwOTEgMDAwMDAgbiAKMDAwMDA2MjE0NSAwMDAwMCBuIAowMDAwMDYxNDk4IDAwMDAwIG4g
CjAwMDAwNjE0MTkgMDAwMDAgbiAKMDAwMDA2MTc0MCAwMDAwMCBuIAowMDAwMDYxNjYxIDAwMDAw
IG4gCjAwMDAwNjE5ODIgMDAwMDAgbiAKMDAwMDA2MTkwMyAwMDAwMCBuIAowMDAwMDYyOTU2IDAw
MDAwIG4gCjAwMDAwNjIzMDkgMDAwMDAgbiAKMDAwMDA2MjIzMCAwMDAwMCBuIAowMDAwMDYyNTUx
IDAwMDAwIG4gCjAwMDAwNjI0NzIgMDAwMDAgbiAKMDAwMDA2Mjc5MyAwMDAwMCBuIAowMDAwMDYy
NzE0IDAwMDAwIG4gCjAwMDAwNjMyOTggMDAwMDAgbiAKMDAwMDA2MzEyMSAwMDAwMCBuIAowMDAw
MDYzMDQxIDAwMDAwIG4gCjAwMDAwNjQwOTQgMDAwMDAgbiAKMDAwMDA2MzQ0NSAwMDAwMCBuIAow
MDAwMDYzMzY1IDAwMDAwIG4gCjAwMDAwNjM2ODggMDAwMDAgbiAKMDAwMDA2MzYwOCAwMDAwMCBu
IAowMDAwMDYzOTMxIDAwMDAwIG4gCjAwMDAwNjM4NTEgMDAwMDAgbiAKMDAwMDA2NDQ4NSAwMDAw
MCBuIAowMDAwMDY0NDA1IDAwMDAwIG4gCjAwMDAwNjQ2NDYgMDAwMDAgbiAKMDAwMDA2NDU2NiAw
MDAwMCBuIAowMDAwMDY0NzkyIDAwMDAwIG4gCjAwMDAwNjQ3MTIgMDAwMDAgbiAKMDAwMDA2NDg2
NiAwMDAwMCBuIAowMDAwMDY0OTQ1IDAwMDAwIG4gCjAwMDAwNjUxMDQgMDAwMDAgbiAKMDAwMDA2
NTAyNCAwMDAwMCBuIAowMDAwMDY1MTc4IDAwMDAwIG4gCjAwMDAwNjUyNTcgMDAwMDAgbiAKMDAw
MDA2NTQxNiAwMDAwMCBuIAowMDAwMDY1MzM2IDAwMDAwIG4gCjAwMDAwNjU0OTAgMDAwMDAgbiAK
MDAwMDA2NTU2OSAwMDAwMCBuIAowMDAwMDY1NzI4IDAwMDAwIG4gCjAwMDAwNjU2NDggMDAwMDAg
biAKMDAwMDA2NTgwMiAwMDAwMCBuIAowMDAwMDY1ODgxIDAwMDAwIG4gCjAwMDAwNjYwNDAgMDAw
MDAgbiAKMDAwMDA2NTk2MCAwMDAwMCBuIAowMDAwMDY2MTE0IDAwMDAwIG4gCjAwMDAwNjYxOTMg
MDAwMDAgbiAKMDAwMDA2NzU1MiAwMDAwMCBuIAowMDAwMDY2NTA2IDAwMDAwIG4gCjAwMDAwNjYy
NzIgMDAwMDAgbiAKMDAwMDA2NjM0NiAwMDAwMCBuIAowMDAwMDY2NDI2IDAwMDAwIG4gCjAwMDAw
NjY4MjYgMDAwMDAgbiAKMDAwMDA2NjU5MiAwMDAwMCBuIAowMDAwMDY2NjY2IDAwMDAwIG4gCjAw
MDAwNjY3NDYgMDAwMDAgbiAKMDAwMDA2NzE0NiAwMDAwMCBuIAowMDAwMDY2OTEyIDAwMDAwIG4g
CjAwMDAwNjY5ODYgMDAwMDAgbiAKMDAwMDA2NzA2NiAwMDAwMCBuIAowMDAwMDY3NDY2IDAwMDAw
IG4gCjAwMDAwNjcyMzIgMDAwMDAgbiAKMDAwMDA2NzMwNiAwMDAwMCBuIAowMDAwMDY3Mzg2IDAw
MDAwIG4gCjAwMDAwNjc3NjMgMDAwMDAgbiAKMDAwMDA2NzY4MyAwMDAwMCBuIAowMDAwMDY5NDQ0
IDAwMDAwIG4gCjAwMDAwNjgwNzggMDAwMDAgbiAKMDAwMDA2Nzg0NCAwMDAwMCBuIAowMDAwMDY3
OTE4IDAwMDAwIG4gCjAwMDAwNjc5OTggMDAwMDAgbiAKMDAwMDA2ODM5OCAwMDAwMCBuIAowMDAw
MDY4MTY0IDAwMDAwIG4gCjAwMDAwNjgyMzggMDAwMDAgbiAKMDAwMDA2ODMxOCAwMDAwMCBuIAow
MDAwMDY4NzE4IDAwMDAwIG4gCjAwMDAwNjg0ODQgMDAwMDAgbiAKMDAwMDA2ODU1OCAwMDAwMCBu
IAowMDAwMDY4NjM4IDAwMDAwIG4gCjAwMDAwNjkwMzggMDAwMDAgbiAKMDAwMDA2ODgwNCAwMDAw
MCBuIAowMDAwMDY4ODc4IDAwMDAwIG4gCjAwMDAwNjg5NTggMDAwMDAgbiAKMDAwMDA2OTM1OCAw
MDAwMCBuIAowMDAwMDY5MTI0IDAwMDAwIG4gCjAwMDAwNjkxOTggMDAwMDAgbiAKMDAwMDA2OTI3
OCAwMDAwMCBuIAowMDAwMDY5NjY0IDAwMDAwIG4gCjAwMDAwNjk1ODMgMDAwMDAgbiAKMDAwMDA2
OTgyNyAwMDAwMCBuIAowMDAwMDY5NzQ2IDAwMDAwIG4gCjAwMDAwODk5ODYgMDAwMDAgbiAKMDAw
MDA3MjgzMiAwMDAwMCBuIAowMDAwMDY5OTc0IDAwMDAwIG4gCjAwMDAwNjk4OTMgMDAwMDAgbiAK
MDAwMDA3MDI0MSAwMDAwMCBuIAowMDAwMDcwMTYwIDAwMDAwIG4gCjAwMDAwNzA1MDggMDAwMDAg
biAKMDAwMDA3MDQyNyAwMDAwMCBuIAowMDAwMDcwNzc1IDAwMDAwIG4gCjAwMDAwNzA2OTQgMDAw
MDAgbiAKMDAwMDA3MTA0MiAwMDAwMCBuIAowMDAwMDcwOTYxIDAwMDAwIG4gCjAwMDAwNzEzMDkg
MDAwMDAgbiAKMDAwMDA3MTIyOCAwMDAwMCBuIAowMDAwMDcxNTc2IDAwMDAwIG4gCjAwMDAwNzE0
OTUgMDAwMDAgbiAKMDAwMDA3MTg0MyAwMDAwMCBuIAowMDAwMDcxNzYyIDAwMDAwIG4gCjAwMDAw
NzIxMTAgMDAwMDAgbiAKMDAwMDA3MjAyOSAwMDAwMCBuIAowMDAwMDcyMzc3IDAwMDAwIG4gCjAw
MDAwNzIyOTYgMDAwMDAgbiAKMDAwMDA3MjY0NSAwMDAwMCBuIAowMDAwMDcyNTY0IDAwMDAwIG4g
CjAwMDAwNzU2NjYgMDAwMDAgbiAKMDAwMDA3MzA2MyAwMDAwMCBuIAowMDAwMDcyOTgyIDAwMDAw
IG4gCjAwMDAwNzMzMDcgMDAwMDAgbiAKMDAwMDA3MzIyNiAwMDAwMCBuIAowMDAwMDczNTUxIDAw
MDAwIG4gCjAwMDAwNzM0NzAgMDAwMDAgbiAKMDAwMDA3Mzc5NSAwMDAwMCBuIAowMDAwMDczNzE0
IDAwMDAwIG4gCjAwMDAwNzQwMzkgMDAwMDAgbiAKMDAwMDA3Mzk1OCAwMDAwMCBuIAowMDAwMDc0
MjgzIDAwMDAwIG4gCjAwMDAwNzQyMDIgMDAwMDAgbiAKMDAwMDA3NDUyNyAwMDAwMCBuIAowMDAw
MDc0NDQ2IDAwMDAwIG4gCjAwMDAwNzQ3NzEgMDAwMDAgbiAKMDAwMDA3NDY5MCAwMDAwMCBuIAow
MDAwMDc1MDE1IDAwMDAwIG4gCjAwMDAwNzQ5MzQgMDAwMDAgbiAKMDAwMDA3NTI1OSAwMDAwMCBu
IAowMDAwMDc1MTc4IDAwMDAwIG4gCjAwMDAwNzU1MDMgMDAwMDAgbiAKMDAwMDA3NTQyMiAwMDAw
MCBuIAowMDAwMDc4NTAwIDAwMDAwIG4gCjAwMDAwNzU4OTcgMDAwMDAgbiAKMDAwMDA3NTgxNiAw
MDAwMCBuIAowMDAwMDc2MTQxIDAwMDAwIG4gCjAwMDAwNzYwNjAgMDAwMDAgbiAKMDAwMDA3NjM4
NSAwMDAwMCBuIAowMDAwMDc2MzA0IDAwMDAwIG4gCjAwMDAwNzY2MjkgMDAwMDAgbiAKMDAwMDA3
NjU0OCAwMDAwMCBuIAowMDAwMDc2ODczIDAwMDAwIG4gCjAwMDAwNzY3OTIgMDAwMDAgbiAKMDAw
MDA3NzExNyAwMDAwMCBuIAowMDAwMDc3MDM2IDAwMDAwIG4gCjAwMDAwNzczNjEgMDAwMDAgbiAK
MDAwMDA3NzI4MCAwMDAwMCBuIAowMDAwMDc3NjA1IDAwMDAwIG4gCjAwMDAwNzc1MjQgMDAwMDAg
biAKMDAwMDA3Nzg0OSAwMDAwMCBuIAowMDAwMDc3NzY4IDAwMDAwIG4gCjAwMDAwNzgwOTMgMDAw
MDAgbiAKMDAwMDA3ODAxMiAwMDAwMCBuIAowMDAwMDc4MzM3IDAwMDAwIG4gCjAwMDAwNzgyNTYg
MDAwMDAgbiAKMDAwMDA4MTMzNCAwMDAwMCBuIAowMDAwMDc4NzMxIDAwMDAwIG4gCjAwMDAwNzg2
NTAgMDAwMDAgbiAKMDAwMDA3ODk3NSAwMDAwMCBuIAowMDAwMDc4ODk0IDAwMDAwIG4gCjAwMDAw
NzkyMTkgMDAwMDAgbiAKMDAwMDA3OTEzOCAwMDAwMCBuIAowMDAwMDc5NDYzIDAwMDAwIG4gCjAw
MDAwNzkzODIgMDAwMDAgbiAKMDAwMDA3OTcwNyAwMDAwMCBuIAowMDAwMDc5NjI2IDAwMDAwIG4g
CjAwMDAwNzk5NTEgMDAwMDAgbiAKMDAwMDA3OTg3MCAwMDAwMCBuIAowMDAwMDgwMTk1IDAwMDAw
IG4gCjAwMDAwODAxMTQgMDAwMDAgbiAKMDAwMDA4MDQzOSAwMDAwMCBuIAowMDAwMDgwMzU4IDAw
MDAwIG4gCjAwMDAwODA2ODMgMDAwMDAgbiAKMDAwMDA4MDYwMiAwMDAwMCBuIAowMDAwMDgwOTI3
IDAwMDAwIG4gCjAwMDAwODA4NDYgMDAwMDAgbiAKMDAwMDA4MTE3MSAwMDAwMCBuIAowMDAwMDgx
MDkwIDAwMDAwIG4gCjAwMDAwODQxNjggMDAwMDAgbiAKMDAwMDA4MTU2NSAwMDAwMCBuIAowMDAw
MDgxNDg0IDAwMDAwIG4gCjAwMDAwODE4MDkgMDAwMDAgbiAKMDAwMDA4MTcyOCAwMDAwMCBuIAow
MDAwMDgyMDUzIDAwMDAwIG4gCjAwMDAwODE5NzIgMDAwMDAgbiAKMDAwMDA4MjI5NyAwMDAwMCBu
IAowMDAwMDgyMjE2IDAwMDAwIG4gCjAwMDAwODI1NDEgMDAwMDAgbiAKMDAwMDA4MjQ2MCAwMDAw
MCBuIAowMDAwMDgyNzg1IDAwMDAwIG4gCjAwMDAwODI3MDQgMDAwMDAgbiAKMDAwMDA4MzAyOSAw
MDAwMCBuIAowMDAwMDgyOTQ4IDAwMDAwIG4gCjAwMDAwODMyNzMgMDAwMDAgbiAKMDAwMDA4MzE5
MiAwMDAwMCBuIAowMDAwMDgzNTE3IDAwMDAwIG4gCjAwMDAwODM0MzYgMDAwMDAgbiAKMDAwMDA4
Mzc2MSAwMDAwMCBuIAowMDAwMDgzNjgwIDAwMDAwIG4gCjAwMDAwODQwMDUgMDAwMDAgbiAKMDAw
MDA4MzkyNCAwMDAwMCBuIAowMDAwMDg3MDAyIDAwMDAwIG4gCjAwMDAwODQzOTkgMDAwMDAgbiAK
MDAwMDA4NDMxOCAwMDAwMCBuIAowMDAwMDg0NjQzIDAwMDAwIG4gCjAwMDAwODQ1NjIgMDAwMDAg
biAKMDAwMDA4NDg4NyAwMDAwMCBuIAowMDAwMDg0ODA2IDAwMDAwIG4gCjAwMDAwODUxMzEgMDAw
MDAgbiAKMDAwMDA4NTA1MCAwMDAwMCBuIAowMDAwMDg1Mzc1IDAwMDAwIG4gCjAwMDAwODUyOTQg
MDAwMDAgbiAKMDAwMDA4NTYxOSAwMDAwMCBuIAowMDAwMDg1NTM4IDAwMDAwIG4gCjAwMDAwODU4
NjMgMDAwMDAgbiAKMDAwMDA4NTc4MiAwMDAwMCBuIAowMDAwMDg2MTA3IDAwMDAwIG4gCjAwMDAw
ODYwMjYgMDAwMDAgbiAKMDAwMDA4NjM1MSAwMDAwMCBuIAowMDAwMDg2MjcwIDAwMDAwIG4gCjAw
MDAwODY1OTUgMDAwMDAgbiAKMDAwMDA4NjUxNCAwMDAwMCBuIAowMDAwMDg2ODM5IDAwMDAwIG4g
CjAwMDAwODY3NTggMDAwMDAgbiAKMDAwMDA4OTgzNiAwMDAwMCBuIAowMDAwMDg3MjMzIDAwMDAw
IG4gCjAwMDAwODcxNTIgMDAwMDAgbiAKMDAwMDA4NzQ3NyAwMDAwMCBuIAowMDAwMDg3Mzk2IDAw
MDAwIG4gCjAwMDAwODc3MjEgMDAwMDAgbiAKMDAwMDA4NzY0MCAwMDAwMCBuIAowMDAwMDg3OTY1
IDAwMDAwIG4gCjAwMDAwODc4ODQgMDAwMDAgbiAKMDAwMDA4ODIwOSAwMDAwMCBuIAowMDAwMDg4
MTI4IDAwMDAwIG4gCjAwMDAwODg0NTMgMDAwMDAgbiAKMDAwMDA4ODM3MiAwMDAwMCBuIAowMDAw
MDg4Njk3IDAwMDAwIG4gCjAwMDAwODg2MTYgMDAwMDAgbiAKMDAwMDA4ODk0MSAwMDAwMCBuIAow
MDAwMDg4ODYwIDAwMDAwIG4gCjAwMDAwODkxODUgMDAwMDAgbiAKMDAwMDA4OTEwNCAwMDAwMCBu
IAowMDAwMDg5NDI5IDAwMDAwIG4gCjAwMDAwODkzNDggMDAwMDAgbiAKMDAwMDA4OTY3MyAwMDAw
MCBuIAowMDAwMDg5NTkyIDAwMDAwIG4gCjAwMDAwOTAyMDEgMDAwMDAgbiAKMDAwMDA5MDEyMCAw
MDAwMCBuIAowMDAwMDkwMzY1IDAwMDAwIG4gCjAwMDAwOTAyODQgMDAwMDAgbiAKMDAwMDA5MDU5
MyAwMDAwMCBuIAowMDAwMDkwNDMxIDAwMDAwIG4gCjAwMDAwOTA1MTIgMDAwMDAgbiAKMDAwMDA5
MDc1MCAwMDAwMCBuIAowMDAwMDkwNjY5IDAwMDAwIG4gCjAwMDAwOTA4OTcgMDAwMDAgbiAKMDAw
MDA5MDgxNiAwMDAwMCBuIAowMDAwMDkxMzIwIDAwMDAwIG4gCjAwMDAwOTE3NDggMDAwMDAgbiAK
MDAwMDA5MjIzOCAwMDAwMCBuIAowMDAwMDkzMDQ5IDAwMDAwIG4gCjAwMDAwOTMxMjYgMDAwMDAg
biAKMDAwMDA5MzUxNSAwMDAwMCBuIAowMDAwMDkzNjYxIDAwMDAwIG4gCjAwMDAwOTM4NTggMDAw
MDAgbiAKMDAwMDEwNTIyMSAwMDAwMCBuIAowMDAwMTA1NDczIDAwMDAwIG4gCjAwMDAxMDYzMzEg
MDAwMDAgbiAKMDAwMDEwNjg5NiAwMDAwMCBuIAowMDAwMTIwMDcxIDAwMDAwIG4gCjAwMDAxMjAz
MTcgMDAwMDAgbiAKMDAwMDEyMTI5NyAwMDAwMCBuIAp0cmFpbGVyCjw8L1NpemUgMzk4Ci9Sb290
IDM4OSAwIFIKL0luZm8gMSAwIFI+PgpzdGFydHhyZWYKMTIxODUwCiUlRU9GCg==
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
