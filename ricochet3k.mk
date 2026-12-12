# Copyright (c) 2026 guky667, Gemini & Claude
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

static inline double dotNcc(const float* __restrict__ x, const float* __restrict__ y, int len, double refEnergy) {
  float xy[8] = {}, yy[8] = {};
  int i = 0;
  for (; i + 8 <= len; i += 8) {
    for (int k = 0; k < 8; ++k) {
      xy[k] += x[i + k] * y[i + k];
      yy[k] += y[i + k] * y[i + k];
    }
  }
  for (; i < len; ++i) {
    xy[0] += x[i] * y[i];
    yy[0] += y[i] * y[i];
  }
  double sxy = 0.0, syy = 0.0;
  for (int k = 0; k < 8; ++k) { sxy += xy[k]; syy += yy[k]; }
  return sxy / (std::sqrt(refEnergy * syy) + 1e-9);
}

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

  double nccAt(int64_t b) const { return dotNcc(ref.data(), ring.winEnd(b, corrLen), corrLen, refXX); }
  double nccDecAt(int64_t b) const { return dotNcc(refDec.data(), ringDec.winEnd(b / coarse, corrLenDec), corrLenDec, refDecXX); }
  bool available(int d) const { return sc.now0 - d <= written; }

  void beginSearch(int lo, int hi, int lead) {
    sc.active = true; sc.ready = false; sc.refining = false;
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
  lv2:minorVersion 2 ; lv2:microVersion 26 ;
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
MDAwOTU2KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTIwMDA5NTYrMDAnMDAnKT4+CmVuZG9i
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
TbBTJg9Fw6Zg5BMGTxxNKE4ijH+2k+5OnmPBOMwk27SzpvDD0OgpTy4aoluEBY7RlNcya7o34vd3
MeSBqpniy9qe1BQ5UMUNBddNVUzZxMiu4XSYML5qUSfkxNNx5/3WVkiybb9Vuom8lhksi9a0Q2+8
6qUpa71KA5dnezdB0lWaym1Z69U8dvRRiU08RbkcsM/E8XrQWj6xBv95gMh5FxI/z5z1E2+jf57q
zIEMmXtkc4qrmZ95iy5kHfI4cDnuOcaTkTMuokIRlbiAXtKmdFWYP1iVEym3KJc2FCwZCe+fEHtl
2gRMW2Kh+LbTAdxn5b0NEdWcrOxN6AwVe9/hNagn1g+VaxvFUTPV0u7dcSGRuVN2vBw9hvohlBfi
+Hy5P/lEvx+UPM//auVPJC7sGGLHIVjnGxwGAyK1tlOgyXNiqfIDDrc71IP59HVw5OjFARktLgV8
PFrey6Ll0+RxHfZrUkwcfEm6ewQrjzs8mODCChGXBIDPfP1moNSTDCidaPn/1ibbc6ycgd76tkjx
Qm7PURFjTkYkSqwbHKlye+4eMbrP1HF3h0JLzzQE4zRXOC6V9bQzf54e7/NigeRHTX7nBC4PKb++
ookBVIbeUVBSUhK0KV0QBGYvzLZSAULBdE0wQQVYJXeTEGtSCcX3YdUfPw+Bl1NdnitKeg7OEieO
yC9dflKL7plWiHiOeuA9sHnxHSDP1Ds52SvfXr7tdd7/AwdzAs8KZW5kc3RyZWFtCmVuZG9iagox
MCAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAxCi9NTCA0Ci9TQSB0cnVlCi9C
TSAvTm9ybWFsPj4KZW5kb2JqCjExIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xX
IDIuNQovTUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMiAwIG9iago8PC9UeXBl
IC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNDgwCi9IZWlnaHQgMjY3Ci9Db2xvclNw
YWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVj
b2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggMjgxODQ+PiBzdHJlYW0K/9j/4AAQSkZJRgAB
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
lhh8MPg908pGj7GHP8seN8ard4wsR6mFCj2OfDB4PTkeJGc/7pz/ACwv4YvB8PN8o2gBvyXLfojx
wCep+MLEq/eMShR7HHhe8HjqSlXEbKknIhTLn+WJR4YvB6DYcSs5f3Tn+WPGgWoaKPxhYldTFoHs
0eGXwe6eUjX+E5/lgq8NPg9SpKfKBtV9wy5YfmjxjjV1MLGo+kYA9pjwzeD2wPlJLgetC/uhDwz+
D+6v5xMZf3a8/wA0eLcSvtH4wQpXUwoHtA+GfwfED+cDWf8AdLy/NDf4afB8R/WJoZ/6Jf3R4yxH
qYBWr7RhQPZ38Mng9sL8RMp9rS/uhqvDD4Prf1lYH/pr/wAseM8atcR+MIqVbUwJSPZKvDB4Prf1
nYz/ALpz/LES/C94Pkgnynlz7GnP8seOSTYZmGlSrjMxCUenuJ/lBcN06TWnh9p6qzhHmLcbLTKT
1N8z7AI8412uz1fq0xUqi+ZiamFlbizueg6AaARrSSYYYFP/2QplbmRzdHJlYW0KZW5kb2JqCjE0
IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdo
dCAyNjcKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAov
RmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNTc0ND4+IHN0cmVh
bQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABwUFBgUEBwYGBggHBwgLEgsLCgoLFg8QDRIaFhsa
GRYZGBwgKCIcHiYeGBkjMCQmKistLi0bIjI1MSw1KCwtLP/bAEMBBwgICwkLFQsLFSwdGR0sLCws
LCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLP/AABEIAQsB4AMB
IgACEQEDEQH/xAAcAAAABwEBAAAAAAAAAAAAAAAAAQIDBAUGBwj/xABXEAABAgQEAgQKBQcIBgoC
AwABAgMABAURBhIhMRNBFCIyUQcVFiMzQmFxgZEkNFKx0QgXJUNykqEmNTZEU2KTwRhkgoOy4UVG
VHN0hJSi8PFVYzdWwv/EABkBAQEBAQEBAAAAAAAAAAAAAAABAgMEBf/EAC8RAAICAQIFAgUEAwEB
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
ZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0K
L0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9YT2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwv
RjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4
XQovQ29udGVudHMgOCAwIFIKL1N0cnVjdFBhcmVudHMgMAovVGFicyAvUwovUGFyZW50IDE4IDAg
Uj4+CmVuZG9iago5IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsv
UERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBS
Ci9HMTAgMTAgMCBSCi9HMTEgMTEgMCBSPj4KL1hPYmplY3QgPDwvWDEyIDEyIDAgUgovWDEzIDEz
IDAgUgovWDE0IDE0IDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlh
Qm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRzIDE1IDAgUgovU3RydWN0UGFy
ZW50cyAxCi9UYWJzIC9TCi9QYXJlbnQgMTggMCBSPj4KZW5kb2JqCjE2IDAgb2JqCjw8L1R5cGUg
L1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAv
SW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUg
MCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTcg
MCBSCi9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMgL1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKMTgg
MCBvYmoKPDwvVHlwZSAvUGFnZXMKL0NvdW50IDMKL0tpZHMgWzIgMCBSIDkgMCBSIDE2IDAgUl0+
PgplbmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIx
IDAgUgovUGcgMiAwIFIKL0sgOD4+CmVuZG9iagoyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9IMQovUCAyMCAwIFIKL0sgMjIgMCBSPj4KZW5kb2JqCjI0IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMyAwIFIKL1BnIDIgMCBSCi9LIDk+PgplbmRvYmoK
MjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAy
NCAwIFI+PgplbmRvYmoKMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI1IDAgUgovUGcgMiAwIFIKL0sgMTA+PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjYgMCBSPj4KZW5kb2JqCjI5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyOCAwIFIKL1BnIDIgMCBSCi9LIDExPj4KZW5kb2Jq
CjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOCAwIFIKL1Bn
IDIgMCBSCi9LIDEyPj4KZW5kb2JqCjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyOCAwIFIKL1BnIDIgMCBSCi9LIDEzPj4KZW5kb2JqCjI4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDI3IDAgUgovSyBbMjkgMCBSIDMwIDAgUiAzMSAwIFJd
Pj4KZW5kb2JqCjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMiAwIFIK
L1BnIDIgMCBSCi9LIDE0Pj4KZW5kb2JqCjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE1Pj4KZW5kb2JqCjM1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE2
Pj4KZW5kb2JqCjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MiAwIFIKL1BnIDIgMCBSCi9LIDE3Pj4KZW5kb2JqCjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE4Pj4KZW5kb2JqCjM4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBS
Ci9LIDE5Pj4KZW5kb2JqCjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDIwPj4KZW5kb2JqCjMyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xJCi9QIDI3IDAgUgovSyBbMzMgMCBSIDM0IDAgUiAzNSAwIFIgMzYgMCBS
IDM3IDAgUiAzOCAwIFIgMzkgMCBSXT4+CmVuZG9iagoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MCi9QIDIwIDAgUgovSyBbMjggMCBSIDMyIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xp
c3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDQwIDAgUgovUGcgMiAwIFIKL0sgMjE+PgplbmRvYmoKNDAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgNDEgMCBSPj4KZW5kb2Jq
CjQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovQWx0IChSaWNvY2hlVDNL
IHBlZGFsKQovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIDIyPj4KZW5kb2JqCjQ0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MyAwIFIKL1BnIDIgMCBSCi9LIDIzPj4K
ZW5kb2JqCjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcg
MiAwIFIKL0sgWzAgNDQgMCBSXT4+CmVuZG9iago0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDcgMCBSCi9QZyAyIDAgUgovSyAyND4+CmVuZG9iago0NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFsxIDQ4
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwMzgpPj4KZW5k
b2JqCjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OSAwIFIK
L1BnIDIgMCBSCi9LIDI1Pj4KZW5kb2JqCjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RICi9QIDQ2IDAgUgovUGcgMiAwIFIKL0sgWzIgNTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0MCk+PgplbmRvYmoKNTIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxIDAgUgovUGcgMiAwIFIKL0sgMjY+PgplbmRvYmoK
NTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNDYgMCBSCi9QZyAyIDAgUgov
SyBbMyA1MiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQy
KT4+CmVuZG9iago0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIK
L0sgWzQ3IDAgUiA0OSAwIFIgNTEgMCBSXT4+CmVuZG9iago1NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTQgMCBSCi9QZyAyIDAgUgovSyAyNz4+CmVuZG9iago1
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MyAwIFIKL1BnIDIgMCBSCi9L
IFs0IDU1IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9i
ago1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgNTQgMCBS
Pj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1
NyAwIFIKL1BnIDIgMCBSCi9LIDI4Pj4KZW5kb2JqCjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDU2IDAgUgovSyA1OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNTkgMCBSCi9QZyAyIDAgUgovSyAyOT4+CmVuZG9iago1OSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNjAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDYxIDAgUgovUGcgMiAwIFIKL0sgMzA+PgplbmRvYmoKNjEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTYgMCBSCi9LIDYyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjU2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNTcgMCBSIDU5IDAgUiA2MSAwIFJdPj4K
ZW5kb2JqCjY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NCAw
IFIKL1BnIDIgMCBSCi9LIDMxPj4KZW5kb2JqCjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDYzIDAgUgovSyA2NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNjYgMCBSCi9QZyAyIDAgUgovSyAzMj4+CmVuZG9iago2NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDY4IDAgUgovUGcgMiAwIFIKL0sgMzM+PgplbmRvYmoKNjggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY5IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNjQgMCBSIDY2IDAgUiA2OCAwIFJdPj4KZW5k
b2JqCjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MSAwIFIK
L1BnIDIgMCBSCi9LIDM0Pj4KZW5kb2JqCjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDcwIDAgUgovSyA3MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNzMgMCBSCi9QZyAyIDAgUgovSyAzNT4+CmVuZG9iago3MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDc1IDAgUgovUGcgMiAwIFIKL0sgMzY+PgplbmRvYmoKNzUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9LIDc2IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNzEgMCBSIDczIDAgUiA3NSAwIFJdPj4KZW5kb2Jq
Cjc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3OCAwIFIKL1Bn
IDIgMCBSCi9LIDM3Pj4KZW5kb2JqCjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDc3IDAgUgovSyA3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
ODAgMCBSCi9QZyAyIDAgUgovSyAzOD4+CmVuZG9iago4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA3NyAwIFIKL0sgODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDgyIDAgUgovUGcgMiAwIFIKL0sgMzk+PgplbmRvYmoKODIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDgzIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNzggMCBSIDgwIDAgUiA4MiAwIFJdPj4KZW5kb2JqCjg2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4NSAwIFIKL1BnIDIg
MCBSCi9LIDQwPj4KZW5kb2JqCjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDg0IDAgUgovUGcgMiAwIFIKL0sgWzUgODYgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAzPj5dPj4KZW5kb2JqCjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDQ1IDAgUgovSyA4NSAwIFI+PgplbmRvYmoKODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDg4IDAgUgovUGcgMiAwIFIKL0sgNDE+PgplbmRvYmoKODggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDg5IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MCAwIFIKL1BnIDIgMCBSCi9LIDQyPj4KZW5k
b2JqCjkwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5MyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTIgMCBSCi9QZyAyIDAgUgov
SyA0Mz4+CmVuZG9iago5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAw
IFIKL0sgOTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs4OCAw
IFIgOTAgMCBSIDkyIDAgUl0+PgplbmRvYmoKOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDk1IDAgUgovUGcgMiAwIFIKL0sgNDQ+PgplbmRvYmoKOTUgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk2IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjk4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5NyAwIFIKL1BnIDIgMCBSCi9LIDQ1Pj4KZW5kb2Jq
Cjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgovSyA5OCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk5IDAgUgovUGcgMiAwIFIKL0sg
NDY+PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBS
Ci9LIDEwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzk1IDAg
UiA5NyAwIFIgOTkgMCBSXT4+CmVuZG9iagoxMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEwMiAwIFIKL1BnIDIgMCBSCi9LIDQ3Pj4KZW5kb2JqCjEwMiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwMyAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNCAwIFIKL1BnIDIgMCBSCi9LIDQ4Pj4K
ZW5kb2JqCjEwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9L
IDEwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNiAwIFIKL1Bn
IDIgMCBSCi9LIDQ5Pj4KZW5kb2JqCjEwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMDEgMCBSCi9LIDEwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUg
MCBSCi9LIFsxMDIgMCBSIDEwNCAwIFIgMTA2IDAgUl0+PgplbmRvYmoKMTEwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDkgMCBSCi9QZyAyIDAgUgovSyA1MD4+
CmVuZG9iagoxMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA4IDAgUgov
UGcgMiAwIFIKL0sgWzYgMTEwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
Mz4+XT4+CmVuZG9iagoxMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUg
MCBSCi9LIDEwOSAwIFI+PgplbmRvYmoKMTEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyAyIDAgUgovSyA1MT4+CmVuZG9iagoxMTIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAxMTMgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTQgMCBSCi9QZyAyIDAgUgovSyA1Mj4+CmVu
ZG9iagoxMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAx
MTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAy
IDAgUgovSyA1Mz4+CmVuZG9iagoxMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDExNiAwIFIKL1BnIDIgMCBSCi9LIDU0Pj4KZW5kb2JqCjExOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgMiAwIFIKL0sgNTU+
PgplbmRvYmoKMTIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MTYgMCBSCi9QZyAyIDAgUgovSyA1Nj4+CmVuZG9iagoxMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyBbMTE3IDAgUiAxMTggMCBSIDExOSAwIFIgMTIwIDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMTIgMCBSIDExNCAw
IFIgMTE2IDAgUl0+PgplbmRvYmoKMTIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxMjIgMCBSCi9QZyAyIDAgUgovSyA1Nz4+CmVuZG9iagoxMjIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjMgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjQgMCBSCi9QZyAyIDAgUgovSyA1OD4+CmVuZG9i
agoxMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjUg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjYgMCBSCi9QZyAyIDAg
UgovSyA1OT4+CmVuZG9iagoxMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTIxIDAgUgovSyAxMjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgov
SyBbMTIyIDAgUiAxMjQgMCBSIDEyNiAwIFJdPj4KZW5kb2JqCjEzMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI5IDAgUgovUGcgMiAwIFIKL0sgNjA+PgplbmRv
YmoKMTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMw
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzMiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMxIDAgUgovUGcgMiAw
IFIKL0sgNjE+PgplbmRvYmoKMTMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDEyOCAwIFIKL0sgMTMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjEzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTMzIDAgUgovUGcgMiAwIFIKL0sgNjI+PgplbmRvYmoKMTMzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTM0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCA0NSAwIFIKL0sgWzEyOSAwIFIgMTMxIDAgUiAxMzMgMCBSXT4+CmVuZG9iago0NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyMCAwIFIKL1BnIDIgMCBSCi9L
IFs0NiAwIFIgNTMgMCBSIDU2IDAgUiA2MyAwIFIgNzAgMCBSIDc3IDAgUiA4NCAwIFIgODcgMCBS
IDk0IDAgUiAxMDEgMCBSIDEwOCAwIFIgNyAxMTEgMCBSIDEyMSAwIFIgMTI4IDAgUl0+PgplbmRv
YmoKMTM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzUgMCBS
Ci9QZyA5IDAgUgovSyAzPj4KZW5kb2JqCjEzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9IMgovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIFswIDEzNiAwIFJdPj4KZW5kb2JqCjEzOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTM3IDAgUgovUGcgOSAwIFIK
L0sgND4+CmVuZG9iagoxMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAw
IFIKL0sgMTM4IDAgUj4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEzOSAwIFIKL1BnIDkgMCBSCi9LIDU+PgplbmRvYmoKMTM5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTQwIDAgUj4+CmVu
ZG9iagoxNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAg
UgovUGcgOSAwIFIKL0sgNj4+CmVuZG9iagoxNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgNz4+CmVuZG9iagoxNDQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MyAwIFIKL1BnIDkgMCBSCi9L
IDg+PgplbmRvYmoKMTQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMCAwIFIKL0sgMTQ0IDAgUj4+CmVuZG9iagoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgOT4+CmVuZG9iagoxNDYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIK
L0sgMTA+PgplbmRvYmoKMTQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNDcgMCBSCi9QZyA5IDAgUgovSyAxMT4+CmVuZG9iagoxNDcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNDggMCBSPj4KZW5kb2JqCjE0
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5
IDAgUgovSyAxMj4+CmVuZG9iagoxNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTM+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTEgMCBSCi9QZyA5IDAgUgovSyAxND4+
CmVuZG9iagoxNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIw
IDAgUgovSyAxNTIgMCBSPj4KZW5kb2JqCjE1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAxNT4+CmVuZG9iagoxNTQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sg
MTY+PgplbmRvYmoKMTU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxNTUgMCBSCi9QZyA5IDAgUgovSyAxNz4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNTYgMCBSPj4KZW5kb2JqCjE1NyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAg
UgovSyAxOD4+CmVuZG9iagoxNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTk+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNjAgMCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9iagox
NjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2MCAwIFIKL1Bn
IDkgMCBSCi9LIDIxPj4KZW5kb2JqCjE2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTYwIDAgUgovUGcgOSAwIFIKL0sgMjI+PgplbmRvYmoKMTYwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE1OSAwIFIKL0sgWzE2MSAwIFIgMTYyIDAgUiAx
NjMgMCBSXT4+CmVuZG9iagoxNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9Q
IDE2NCAwIFIKL1BnIDkgMCBSCi9LIDIzPj4KZW5kb2JqCjE2NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY0IDAgUgovUGcgOSAwIFIKL0sgMjQ+PgplbmRvYmoK
MTY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjQgMCBSCi9Q
ZyA5IDAgUgovSyAyNT4+CmVuZG9iagoxNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TEkKL1AgMTU5IDAgUgovSyBbMTY1IDAgUiAxNjYgMCBSIDE2NyAwIFJdPj4KZW5kb2JqCjE2OSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTY4IDAgUgovUGcgOSAwIFIKL0sg
MjY+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxNjggMCBSCi9QZyA5IDAgUgovSyAyNz4+CmVuZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2OCAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4KZW5kb2Jq
CjE2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNTkgMCBSCi9LIFsxNjkg
MCBSIDE3MCAwIFIgMTcxIDAgUl0+PgplbmRvYmoKMTczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0xibAovUCAxNzIgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagoxNzQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MiAwIFIKL1BnIDkgMCBSCi9L
IDMwPj4KZW5kb2JqCjE3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTcyIDAgUgovUGcgOSAwIFIKL0sgMzE+PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xJCi9QIDE1OSAwIFIKL0sgWzE3MyAwIFIgMTc0IDAgUiAxNzUgMCBSXT4+
CmVuZG9iagoxNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sg
WzE2MCAwIFIgMTY0IDAgUiAxNjggMCBSIDE3MiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVt
YmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjE3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTc2IDAgUgovUGcgOSAwIFIKL0sgMzI+PgplbmRvYmoKMTc2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgOSAwIFIKL0sgWzEgMTc3
IDAgUl0+PgplbmRvYmoKMTgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAx
NzkgMCBSCi9QZyA5IDAgUgovSyAzMz4+CmVuZG9iagoxODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3OSAwIFIKL1BnIDkgMCBSCi9LIDM0Pj4KZW5kb2JqCjE4
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc5IDAgUgovUGcg
OSAwIFIKL0sgMzU+PgplbmRvYmoKMTc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJ
Ci9QIDE3OCAwIFIKL0sgWzE4MCAwIFIgMTgxIDAgUiAxODIgMCBSXT4+CmVuZG9iagoxODQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4MyAwIFIKL1BnIDkgMCBSCi9LIDM2
Pj4KZW5kb2JqCjE4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTgzIDAgUgovUGcgOSAwIFIKL0sgMzc+PgplbmRvYmoKMTg2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxODMgMCBSCi9QZyA5IDAgUgovSyAzOD4+CmVuZG9iagox
ODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTc4IDAgUgovSyBbMTg0IDAg
UiAxODUgMCBSIDE4NiAwIFJdPj4KZW5kb2JqCjE4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9MYmwKL1AgMTg3IDAgUgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoKMTg5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODcgMCBSCi9QZyA5IDAgUgovSyA0
MD4+CmVuZG9iagoxOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE4NyAwIFIKL1BnIDkgMCBSCi9LIDQxPj4KZW5kb2JqCjE4NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MSQovUCAxNzggMCBSCi9LIFsxODggMCBSIDE4OSAwIFIgMTkwIDAgUl0+Pgpl
bmRvYmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTEgMCBSCi9Q
ZyA5IDAgUgovSyA0Mj4+CmVuZG9iagoxOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE5MSAwIFIKL1BnIDkgMCBSCi9LIDQzPj4KZW5kb2JqCjE5NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkxIDAgUgovUGcgOSAwIFIKL0sg
NDQ+PgplbmRvYmoKMTkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE3OCAw
IFIKL0sgWzE5MiAwIFIgMTkzIDAgUiAxOTQgMCBSXT4+CmVuZG9iagoxNzggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzE3OSAwIFIgMTgzIDAgUiAxODcgMCBS
IDE5MSAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2Jq
CjE5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk1IDAgUgov
UGcgOSAwIFIKL0sgNDU+PgplbmRvYmoKMTk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0gyCi9QIDIwIDAgUgovUGcgOSAwIFIKL0sgWzIgMTk2IDAgUl0+PgplbmRvYmoKMTk4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTcgMCBSCi9QZyA5IDAgUgov
SyA0Nj4+CmVuZG9iagoxOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAw
IFIKL0sgMTk4IDAgUj4+CmVuZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
RmlndXJlCi9QIDE5OSAwIFIKL1BnIDkgMCBSCi9LIDQ3Pj4KZW5kb2JqCjIwMiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcgOSAwIFIKL0sgNDg+
PgplbmRvYmoKMjAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MDEgMCBSCi9QZyA5IDAgUgovSyA0OT4+CmVuZG9iagoyMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvQ2FwdGlvbgovUCAxOTkgMCBSCi9LIFsyMDIgMCBSIDIwMyAwIFJdPj4KZW5kb2Jq
CjE5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjAgMCBSCi9LIFsy
MDAgMCBSIDIwMSAwIFJdPj4KZW5kb2JqCjIwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9GaWd1cmUKL1AgMjA0IDAgUgovUGcgOSAwIFIKL0sgNTA+PgplbmRvYmoKMjA3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDYgMCBSCi9QZyA5IDAgUgovSyA1
MT4+CmVuZG9iagoyMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwNiAwIFIKL1BnIDkgMCBSCi9LIDUyPj4KZW5kb2JqCjIwNiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIwNCAwIFIKL0sgWzIwNyAwIFIgMjA4IDAgUl0+PgplbmRv
YmoKMjA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMCAwIFIKL0sg
WzIwNSAwIFIgMjA2IDAgUl0+PgplbmRvYmoKMjEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0ZpZ3VyZQovUCAyMDkgMCBSCi9QZyA5IDAgUgovSyA1Mz4+CmVuZG9iagoyMTIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxMSAwIFIKL1BnIDkgMCBSCi9L
IDU0Pj4KZW5kb2JqCjIxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjExIDAgUgovUGcgOSAwIFIKL0sgNTU+PgplbmRvYmoKMjExIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjA5IDAgUgovSyBbMjEyIDAgUiAyMTMgMCBSXT4+CmVu
ZG9iagoyMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwIDAgUgov
SyBbMjEwIDAgUiAyMTEgMCBSXT4+CmVuZG9iagoyMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIxNCAwIFIKL1BnIDkgMCBSCi9LIDU2Pj4KZW5kb2JqCjIxNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAyMTUgMCBSPj4KZW5k
b2JqCjIxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE2IDAg
UgovUGcgMTYgMCBSCi9LIDEyPj4KZW5kb2JqCjIxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9IMgovUCAyMCAwIFIKL1BnIDE2IDAgUgovSyBbMCAyMTcgMCBSXT4+CmVuZG9iagoyMTkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxOCAwIFIKL1BnIDE2
IDAgUgovSyAxMz4+CmVuZG9iagoyMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAov
UCAyMCAwIFIKL0sgMjE5IDAgUj4+CmVuZG9iagoyMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIyMiAwIFIKL1BnIDE2IDAgUgovSyAxND4+CmVuZG9iagoyMjIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYgMCBSCi9L
IFsxIDIyMyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjY2
KT4+CmVuZG9iagoyMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIyNCAwIFIKL1BnIDE2IDAgUgovSyAxNT4+CmVuZG9iagoyMjQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYgMCBSCi9LIFsyIDIyNSAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjY4KT4+CmVuZG9iagoyMjcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyNiAwIFIKL1BnIDE2IDAg
UgovSyAxNj4+CmVuZG9iagoyMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MjIxIDAgUgovUGcgMTYgMCBSCi9LIFszIDIyNyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwMjcwKT4+CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyOCAwIFIKL1BnIDE2IDAgUgovSyAxNz4+CmVuZG9iagoy
MjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYgMCBS
Ci9LIFs0IDIyOSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
MjcyKT4+CmVuZG9iagoyMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIzMCAwIFIKL1BnIDE2IDAgUgovSyAxOD4+CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYgMCBSCi9LIFs1IDIzMSAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjc0KT4+CmVuZG9iagoyMzMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzMiAwIFIKL1BnIDE2
IDAgUgovSyAxOT4+CmVuZG9iagoyMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgK
L1AgMjIxIDAgUgovUGcgMTYgMCBSCi9LIFs2IDIzMyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMjc2KT4+CmVuZG9iagoyMzUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNCAwIFIKL1BnIDE2IDAgUgovSyAyMD4+CmVuZG9i
agoyMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYg
MCBSCi9LIFs3IDIzNSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwMjc4KT4+CmVuZG9iagoyMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIzNiAwIFIKL1BnIDE2IDAgUgovSyAyMT4+CmVuZG9iagoyMzYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjIxIDAgUgovUGcgMTYgMCBSCi9LIFs4IDIzNyAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjgwKT4+CmVuZG9iagoy
MzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzOCAwIFIKL1Bn
IDE2IDAgUgovSyAyMj4+CmVuZG9iagoyMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMjIxIDAgUgovUGcgMTYgMCBSCi9LIFs5IDIzOSAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjgyKT4+CmVuZG9iagoyMjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgMjIwIDAgUgovSyBbMjIyIDAgUiAyMjQgMCBSIDIyNiAwIFIg
MjI4IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjM0IDAgUiAyMzYgMCBSIDIzOCAwIFJdPj4KZW5kb2Jq
CjI0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQxIDAgUgov
UGcgMTYgMCBSCi9LIDIzPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNDAgMCBSCi9LIDI0MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjY2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0MyAwIFIKL1BnIDE2IDAgUgovSyAyND4+CmVuZG9iagoyNDMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNDQgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDUgMCBSCi9QZyAxNiAwIFIKL0sgMjU+PgplbmRvYmoK
MjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjQ2IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI0OCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ3IDAgUgovUGcgMTYgMCBS
Ci9LIDI2Pj4KZW5kb2JqCjI0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NDAgMCBSCi9LIDI0OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0
OSAwIFIKL1BnIDE2IDAgUgovSyAyNz4+CmVuZG9iagoyNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI3NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNTEgMCBSCi9QZyAxNiAwIFIKL0sgMjg+PgplbmRvYmoKMjUxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjUyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUzIDAgUgovUGcgMTYgMCBSCi9LIDI5Pj4K
ZW5kb2JqCjI1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNDAgMCBSCi9L
IDI1NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc4KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NSAwIFIKL1Bn
IDE2IDAgUgovSyAzMD4+CmVuZG9iagoyNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjQwIDAgUgovSyAyNTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI4MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNTcgMCBSCi9QZyAxNiAwIFIKL0sgMzE+PgplbmRvYmoKMjU3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjU4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyODIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCAyMjAgMCBSCi9LIFsyNDEgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDcgMCBS
IDI0OSAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NSAwIFIgMjU3IDAgUl0+PgplbmRvYmoKMjYxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjAgMCBSCi9QZyAxNiAw
IFIKL0sgMzI+PgplbmRvYmoKMjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI1OSAwIFIKL0sgMjYxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjYyIDAgUgovUGcgMTYgMCBSCi9LIDMzPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI2MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjY4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI2NCAwIFIKL1BnIDE2IDAgUgovSyAzND4+CmVuZG9iagoyNjQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNjUgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjYgMCBSCi9QZyAxNiAwIFIKL0sgMzU+
PgplbmRvYmoKMjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OSAwIFIK
L0sgMjY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzIpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY4IDAgUgov
UGcgMTYgMCBSCi9LIDM2Pj4KZW5kb2JqCjI2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNTkgMCBSCi9LIDI2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjc0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI3MCAwIFIKL1BnIDE2IDAgUgovSyAzNz4+CmVuZG9iagoyNzAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNzEgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjczIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzIgMCBSCi9QZyAxNiAwIFIKL0sgMzg+PgplbmRvYmoK
MjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OSAwIFIKL0sgMjczIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzgpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc0IDAgUgovUGcgMTYgMCBS
Ci9LIDM5Pj4KZW5kb2JqCjI3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NTkgMCBSCi9LIDI3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgw
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3
NiAwIFIKL1BnIDE2IDAgUgovSyA0MD4+CmVuZG9iagoyNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNzcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI4MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDIyMCAwIFIKL0sgWzI2MCAwIFIgMjYyIDAgUiAyNjQgMCBSIDI2NiAwIFIgMjY4IDAg
UiAyNzAgMCBSIDI3MiAwIFIgMjc0IDAgUiAyNzYgMCBSXT4+CmVuZG9iagoyODAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3OSAwIFIKL1BnIDE2IDAgUgovSyA0
MT4+CmVuZG9iagoyNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAg
UgovSyAyODAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODEgMCBS
Ci9QZyAxNiAwIFIKL0sgNDI+PgplbmRvYmoKMjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI3OCAwIFIKL0sgMjgyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjgzIDAgUgovUGcgMTYgMCBSCi9LIDQzPj4KZW5kb2JqCjI4MyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI4NCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NSAwIFIKL1BnIDE2IDAgUgovSyA0ND4+CmVuZG9i
agoyODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAgUgovSyAyODYg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODcgMCBSCi9QZyAxNiAw
IFIKL0sgNDU+PgplbmRvYmoKMjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI3OCAwIFIKL0sgMjg4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mjg5IDAgUgovUGcgMTYgMCBSCi9LIDQ2Pj4KZW5kb2JqCjI4OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjc2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI5MSAwIFIKL1BnIDE2IDAgUgovSyA0Nz4+CmVuZG9iagoyOTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAgUgovSyAyOTIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3OCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTMgMCBSCi9QZyAxNiAwIFIKL0sgNDg+
PgplbmRvYmoKMjkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3OCAwIFIK
L0sgMjk0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODApXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk1IDAgUgov
UGcgMTYgMCBSCi9LIDQ5Pj4KZW5kb2JqCjI5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNzggMCBSCi9LIDI5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjgyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1Ag
MjIwIDAgUgovSyBbMjc5IDAgUiAyODEgMCBSIDI4MyAwIFIgMjg1IDAgUiAyODcgMCBSIDI4OSAw
IFIgMjkxIDAgUiAyOTMgMCBSIDI5NSAwIFJdPj4KZW5kb2JqCjI5OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk4IDAgUgovUGcgMTYgMCBSCi9LIDUwPj4KZW5k
b2JqCjI5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDI5
OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY2KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMCAwIFIKL1BnIDE2
IDAgUgovSyA1MT4+CmVuZG9iagozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjk3IDAgUgovSyAzMDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI2OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMDIgMCBSCi9QZyAxNiAwIFIKL0sgNTI+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzA0IDAgUgovUGcgMTYgMCBSCi9LIDUzPj4KZW5kb2JqCjMwNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMwNSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNiAwIFIKL1BnIDE2IDAgUgovSyA1
ND4+CmVuZG9iagozMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAg
UgovSyAzMDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDggMCBS
Ci9QZyAxNiAwIFIKL0sgNTU+PgplbmRvYmoKMzA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI5NyAwIFIKL0sgMzA5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzEwIDAgUgovUGcgMTYgMCBSCi9LIDU2Pj4KZW5kb2JqCjMxMCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMxMSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMiAwIFIKL1BnIDE2IDAgUgovSyA1Nz4+CmVuZG9i
agozMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMTMg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTQgMCBSCi9QZyAxNiAw
IFIKL0sgNTg+PgplbmRvYmoKMzE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI5NyAwIFIKL0sgMzE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
ODIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMjAgMCBS
Ci9LIFsyOTggMCBSIDMwMCAwIFIgMzAyIDAgUiAzMDQgMCBSIDMwNiAwIFIgMzA4IDAgUiAzMTAg
MCBSIDMxMiAwIFIgMzE0IDAgUl0+PgplbmRvYmoKMzE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMTcgMCBSCi9QZyAxNiAwIFIKL0sgNTk+PgplbmRvYmoKMzE3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzE4IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjYpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyMCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE5IDAgUgovUGcgMTYgMCBSCi9L
IDYwPj4KZW5kb2JqCjMxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTYg
MCBSCi9LIDMyMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY4KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyMSAw
IFIKL1BnIDE2IDAgUgovSyA2MT4+CmVuZG9iagozMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMjIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI3MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMjMgMCBSCi9QZyAxNiAwIFIKL0sgNjI+PgplbmRvYmoKMzIzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzI0IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI1IDAgUgovUGcgMTYgMCBSCi9LIDYzPj4KZW5k
b2JqCjMyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTYgMCBSCi9LIDMy
NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc0KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNyAwIFIKL1BnIDE2
IDAgUgovSyA2ND4+CmVuZG9iagozMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzE2IDAgUgovSyAzMjggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI3NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMjkgMCBSCi9QZyAxNiAwIFIKL0sgNjU+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzMxIDAgUgovUGcgMTYgMCBSCi9LIDY2Pj4KZW5kb2JqCjMzMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTYgMCBSCi9LIDMzMiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgwKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMyAwIFIKL1BnIDE2IDAgUgovSyA2
Nz4+CmVuZG9iagozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE2IDAg
UgovSyAzMzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIyMCAwIFIKL0sgWzMx
NyAwIFIgMzE5IDAgUiAzMjEgMCBSIDMyMyAwIFIgMzI1IDAgUiAzMjcgMCBSIDMyOSAwIFIgMzMx
IDAgUiAzMzMgMCBSXT4+CmVuZG9iagozMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDMzNiAwIFIKL1BnIDE2IDAgUgovSyA2OD4+CmVuZG9iagozMzYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzMzcgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzggMCBSCi9QZyAxNiAwIFIKL0sgNjk+Pgpl
bmRvYmoKMzM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIKL0sg
MzM5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjgpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQwIDAgUgovUGcg
MTYgMCBSCi9LIDcwPj4KZW5kb2JqCjM0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMzUgMCBSCi9LIDM0MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjcwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM0MiAwIFIKL1BnIDE2IDAgUgovSyA3MT4+CmVuZG9iagozNDIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNDMgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI3MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNDQgMCBSCi9QZyAxNiAwIFIKL0sgNzI+PgplbmRvYmoKMzQ0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIKL0sgMzQ1IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzQpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ2IDAgUgovUGcgMTYgMCBSCi9L
IDczPj4KZW5kb2JqCjM0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzUg
MCBSCi9LIDM0NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc2KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0OCAw
IFIKL1BnIDE2IDAgUgovSyA3ND4+CmVuZG9iagozNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI3OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNTAgMCBSCi9QZyAxNiAwIFIKL0sgNzU+PgplbmRvYmoKMzUwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIKL0sgMzUxIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1MyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUyIDAgUgovUGcgMTYgMCBSCi9LIDc2Pj4KZW5k
b2JqCjM1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzUgMCBSCi9LIDM1
MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjIwIDAgUgovSyBbMzM2IDAgUiAz
MzggMCBSIDM0MCAwIFIgMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzQ4IDAgUiAzNTAgMCBSIDM1
MiAwIFJdPj4KZW5kb2JqCjIyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQov
UCAyMCAwIFIKL1BnIDE2IDAgUgovSyBbMjIxIDAgUiAxMCAyNDAgMCBSIDI1OSAwIFIgMjc4IDAg
UiAyOTcgMCBSIDMxNiAwIFIgMzM1IDAgUl0+PgplbmRvYmoKMzU1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTQgMCBSCi9QZyAxNiAwIFIKL0sgNzc+PgplbmRv
YmoKMzU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMTYg
MCBSCi9LIFsxMSAzNTUgMCBSXT4+CmVuZG9iagozNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM1NiAwIFIKL1BnIDE2IDAgUgovSyA3OD4+CmVuZG9iagozNTYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMzU3IDAgUj4+CmVu
ZG9iagozNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1OCAw
IFIKL1BnIDE2IDAgUgovSyA3OT4+CmVuZG9iagozNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvUAovUCAyMCAwIFIKL0sgMzU5IDAgUj4+CmVuZG9iagoyMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Eb2N1bWVudAovTGFuZyAoZW4pCi9QIDE5IDAgUgovSyBbMjEgMCBSIDIz
IDAgUiAyNSAwIFIgMjcgMCBSIDQwIDAgUiA0MiAwIFIgNDMgMCBSIDQ1IDAgUiAxMzUgMCBSIDEz
NyAwIFIgMTM5IDAgUiAxNDEgMCBSIDE0MiAwIFIgMTQzIDAgUiAxNDUgMCBSIDE0NiAwIFIgMTQ3
IDAgUiAxNDkgMCBSIDE1MCAwIFIgMTUxIDAgUiAxNTMgMCBSIDE1NCAwIFIgMTU1IDAgUiAxNTcg
MCBSIDE1OCAwIFIgMTU5IDAgUiAxNzYgMCBSIDE3OCAwIFIgMTk1IDAgUiAxOTcgMCBSIDE5OSAw
IFIgMjA0IDAgUiAyMDkgMCBSIDIxNCAwIFIgMjE2IDAgUiAyMTggMCBSIDIyMCAwIFIgMzU0IDAg
UiAzNTYgMCBSIDM1OCAwIFJdPj4KZW5kb2JqCjM2MCAwIG9iagpbNDMgMCBSIDQ3IDAgUiA0OSAw
IFIgNTEgMCBSIDU0IDAgUiA4NSAwIFIgMTA5IDAgUiA0NSAwIFIgMjIgMCBSIDI0IDAgUiAyNiAw
IFIgMjkgMCBSIDMwIDAgUiAzMSAwIFIgMzMgMCBSIDM0IDAgUiAzNSAwIFIgMzYgMCBSIDM3IDAg
UiAzOCAwIFIgMzkgMCBSIDQxIDAgUiA0MiAwIFIgNDQgMCBSIDQ4IDAgUiA1MCAwIFIgNTIgMCBS
IDU1IDAgUiA1OCAwIFIgNjAgMCBSIDYyIDAgUiA2NSAwIFIgNjcgMCBSIDY5IDAgUiA3MiAwIFIg
NzQgMCBSIDc2IDAgUiA3OSAwIFIgODEgMCBSIDgzIDAgUiA4NiAwIFIgODkgMCBSIDkxIDAgUiA5
MyAwIFIgOTYgMCBSIDk4IDAgUiAxMDAgMCBSIDEwMyAwIFIgMTA1IDAgUiAxMDcgMCBSIDExMCAw
IFIgMTEzIDAgUiAxMTUgMCBSIDExNyAwIFIgMTE4IDAgUiAxMTkgMCBSIDEyMCAwIFIgMTIzIDAg
UiAxMjUgMCBSIDEyNyAwIFIgMTMwIDAgUiAxMzIgMCBSIDEzNCAwIFJdCmVuZG9iagozNjEgMCBv
YmoKWzEzNSAwIFIgMTc2IDAgUiAxOTUgMCBSIDEzNiAwIFIgMTM4IDAgUiAxNDAgMCBSIDE0MSAw
IFIgMTQyIDAgUiAxNDQgMCBSIDE0NSAwIFIgMTQ2IDAgUiAxNDggMCBSIDE0OSAwIFIgMTUwIDAg
UiAxNTIgMCBSIDE1MyAwIFIgMTU0IDAgUiAxNTYgMCBSIDE1NyAwIFIgMTU4IDAgUiAxNjEgMCBS
IDE2MiAwIFIgMTYzIDAgUiAxNjUgMCBSIDE2NiAwIFIgMTY3IDAgUiAxNjkgMCBSIDE3MCAwIFIg
MTcxIDAgUiAxNzMgMCBSIDE3NCAwIFIgMTc1IDAgUiAxNzcgMCBSIDE4MCAwIFIgMTgxIDAgUiAx
ODIgMCBSIDE4NCAwIFIgMTg1IDAgUiAxODYgMCBSIDE4OCAwIFIgMTg5IDAgUiAxOTAgMCBSIDE5
MiAwIFIgMTkzIDAgUiAxOTQgMCBSIDE5NiAwIFIgMTk4IDAgUiAyMDAgMCBSIDIwMiAwIFIgMjAz
IDAgUiAyMDUgMCBSIDIwNyAwIFIgMjA4IDAgUiAyMTAgMCBSIDIxMiAwIFIgMjEzIDAgUiAyMTUg
MCBSXQplbmRvYmoKMzYyIDAgb2JqClsyMTYgMCBSIDIyMiAwIFIgMjI0IDAgUiAyMjYgMCBSIDIy
OCAwIFIgMjMwIDAgUiAyMzIgMCBSIDIzNCAwIFIgMjM2IDAgUiAyMzggMCBSIDIyMCAwIFIgMzU0
IDAgUiAyMTcgMCBSIDIxOSAwIFIgMjIzIDAgUiAyMjUgMCBSIDIyNyAwIFIgMjI5IDAgUiAyMzEg
MCBSIDIzMyAwIFIgMjM1IDAgUiAyMzcgMCBSIDIzOSAwIFIgMjQyIDAgUiAyNDQgMCBSIDI0NiAw
IFIgMjQ4IDAgUiAyNTAgMCBSIDI1MiAwIFIgMjU0IDAgUiAyNTYgMCBSIDI1OCAwIFIgMjYxIDAg
UiAyNjMgMCBSIDI2NSAwIFIgMjY3IDAgUiAyNjkgMCBSIDI3MSAwIFIgMjczIDAgUiAyNzUgMCBS
IDI3NyAwIFIgMjgwIDAgUiAyODIgMCBSIDI4NCAwIFIgMjg2IDAgUiAyODggMCBSIDI5MCAwIFIg
MjkyIDAgUiAyOTQgMCBSIDI5NiAwIFIgMjk5IDAgUiAzMDEgMCBSIDMwMyAwIFIgMzA1IDAgUiAz
MDcgMCBSIDMwOSAwIFIgMzExIDAgUiAzMTMgMCBSIDMxNSAwIFIgMzE4IDAgUiAzMjAgMCBSIDMy
MiAwIFIgMzI0IDAgUiAzMjYgMCBSIDMyOCAwIFIgMzMwIDAgUiAzMzIgMCBSIDMzNCAwIFIgMzM3
IDAgUiAzMzkgMCBSIDM0MSAwIFIgMzQzIDAgUiAzNDUgMCBSIDM0NyAwIFIgMzQ5IDAgUiAzNTEg
MCBSIDM1MyAwIFIgMzU1IDAgUiAzNTcgMCBSIDM1OSAwIFJdCmVuZG9iagozNjMgMCBvYmoKPDwv
VHlwZSAvUGFyZW50VHJlZQovTnVtcyBbMCAzNjAgMCBSIDEgMzYxIDAgUiAyIDM2MiAwIFJdPj4K
ZW5kb2JqCjM2NCAwIG9iago8PC9MaW1pdHMgWyhub2RlMDAwMDAwMzgpIChub2RlMDAwMDAyODIp
XQovTmFtZXMgWyhub2RlMDAwMDAwMzgpIDQ3IDAgUiAobm9kZTAwMDAwMDQwKSA0OSAwIFIgKG5v
ZGUwMDAwMDA0MikgNTEgMCBSIChub2RlMDAwMDAyNjYpIDIyMiAwIFIgKG5vZGUwMDAwMDI2OCkg
MjI0IDAgUiAobm9kZTAwMDAwMjcwKSAyMjYgMCBSIChub2RlMDAwMDAyNzIpIDIyOCAwIFIgKG5v
ZGUwMDAwMDI3NCkgMjMwIDAgUiAobm9kZTAwMDAwMjc2KSAyMzIgMCBSIChub2RlMDAwMDAyNzgp
IDIzNCAwIFIgKG5vZGUwMDAwMDI4MCkgMjM2IDAgUiAobm9kZTAwMDAwMjgyKSAyMzggMCBSXT4+
CmVuZG9iagozNjUgMCBvYmoKPDwvS2lkcyBbMzY0IDAgUl0+PgplbmRvYmoKMTkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMjAgMCBSCi9QYXJlbnRUcmVlTmV4dEtleSAzCi9QYXJl
bnRUcmVlIDM2MyAwIFIKL0lEVHJlZSAzNjUgMCBSPj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBl
IC9DYXRhbG9nCi9QYWdlcyAxOCAwIFIKL01hcmtJbmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJr
ZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAxOSAwIFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5
cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+
PgplbmRvYmoKMzY3IDAgb2JqCjw8L0xlbmd0aDEgNDQ2MjAKL0ZpbHRlciAvRmxhdGVEZWNvZGUK
L0xlbmd0aCAxMDg5Nj4+IHN0cmVhbQp4nO18CXRUVdbuPmefc6eabiVVlVSGGhKKEAMkJCQQBimR
OYiIiEyBMBWDDJGAiAEJbTtLC42MooyNqIgRaBUMihi7laGBlmgj0mgD6q8l0j5EDMnJ+++tBNHu
Xv2/tf63/rfeqm9X3XvqjufsffZ0Tt0LBADsUAUIZbfenps/Y6J1NgB5CgCGTZgxrrzzY5ZbAEgU
ALZMuGdO4MY9HRQA3g2ADo2UT54xit51EYAuBYDtk8dVlIMMMgAYx1snT58fOe94cAJA0WqANpen
TBo3sc20gd0AyGgAKJoyZdI4+8upAQDS+T+v32rKjDn3Dron/UOAsUsBBtVMnzVh3Lrp28YAODoD
ZJXNGHdvufeS1A4ArgBAYOa4GZNC22+6HwCNa4ryWRVzmk7BSACSbOwvnz2pfMG4TV8AyEsB5OcA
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
t8MdIOxMTgtsDOp0vS1rs1sO7krx5XY7l59vxAF6ND8/z0jLZSMvL+zYqagg2PLr2rSumal3iqXq
Ph9ZG4l8SBLMopm2i4iRukciRu6emtZr0KDX7hxuFmJZfEsmf+dwoJADwHuaGZYXxoQTJa/KbGCz
kEUO1ZbY2+0cmtJS+4Zuh03JhBM9Kk2wb6SnNb6ewWaXtku3GvVv6BbVv4kNMISdF1P3p1anVqVW
pZanlqWGUxVi/qUIrx9w+GnI4aQxHDfgDyVdqBCrxF1iVXW1MfIgPiGtjNGHq9fV+mUAYEcg0vIu
dPr+P74fXWHQs6WM26Aat8EWoyzthpOogfm+aNTgOI0C8GUwni+DL/gy2MSXwaPGPr4Mnv1372A3
wLYY/7oBkDqAJnmhhp+BiLQFavi82Fda9lM9zeMKoIZ7oUa+DDXSTqiRjkCEn46tpWyo4e/Acj4X
NGmRMRcEoHxgjJj/e/AIDOd7YTt701yP5jNgOFZCllneCdvpm0YWAsCHxMrKMHjB2M4Xxc4z+fEd
bGfvwDT8AFL5TtjAO4Ffngj9eDb4eSfwsm2GLscRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUcc
ccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUcccfy/C+PZkf/pOsQRRxxxxBFHHHHEEUccccQR
RxxxxBFHHHHEEUccccQRRxz/b0Ay3sd2AXL+N7TAdTAKZW5kc3RyZWFtCmVuZG9iagozNjggMCBv
YmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9BQUFBQUErRGVqYVZ1U2Fucy1C
b2xkCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5ODQKL1N0ZW1W
IDkxLjc5Njg3NQovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAovRm9udEJCb3gg
Wy0xMDY5LjMzNTk0IC00MTUuMDM5MDYgMTk3NS4wOTc3IDExNzUuMjkyOTddCi9Gb250RmlsZTIg
MzY3IDAgUj4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0b3Ig
MzY4IDAgUgovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL1N1YnR5cGUgL0NJREZv
bnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8L1JlZ2lzdHJ5
IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9XIFswIFs2MDAu
MDk3NjYgMCAwIDM0OC4xNDQ1M10gOCBbMTAwMS45NTMxMyAwIDAgNDU3LjAzMTI1IDQ1Ny4wMzEy
NSAwIDgzNy44OTA2MyAzNzkuODgyODEgMCAzNzkuODgyODEgMzY1LjIzNDM4XSAxOSAyNCA2OTUu
ODAwNzggMzQgWzU4MC4wNzgxMyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4NjcyIDgzMC4w
NzgxMyA2ODMuMTA1NDcgNjgzLjEwNTQ3IDgyMC44MDA3OCAwIDAgMCA3NzQuOTAyMzQgNjM3LjIw
NzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4NTAuMDk3NjYgNzcw
LjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDAgMTEwMy4wMjczNF0gNjggWzY3
NC44MDQ2OSA3MTUuODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2NzguMjIyNjYgNDM1LjA1ODU5
IDcxNS44MjAzMSA3MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2IDM0Mi43NzM0NCAxMDQx
Ljk5MjE5IDcxMS45MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkzLjE2NDA2IDU5NS4yMTQ4
NCA0NzguMDI3MzQgNzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMgNjQ1LjAxOTUzIDY1MS44
NTU0NyA1ODIuMDMxMjVdIDMyMjkgWzgzNy44OTA2M10gNTAzNyBbODEwLjA1ODU5IDc0MS4yMTA5
NF1dCi9EVyAwPj4KZW5kb2JqCjM3MCAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5n
dGggMzQyPj4gc3RyZWFtCnicXZLLboMwEEX3/govk0XkB5CHhCwRCBKLPlSaDyBmoEjFWMZZ8PcV
njSVugB0hnu5M4xZXhWVGTxl727SNXjaDaZ1ME93p4HeoB8MEZK2g/YPCnc9NpawvCrqZfYwVqab
SJpSyj6gH2bvFrrJ2ukGW8LeXAtuMD3dXPN6S1h9t/YbRjCecqIUbaEjLH9p7GszAmXBtqtaMH7w
y+6a13+Kz8UClYEFdqOnFmbbaHCN6YGknHOuaFqWZakImPbf+z26bp3+alxQR4qmnEuuAh2RkkAC
KUKSEqkMFGWBksNK+alQNJVSyJD5+PrpN+uvtXMw8RxTjph5wWKJxTNGi0Bij8ULdhAjYXQssIj2
CHuN0R6jMsagPSpjVCY48R6VSYLFIjwOUpFURNlKIspWQ3nm/DEVzrH+1HX5z43pu3NgfDghYUvr
fgYDz0NkJ7u61usHv92r3QplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlwZSAvRm9udAov
U3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9FbmNvZGlu
ZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFszNjkgMCBSXQovVG9Vbmljb2RlIDM3MCAw
IFI+PgplbmRvYmoKMzcxIDAgb2JqCjw8L0xlbmd0aDEgNDcxMzIKL0ZpbHRlciAvRmxhdGVEZWNv
ZGUKL0xlbmd0aCAxMjgzOD4+IHN0cmVhbQp4nO19CXRUVbruv6cz1XhqyDxUUhkIU0JCgABKGQGZ
1KiABA0GCGFQBI2AEOkwSEIEmjEBMUJUQIyKERETwDmKEHBoiDYNfW0likNE2qYdQmXnrX0qgUB3
v3v7vrfWXe+t+v7UOSfnVO3zn3/vf9y7EkAAYIUlQCD/1jtS0+8b9J0ZAG0CgPFTZ0+e+1Xo5LEA
qAUAqqbOf8gDM6OzAJgCgHjh3OmzH+g7fxYAXgkAz0+fXDQXZJABQLzfPP2+hYVDQn7NAsg4A5A5
d8a0yQXJuWNuBUB3A0C/GTOmTbZsj/QAoAEAkDBj9kMPr/hTal+AmWMAbvnwvjlTJ3cfGlUCYJ4L
kDxr9uSH54bFSQ8AwK8A4Ll/8uxpcXnXfQdA+gKgk3PnFD3UfhomAqAwcX3ug9PmDpL/CgCyAsBm
AAAGBXB7OxBAAM59ZCz0gBlgBgx2eBwUAOrGIaAABQIG2v8o2vsnQADybB4NYOW/fNp6mzVXnOkK
5yvGGTypbsxR/8v32Ab/HWIV48pfWj/J6tz/8ql/jDVXPQMgOOtsm1rROmAALIM9DoBiAnvyGRRi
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
dp8eORxClRCbiyoKCdGkMRFX+OVirb3PoZDnwF5mDXsj5GXrZhUOMSS4Pc+N9Z7paT5Te2R15LrI
JZF2ozT/jyxL0QhluL10VIDTF1+pF5z/Vl8vKn6dPL72kmAa7f22Q6YdPPb32UKHI4VqZkWxU4d1
TIjgL8Ce4M5iMz2n0jLYrKuHLFgwxg2ujAUQcdcWgvEoDPX8tSu1YFHKYsVdq8H0uPE/QwL/aGfV
P/6PG3krPCBdB0txBrxHYqGWxMIOcV7aB6fwKtiGz0IBXgWn8V4AFgplLBS+YKFQyUKhioVCAQuF
bSwU1rJQ2M1CwbgD3itWU/5zsIVgZ4vhCKuEIikFjjArHKFb4YiUAUUShSP4bvFqr2RD4AidB0ek
c2IVA4A0BoroicAxWwtHmAvK6Nn2VnYa9oo25W/FbOh/DnoOipkLDtBCeIC54AHaAg/gTyBVHDMH
HMBZ8DbOaj9Nnw4cy41wQJynXxnvPyDeR0bBAdoD5hAv9GcO2EMPwXXSKhhPD8EgcUwzhFf/96GA
8KD/GqJP/tl50T//nfv934K0D4X/T94/iCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCC
CCKIIIIIIogggggiiCCCCCKIIIIIIogggvj38a++pxBEEEEE8d8FBai9+oXXiP3/NF9BBBFEEEEE
EUQQQQQRRBBBBBFEEEEEEUQQQQQRxL8PthxSmQap4u/o/S/Ol/1ZCmVuZHN0cmVhbQplbmRvYmoK
MzcyIDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9yCi9Gb250TmFtZSAvQkFBQUFBK0RlamFW
dVNhbnMKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3Rl
bVYgNDUuODk4NDM4Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJv
eCBbLTEwMjAuNTA3ODEgLTQ2Mi44OTA2MyAxNzkzLjQ1NyAxMjMyLjQyMTg4XQovRm9udEZpbGUy
IDM3MSAwIFI+PgplbmRvYmoKMzczIDAgb2JqCjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9y
IDM3MiAwIFIKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovU3VidHlwZSAvQ0lERm9udFR5
cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFk
b2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2
NiAwIDAgMzE3Ljg3MTA5XSA4IFs5NTAuMTk1MzEgNzc5Ljc4NTE2IDI3NC45MDIzNCAzOTAuMTM2
NzIgMzkwLjEzNjcyIDAgODM3Ljg5MDYzIDMxNy44NzEwOSAzNjAuODM5ODQgMzE3Ljg3MTA5IDMz
Ni45MTQwNl0gMTkgMjcgNjM2LjIzMDQ3IDI5IFszMzYuOTE0MDZdIDM2IFs2ODQuMDgyMDMgNjg2
LjAzNTE2IDY5OC4yNDIxOSA3NzAuMDE5NTMgNjMxLjgzNTk0IDU3NS4xOTUzMSA3NzQuOTAyMzQg
NzUxLjk1MzEzIDI5NC45MjE4OCAyOTQuOTIxODggNjU1Ljc2MTcyIDU1Ny4xMjg5MSA4NjIuNzky
OTcgMCA3ODcuMTA5MzggNjAzLjAyNzM0IDAgNjk0LjgyNDIyIDYzNC43NjU2MyA2MTAuODM5ODQg
NzMxLjkzMzU5IDY4NC4wODIwMyA5ODguNzY5NTNdIDY4IFs2MTIuNzkyOTcgNjM0Ljc2NTYzIDU0
OS44MDQ2OSA2MzQuNzY1NjMgNjE1LjIzNDM4IDM1Mi4wNTA3OCA2MzQuNzY1NjMgNjMzLjc4OTA2
IDI3Ny44MzIwMyAyNzcuODMyMDMgNTc5LjEwMTU2IDI3Ny44MzIwMyA5NzQuMTIxMDkgNjMzLjc4
OTA2IDYxMS44MTY0MSA2MzQuNzY1NjMgNjM0Ljc2NTYzIDQxMS4xMzI4MSA1MjAuOTk2MDkgMzky
LjA4OTg0IDYzMy43ODkwNiA1OTEuNzk2ODggODE3Ljg3MTA5IDU5MS43OTY4OCA1OTEuNzk2ODgg
NTI0LjkwMjM0XSAxMTUgWzgzNy44OTA2M10gMTIxIFszMTcuODcxMDldIDE1MyAzMjI5IDgzNy44
OTA2MyA1MDQxIFs2ODguOTY0ODQgNjI5Ljg4MjgxIDYyOS44ODI4MV1dCi9EVyAxMDAwPj4KZW5k
b2JqCjM3NCAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMzM1Pj4gc3RyZWFt
CnicXZLPboMwDMbveYoc10NFEqAdEkIqMCQO+6OxPgAFwyKNgEJ64O2n2F0r7UCsn/EXf4kTFHVZ
G+148GHnrgHHB216C+t8tR3wC4zaMKl4rzt3I1y7qV1YUNRls60OptoMM0tTzoNPGPXq7MafTv18
gR0L3m0PVpuRP52LZseC5rosPzCBcVywLOM9DCwoXtvlrZ2AByjb1z0Yp922PxfNo+JrW4ArZElu
urmHdWk7sK0ZgaVCCJHxtKqqKmNg+n//j6S6DN13a7E6zHgqhBKZJ1kihSekQ450SpCOVJlLooTo
iJQQlUhF4ndRSip0cOt17/ww+owiUZCDGHcSL0iSWqsckyoiWwJDRA5CRUmyFVWUjP8O4EOsMBmR
PKbDHbxchrnMuA9eXuVC3LySO39xfsD3qXRXa8E4fAU4CT8DbeD+UJZ58Sr//QKHKqZFCmVuZHN0
cmVhbQplbmRvYmoKNSAwIG9iago8PC9UeXBlIC9Gb250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZv
bnQgL0JBQUFBQStEZWphVnVTYW5zCi9FbmNvZGluZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZv
bnRzIFszNzMgMCBSXQovVG9Vbmljb2RlIDM3NCAwIFI+PgplbmRvYmoKeHJlZgowIDM3NQowMDAw
MDAwMDAwIDY1NTM1IGYgCjAwMDAwMDAwMTUgMDAwMDAgbiAKMDAwMDExNjcxMiAwMDAwMCBuIAow
MDAwMDAwMjg3IDAwMDAwIG4gCjAwMDAxNjg5ODIgMDAwMDAgbiAKMDAwMDE4MzY2NiAwMDAwMCBu
IAowMDAwMDAwNjkyIDAwMDAwIG4gCjAwMDAwMDAzMjQgMDAwMDAgbiAKMDAwMDAxMTIzMSAwMDAw
MCBuIAowMDAwMTE2OTc1IDAwMDAwIG4gCjAwMDAwMTg4MDkgMDAwMDAgbiAKMDAwMDAxODg4NiAw
MDAwMCBuIAowMDAwMDE4OTY1IDAwMDAwIG4gCjAwMDAwNDczNDIgMDAwMDAgbiAKMDAwMDA3MjQ0
NSAwMDAwMCBuIAowMDAwMDk4MzgyIDAwMDAwIG4gCjAwMDAxMTcyODkgMDAwMDAgbiAKMDAwMDEx
Mjg3NyAwMDAwMCBuIAowMDAwMTE3NTMxIDAwMDAwIG4gCjAwMDAxNTYxNjggMDAwMDAgbiAKMDAw
MDE1MzcxMCAwMDAwMCBuIAowMDAwMTE3Njc3IDAwMDAwIG4gCjAwMDAxMTc2MDAgMDAwMDAgbiAK
MDAwMDExNzgxOSAwMDAwMCBuIAowMDAwMTE3NzQyIDAwMDAwIG4gCjAwMDAxMTc5NjkgMDAwMDAg
biAKMDAwMDExNzg5MSAwMDAwMCBuIAowMDAwMTE4OTkxIDAwMDAwIG4gCjAwMDAxMTgyNjEgMDAw
MDAgbiAKMDAwMDExODAzMyAwMDAwMCBuIAowMDAwMTE4MTA1IDAwMDAwIG4gCjAwMDAxMTgxODMg
MDAwMDAgbiAKMDAwMDExODg4MiAwMDAwMCBuIAowMDAwMTE4MzQyIDAwMDAwIG4gCjAwMDAxMTg0
MTQgMDAwMDAgbiAKMDAwMDExODQ5MiAwMDAwMCBuIAowMDAwMTE4NTcwIDAwMDAwIG4gCjAwMDAx
MTg2NDggMDAwMDAgbiAKMDAwMDExODcyNiAwMDAwMCBuIAowMDAwMTE4ODA0IDAwMDAwIG4gCjAw
MDAxMTkxODEgMDAwMDAgbiAKMDAwMDExOTEwMyAwMDAwMCBuIAowMDAwMTE5MjQ1IDAwMDAwIG4g
CjAwMDAxMTk0MjIgMDAwMDAgbiAKMDAwMDExOTM0NCAwMDAwMCBuIAowMDAwMTI5NjE0IDAwMDAw
IG4gCjAwMDAxMjAyODEgMDAwMDAgbiAKMDAwMDExOTU3OSAwMDAwMCBuIAowMDAwMTE5NTAxIDAw
MDAwIG4gCjAwMDAxMTk4MzkgMDAwMDAgbiAKMDAwMDExOTc2MSAwMDAwMCBuIAowMDAwMTIwMDk5
IDAwMDAwIG4gCjAwMDAxMjAwMjEgMDAwMDAgbiAKMDAwMDEyMDYxNCAwMDAwMCBuIAowMDAwMTIw
NDQwIDAwMDAwIG4gCjAwMDAxMjAzNjIgMDAwMDAgbiAKMDAwMDEyMTM5MyAwMDAwMCBuIAowMDAw
MTIwNzU3IDAwMDAwIG4gCjAwMDAxMjA2NzkgMDAwMDAgbiAKMDAwMDEyMDk5NSAwMDAwMCBuIAow
MDAwMTIwOTE3IDAwMDAwIG4gCjAwMDAxMjEyMzMgMDAwMDAgbiAKMDAwMDEyMTE1NSAwMDAwMCBu
IAowMDAwMTIyMTg4IDAwMDAwIG4gCjAwMDAxMjE1NTIgMDAwMDAgbiAKMDAwMDEyMTQ3NCAwMDAw
MCBuIAowMDAwMTIxNzkwIDAwMDAwIG4gCjAwMDAxMjE3MTIgMDAwMDAgbiAKMDAwMDEyMjAyOCAw
MDAwMCBuIAowMDAwMTIxOTUwIDAwMDAwIG4gCjAwMDAxMjI5ODMgMDAwMDAgbiAKMDAwMDEyMjM0
NyAwMDAwMCBuIAowMDAwMTIyMjY5IDAwMDAwIG4gCjAwMDAxMjI1ODUgMDAwMDAgbiAKMDAwMDEy
MjUwNyAwMDAwMCBuIAowMDAwMTIyODIzIDAwMDAwIG4gCjAwMDAxMjI3NDUgMDAwMDAgbiAKMDAw
MDEyMzc3OCAwMDAwMCBuIAowMDAwMTIzMTQyIDAwMDAwIG4gCjAwMDAxMjMwNjQgMDAwMDAgbiAK
MDAwMDEyMzM4MCAwMDAwMCBuIAowMDAwMTIzMzAyIDAwMDAwIG4gCjAwMDAxMjM2MTggMDAwMDAg
biAKMDAwMDEyMzU0MCAwMDAwMCBuIAowMDAwMTI0MTExIDAwMDAwIG4gCjAwMDAxMjM5MzcgMDAw
MDAgbiAKMDAwMDEyMzg1OSAwMDAwMCBuIAowMDAwMTI0ODkwIDAwMDAwIG4gCjAwMDAxMjQyNTQg
MDAwMDAgbiAKMDAwMDEyNDE3NiAwMDAwMCBuIAowMDAwMTI0NDkyIDAwMDAwIG4gCjAwMDAxMjQ0
MTQgMDAwMDAgbiAKMDAwMDEyNDczMCAwMDAwMCBuIAowMDAwMTI0NjUyIDAwMDAwIG4gCjAwMDAx
MjU2ODcgMDAwMDAgbiAKMDAwMDEyNTA0OSAwMDAwMCBuIAowMDAwMTI0OTcxIDAwMDAwIG4gCjAw
MDAxMjUyODcgMDAwMDAgbiAKMDAwMDEyNTIwOSAwMDAwMCBuIAowMDAwMTI1NTI2IDAwMDAwIG4g
CjAwMDAxMjU0NDcgMDAwMDAgbiAKMDAwMDEyNjQ5NyAwMDAwMCBuIAowMDAwMTI1ODQ4IDAwMDAw
IG4gCjAwMDAxMjU3NjggMDAwMDAgbiAKMDAwMDEyNjA5MSAwMDAwMCBuIAowMDAwMTI2MDExIDAw
MDAwIG4gCjAwMDAxMjYzMzQgMDAwMDAgbiAKMDAwMDEyNjI1NCAwMDAwMCBuIAowMDAwMTI2ODM5
IDAwMDAwIG4gCjAwMDAxMjY2NjIgMDAwMDAgbiAKMDAwMDEyNjU4MiAwMDAwMCBuIAowMDAwMTI3
OTAxIDAwMDAwIG4gCjAwMDAxMjY5ODYgMDAwMDAgbiAKMDAwMDEyNjkwNiAwMDAwMCBuIAowMDAw
MTI3MjI5IDAwMDAwIG4gCjAwMDAxMjcxNDkgMDAwMDAgbiAKMDAwMDEyNzcxMiAwMDAwMCBuIAow
MDAwMTI3MzkyIDAwMDAwIG4gCjAwMDAxMjc0NzIgMDAwMDAgbiAKMDAwMDEyNzU1MiAwMDAwMCBu
IAowMDAwMTI3NjMyIDAwMDAwIG4gCjAwMDAxMjg3MTUgMDAwMDAgbiAKMDAwMDEyODA2NiAwMDAw
MCBuIAowMDAwMTI3OTg2IDAwMDAwIG4gCjAwMDAxMjgzMDkgMDAwMDAgbiAKMDAwMDEyODIyOSAw
MDAwMCBuIAowMDAwMTI4NTUyIDAwMDAwIG4gCjAwMDAxMjg0NzIgMDAwMDAgbiAKMDAwMDEyOTUy
OSAwMDAwMCBuIAowMDAwMTI4ODgwIDAwMDAwIG4gCjAwMDAxMjg4MDAgMDAwMDAgbiAKMDAwMDEy
OTEyMyAwMDAwMCBuIAowMDAwMTI5MDQzIDAwMDAwIG4gCjAwMDAxMjkzNjYgMDAwMDAgbiAKMDAw
MDEyOTI4NiAwMDAwMCBuIAowMDAwMTI5ODcxIDAwMDAwIG4gCjAwMDAxMjk3OTIgMDAwMDAgbiAK
MDAwMDEzMDAzMSAwMDAwMCBuIAowMDAwMTI5OTUyIDAwMDAwIG4gCjAwMDAxMzAxNzYgMDAwMDAg
biAKMDAwMDEzMDA5NyAwMDAwMCBuIAowMDAwMTMwMjUwIDAwMDAwIG4gCjAwMDAxMzAzMjggMDAw
MDAgbiAKMDAwMDEzMDQ4NSAwMDAwMCBuIAowMDAwMTMwNDA2IDAwMDAwIG4gCjAwMDAxMzA1NTkg
MDAwMDAgbiAKMDAwMDEzMDYzNyAwMDAwMCBuIAowMDAwMTMwNzk2IDAwMDAwIG4gCjAwMDAxMzA3
MTYgMDAwMDAgbiAKMDAwMDEzMDg3MCAwMDAwMCBuIAowMDAwMTMwOTQ5IDAwMDAwIG4gCjAwMDAx
MzExMDggMDAwMDAgbiAKMDAwMDEzMTAyOCAwMDAwMCBuIAowMDAwMTMxMTgyIDAwMDAwIG4gCjAw
MDAxMzEyNjEgMDAwMDAgbiAKMDAwMDEzMTQyMCAwMDAwMCBuIAowMDAwMTMxMzQwIDAwMDAwIG4g
CjAwMDAxMzE0OTQgMDAwMDAgbiAKMDAwMDEzMTU3MyAwMDAwMCBuIAowMDAwMTMyOTMyIDAwMDAw
IG4gCjAwMDAxMzE4ODYgMDAwMDAgbiAKMDAwMDEzMTY1MiAwMDAwMCBuIAowMDAwMTMxNzI2IDAw
MDAwIG4gCjAwMDAxMzE4MDYgMDAwMDAgbiAKMDAwMDEzMjIwNiAwMDAwMCBuIAowMDAwMTMxOTcy
IDAwMDAwIG4gCjAwMDAxMzIwNDYgMDAwMDAgbiAKMDAwMDEzMjEyNiAwMDAwMCBuIAowMDAwMTMy
NTI2IDAwMDAwIG4gCjAwMDAxMzIyOTIgMDAwMDAgbiAKMDAwMDEzMjM2NiAwMDAwMCBuIAowMDAw
MTMyNDQ2IDAwMDAwIG4gCjAwMDAxMzI4NDYgMDAwMDAgbiAKMDAwMDEzMjYxMiAwMDAwMCBuIAow
MDAwMTMyNjg2IDAwMDAwIG4gCjAwMDAxMzI3NjYgMDAwMDAgbiAKMDAwMDEzMzE0MyAwMDAwMCBu
IAowMDAwMTMzMDYzIDAwMDAwIG4gCjAwMDAxMzQ1MDQgMDAwMDAgbiAKMDAwMDEzMzQ1OCAwMDAw
MCBuIAowMDAwMTMzMjI0IDAwMDAwIG4gCjAwMDAxMzMyOTggMDAwMDAgbiAKMDAwMDEzMzM3OCAw
MDAwMCBuIAowMDAwMTMzNzc4IDAwMDAwIG4gCjAwMDAxMzM1NDQgMDAwMDAgbiAKMDAwMDEzMzYx
OCAwMDAwMCBuIAowMDAwMTMzNjk4IDAwMDAwIG4gCjAwMDAxMzQwOTggMDAwMDAgbiAKMDAwMDEz
Mzg2NCAwMDAwMCBuIAowMDAwMTMzOTM4IDAwMDAwIG4gCjAwMDAxMzQwMTggMDAwMDAgbiAKMDAw
MDEzNDQxOCAwMDAwMCBuIAowMDAwMTM0MTg0IDAwMDAwIG4gCjAwMDAxMzQyNTggMDAwMDAgbiAK
MDAwMDEzNDMzOCAwMDAwMCBuIAowMDAwMTM0NzE1IDAwMDAwIG4gCjAwMDAxMzQ2MzUgMDAwMDAg
biAKMDAwMDEzNDg3NiAwMDAwMCBuIAowMDAwMTM0Nzk2IDAwMDAwIG4gCjAwMDAxMzUyNjIgMDAw
MDAgbiAKMDAwMDEzNDk0MiAwMDAwMCBuIAowMDAwMTM1MTc5IDAwMDAwIG4gCjAwMDAxMzUwMTkg
MDAwMDAgbiAKMDAwMDEzNTA5OSAwMDAwMCBuIAowMDAwMTM1NjYzIDAwMDAwIG4gCjAwMDAxMzUz
NDMgMDAwMDAgbiAKMDAwMDEzNTU4MCAwMDAwMCBuIAowMDAwMTM1NDIwIDAwMDAwIG4gCjAwMDAx
MzU1MDAgMDAwMDAgbiAKMDAwMDEzNjA2NCAwMDAwMCBuIAowMDAwMTM1NzQ0IDAwMDAwIG4gCjAw
MDAxMzU5ODEgMDAwMDAgbiAKMDAwMDEzNTgyMSAwMDAwMCBuIAowMDAwMTM1OTAxIDAwMDAwIG4g
CjAwMDAxMzYyMjUgMDAwMDAgbiAKMDAwMDEzNjE0NSAwMDAwMCBuIAowMDAwMTM2MzcyIDAwMDAw
IG4gCjAwMDAxMzYyOTEgMDAwMDAgbiAKMDAwMDEzNjUzNSAwMDAwMCBuIAowMDAwMTM2NDU0IDAw
MDAwIG4gCjAwMDAxNTMxMTggMDAwMDAgbiAKMDAwMDEzOTAwNCAwMDAwMCBuIAowMDAwMTM2Njgy
IDAwMDAwIG4gCjAwMDAxMzY2MDEgMDAwMDAgbiAKMDAwMDEzNjk0OSAwMDAwMCBuIAowMDAwMTM2
ODY4IDAwMDAwIG4gCjAwMDAxMzcyMTYgMDAwMDAgbiAKMDAwMDEzNzEzNSAwMDAwMCBuIAowMDAw
MTM3NDgzIDAwMDAwIG4gCjAwMDAxMzc0MDIgMDAwMDAgbiAKMDAwMDEzNzc1MCAwMDAwMCBuIAow
MDAwMTM3NjY5IDAwMDAwIG4gCjAwMDAxMzgwMTcgMDAwMDAgbiAKMDAwMDEzNzkzNiAwMDAwMCBu
IAowMDAwMTM4Mjg0IDAwMDAwIG4gCjAwMDAxMzgyMDMgMDAwMDAgbiAKMDAwMDEzODU1MSAwMDAw
MCBuIAowMDAwMTM4NDcwIDAwMDAwIG4gCjAwMDAxMzg4MTggMDAwMDAgbiAKMDAwMDEzODczNyAw
MDAwMCBuIAowMDAwMTQxMzM0IDAwMDAwIG4gCjAwMDAxMzkyMTkgMDAwMDAgbiAKMDAwMDEzOTEz
OCAwMDAwMCBuIAowMDAwMTM5NDYzIDAwMDAwIG4gCjAwMDAxMzkzODIgMDAwMDAgbiAKMDAwMDEz
OTcwNyAwMDAwMCBuIAowMDAwMTM5NjI2IDAwMDAwIG4gCjAwMDAxMzk5NTEgMDAwMDAgbiAKMDAw
MDEzOTg3MCAwMDAwMCBuIAowMDAwMTQwMTk1IDAwMDAwIG4gCjAwMDAxNDAxMTQgMDAwMDAgbiAK
MDAwMDE0MDQzOSAwMDAwMCBuIAowMDAwMTQwMzU4IDAwMDAwIG4gCjAwMDAxNDA2ODMgMDAwMDAg
biAKMDAwMDE0MDYwMiAwMDAwMCBuIAowMDAwMTQwOTI3IDAwMDAwIG4gCjAwMDAxNDA4NDYgMDAw
MDAgbiAKMDAwMDE0MTE3MSAwMDAwMCBuIAowMDAwMTQxMDkwIDAwMDAwIG4gCjAwMDAxNDM2NjQg
MDAwMDAgbiAKMDAwMDE0MTU0OSAwMDAwMCBuIAowMDAwMTQxNDY4IDAwMDAwIG4gCjAwMDAxNDE3
OTMgMDAwMDAgbiAKMDAwMDE0MTcxMiAwMDAwMCBuIAowMDAwMTQyMDM3IDAwMDAwIG4gCjAwMDAx
NDE5NTYgMDAwMDAgbiAKMDAwMDE0MjI4MSAwMDAwMCBuIAowMDAwMTQyMjAwIDAwMDAwIG4gCjAw
MDAxNDI1MjUgMDAwMDAgbiAKMDAwMDE0MjQ0NCAwMDAwMCBuIAowMDAwMTQyNzY5IDAwMDAwIG4g
CjAwMDAxNDI2ODggMDAwMDAgbiAKMDAwMDE0MzAxMyAwMDAwMCBuIAowMDAwMTQyOTMyIDAwMDAw
IG4gCjAwMDAxNDMyNTcgMDAwMDAgbiAKMDAwMDE0MzE3NiAwMDAwMCBuIAowMDAwMTQzNTAxIDAw
MDAwIG4gCjAwMDAxNDM0MjAgMDAwMDAgbiAKMDAwMDE0NTk5NCAwMDAwMCBuIAowMDAwMTQzODc5
IDAwMDAwIG4gCjAwMDAxNDM3OTggMDAwMDAgbiAKMDAwMDE0NDEyMyAwMDAwMCBuIAowMDAwMTQ0
MDQyIDAwMDAwIG4gCjAwMDAxNDQzNjcgMDAwMDAgbiAKMDAwMDE0NDI4NiAwMDAwMCBuIAowMDAw
MTQ0NjExIDAwMDAwIG4gCjAwMDAxNDQ1MzAgMDAwMDAgbiAKMDAwMDE0NDg1NSAwMDAwMCBuIAow
MDAwMTQ0Nzc0IDAwMDAwIG4gCjAwMDAxNDUwOTkgMDAwMDAgbiAKMDAwMDE0NTAxOCAwMDAwMCBu
IAowMDAwMTQ1MzQzIDAwMDAwIG4gCjAwMDAxNDUyNjIgMDAwMDAgbiAKMDAwMDE0NTU4NyAwMDAw
MCBuIAowMDAwMTQ1NTA2IDAwMDAwIG4gCjAwMDAxNDU4MzEgMDAwMDAgbiAKMDAwMDE0NTc1MCAw
MDAwMCBuIAowMDAwMTQ4MzI0IDAwMDAwIG4gCjAwMDAxNDYyMDkgMDAwMDAgbiAKMDAwMDE0NjEy
OCAwMDAwMCBuIAowMDAwMTQ2NDUzIDAwMDAwIG4gCjAwMDAxNDYzNzIgMDAwMDAgbiAKMDAwMDE0
NjY5NyAwMDAwMCBuIAowMDAwMTQ2NjE2IDAwMDAwIG4gCjAwMDAxNDY5NDEgMDAwMDAgbiAKMDAw
MDE0Njg2MCAwMDAwMCBuIAowMDAwMTQ3MTg1IDAwMDAwIG4gCjAwMDAxNDcxMDQgMDAwMDAgbiAK
MDAwMDE0NzQyOSAwMDAwMCBuIAowMDAwMTQ3MzQ4IDAwMDAwIG4gCjAwMDAxNDc2NzMgMDAwMDAg
biAKMDAwMDE0NzU5MiAwMDAwMCBuIAowMDAwMTQ3OTE3IDAwMDAwIG4gCjAwMDAxNDc4MzYgMDAw
MDAgbiAKMDAwMDE0ODE2MSAwMDAwMCBuIAowMDAwMTQ4MDgwIDAwMDAwIG4gCjAwMDAxNTA2NTQg
MDAwMDAgbiAKMDAwMDE0ODUzOSAwMDAwMCBuIAowMDAwMTQ4NDU4IDAwMDAwIG4gCjAwMDAxNDg3
ODMgMDAwMDAgbiAKMDAwMDE0ODcwMiAwMDAwMCBuIAowMDAwMTQ5MDI3IDAwMDAwIG4gCjAwMDAx
NDg5NDYgMDAwMDAgbiAKMDAwMDE0OTI3MSAwMDAwMCBuIAowMDAwMTQ5MTkwIDAwMDAwIG4gCjAw
MDAxNDk1MTUgMDAwMDAgbiAKMDAwMDE0OTQzNCAwMDAwMCBuIAowMDAwMTQ5NzU5IDAwMDAwIG4g
CjAwMDAxNDk2NzggMDAwMDAgbiAKMDAwMDE1MDAwMyAwMDAwMCBuIAowMDAwMTQ5OTIyIDAwMDAw
IG4gCjAwMDAxNTAyNDcgMDAwMDAgbiAKMDAwMDE1MDE2NiAwMDAwMCBuIAowMDAwMTUwNDkxIDAw
MDAwIG4gCjAwMDAxNTA0MTAgMDAwMDAgbiAKMDAwMDE1Mjk4NCAwMDAwMCBuIAowMDAwMTUwODY5
IDAwMDAwIG4gCjAwMDAxNTA3ODggMDAwMDAgbiAKMDAwMDE1MTExMyAwMDAwMCBuIAowMDAwMTUx
MDMyIDAwMDAwIG4gCjAwMDAxNTEzNTcgMDAwMDAgbiAKMDAwMDE1MTI3NiAwMDAwMCBuIAowMDAw
MTUxNjAxIDAwMDAwIG4gCjAwMDAxNTE1MjAgMDAwMDAgbiAKMDAwMDE1MTg0NSAwMDAwMCBuIAow
MDAwMTUxNzY0IDAwMDAwIG4gCjAwMDAxNTIwODkgMDAwMDAgbiAKMDAwMDE1MjAwOCAwMDAwMCBu
IAowMDAwMTUyMzMzIDAwMDAwIG4gCjAwMDAxNTIyNTIgMDAwMDAgbiAKMDAwMDE1MjU3NyAwMDAw
MCBuIAowMDAwMTUyNDk2IDAwMDAwIG4gCjAwMDAxNTI4MjEgMDAwMDAgbiAKMDAwMDE1Mjc0MCAw
MDAwMCBuIAowMDAwMTUzMzMzIDAwMDAwIG4gCjAwMDAxNTMyNTIgMDAwMDAgbiAKMDAwMDE1MzQ5
NyAwMDAwMCBuIAowMDAwMTUzNDE2IDAwMDAwIG4gCjAwMDAxNTM2NDQgMDAwMDAgbiAKMDAwMDE1
MzU2MyAwMDAwMCBuIAowMDAwMTU0MDk5IDAwMDAwIG4gCjAwMDAxNTQ1NzcgMDAwMDAgbiAKMDAw
MDE1NTA1MiAwMDAwMCBuIAowMDAwMTU1NzExIDAwMDAwIG4gCjAwMDAxNTU3ODggMDAwMDAgbiAK
MDAwMDE1NjEzMSAwMDAwMCBuIAowMDAwMTU2Mjc3IDAwMDAwIG4gCjAwMDAxNTY0NzQgMDAwMDAg
biAKMDAwMDE2NzQ1OSAwMDAwMCBuIAowMDAwMTY3NzExIDAwMDAwIG4gCjAwMDAxNjg1NjggMDAw
MDAgbiAKMDAwMDE2OTEzMSAwMDAwMCBuIAowMDAwMTgyMDU4IDAwMDAwIG4gCjAwMDAxODIzMDQg
MDAwMDAgbiAKMDAwMDE4MzI1OSAwMDAwMCBuIAp0cmFpbGVyCjw8L1NpemUgMzc1Ci9Sb290IDM2
NiAwIFIKL0luZm8gMSAwIFI+PgpzdGFydHhyZWYKMTgzODEwCiUlRU9GCg==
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
