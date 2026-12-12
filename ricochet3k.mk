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
  lv2:minorVersion 2 ; lv2:microVersion 25 ;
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
.mod-pedal.r3k{{{cns}}}.r3k-gl-off .r3k-r2>.r3k-c{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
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
    setClass(root, 'r3k-gl-off', !st.glide);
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAHcCAMAAACQ6oOgAAADAFBMVEXi4bDSw6jDuqevr7K3q5Cj
pKihop6bm5ybloySj4eGh4V/fHhzdHFubWNnamrxYWG3TlBjZWJiXllZXWVaW1BWVVVcUDdVVjRX
TDZRU1hPTk1JTFE3UV5GR0pGQz1AQEE5QEddNDZBPThBOi9BOi1BKS5AOzc8PUQ6PUQ8PTw9Ozk9
MzA3OTs3NTE2NDA2My81My84Myw1Mi81MC0xNDkyMTAxMC8wLy0xLiktLi8wLSksLC4tKycsKSYp
Ky8qKCYmKS4lJywiKC0yJSkmJikkJi0kJiwkJiskJiokJSwkJSskJScjJisjJSsjJiojJSojJSkj
JCojJCkiJSoiJCoiJCkiJCggJCksIicmIiUiIykiIygiIiUhIykhIyghIychIighIiUgIyggIigg
IicgIiYgIScgISYgISQfIicfIScfISYfISUaIikiHyQfICYfICUfICMfHyMeICYeICUeICQeHyUe
HyQeHiQeHiMdICQdHyUdHyQdHyMdHiQdHiMdHiEcHyMcHiQcHiMcHiIcHiEZHyQeHSEcHSMcHSIc
HSEbHSMbHSIbHSEbHSAdHB8bHCIbHCEbHCAaHCEaHCAaHB8bGyAaGyEaGyAcGxwaGx8aGx4aGh0Z
HCAZGyAZGx8ZGx4ZGiAZGh8ZGh4ZGh0WHCIYGh4YGh0UGh8ZGR0YGR4YGR0YGRsXGR4XGR0XGRwT
GR4YGBwXGB0XGBwXGBsWGBwWGBsTGB0XFxoWFxwWFxsWFxoVFxwVFxsVFxoTFxwWFhoVFhsVFhoV
FhkUFhkVFRkUFRoUFRkUFBkUFRgTFRgTFBkTFBgTFBcSFBcTExYSExcSExYSExURExYSEhUREhUR
ERQQEhUQERUQERQQERMPERQQEBMPEBMPEBIOEBIPDxEODxMODxIODxENDxINDhAMDhAMDRAMDQ8M
DA0LDA8LDA0LCw4KCw4LCwwKCgsJCg0JCgsJCQwICQwICQoICAsICAgHCAkHBwkHBwgHBwcGBwgG
BggGBgYFBgcDAwNPnveNAACiiklEQVR42u29C2BT15nvawdT4wcGYwgQHwcIoaa3hhBwGpwQx24y
JpfUx6Fjp8HBwq2FnYOYWCFCKnMkixNpJogrNZWtZITaQVyJmhOLY08Q5gZzzQ3Gia9dDDjgZKBJ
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
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACsAAABACAMAAAC0sH5rAAADAFBMVEW2tragoKCWlpZ0dFloanBo
ZVhcW1lQUFJKSk9KR0JGRENHQzZAQEFpNjlRNDU/PTg/OjE6PEI6PDE5Ojs2ODs0NjsyMzkxMzM0
MS4vMTYuMDNLLDBCKi4+KS04JyssLjMrLC8qKi4oKi8nKS0nKC0nKCsmKC0mJywmJysmJislKC0l
Jy0lJyolJiskJiwkJislJiolJiYfJissJSQmJCAkJSskJSokJSkjJSsjJSojJScjJCojJCkjJCgj
IyciJSoiJCsiJCoiJCkiJCgiIykiIygiIyciIyYiIyUhJCkhIyohIykhIyghIycdJCkaJCsnIiUk
IR8iICIhIikhIighIichIiYhIiUhISUgIikgIiggIicgIiYgISggIScgISYgISUgISQgISMgICQg
ICMfIicfISgfIScfISYfISUfICYfICUfICQfICMfICIfHyMfHyEeICYeICUeICQeHyUeHyQeICMe
HyMeHyIeHyEdISYdHyUdHyQdHyMcHyQZICYeHiIdHiQdHiMdHiIdHSMfHh4dHiEdHSEdHSAdHR8c
HiQcHiMcHiIcHSMcHSIcHSAcHR8bHiMbHSMbHSIbHSEcHCEcHB8dHBwbHCIbHCEbHCAbHB8bHB4b
GxwaHiMaHCIaHCEaHCAaGyEaGx8aGx4aGx0YHiMZHSIYHCIWHSIZGyAVGyAaGh4ZGh8ZGh4aGh0Z
Gh0aGhwZGhwYGh8VGh8ZGR0YGR0ZGRwYGRwYGRsXGR8XGR0UGR4YGBsXGBwXGBsXFxsWGBwWFxwV
Fx0YGBkXGBoXFxoXFxkWFxkVFhoVFhgWFRcVFRgVFRcWFhUUFxsUFRkUFRcRFx0QFRoTFBcSExYT
ExUSEhIQExYQERQRERIQEBIOERQODxEPDhENDhENDhANDRAMDhEMDRAMDQ8LDRAMDA8LDBALDA8M
DA4LCw4LCw0LCwwKDA8KCw8KCw4JCw4JCwwJCg4KCg0KCgsJCQsJCQoICg4ICQ0HCQ0ICQsHCAkG
CAsGBgUFBgsFBARDklG+AAAJWUlEQVR42n2Ve1wTVxbHB42EpxVEKgpCEdBdJMEtkETBNTFodzOK
7obH5rpBVmvGBEodMwt2BzBjRXAgqLFCMFsREAXkUemCgqIgZcWtmkUQBFG2QRutCxZEeSj0DuDa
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
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjEx
MjM1NzQ0KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTEyMzU3NDQrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAy
NDAKL0hlaWdodCAzNTcKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAxMDk4
MD4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABgQEBQQEBgUFBQYGBgcJDgkJCAgJ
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
CmVuZG9iago4IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCA3NTA2Pj4gc3Ry
ZWFtCnic7V1br902dn7fv0KPbYHSXCQXL4ARwD6OMwU6BZIxMH3NuEk6hZ3ppAnQn19QWxdS0nfE
pS3vc5w6CBKb2pTIRXJdvnWhMjb1/3S6090/q+Kv0ZFKlFLs3n+8/P1CnpU33BFbRYY7Qy4pr5Pr
rCGj2MXY/fLD5c//1P18+fvFKiJOzpj+vfPflm95//GiIlOnQoymU94F6r77plu1/fLT5cU3tvvp
fy4v/mC6ly9f/PHhX950uvvqq9dvHi66s8ydT7qjPIYfLyqxSZ1KNthOJW36dy7bfvnp8vUfHy4v
3v1heiHNL/S2I02d4esbl780wy/zb/rfWg9/a4ffGhv63zq202+pUy7/+9033fjHaVxvpje4eVwx
9hOd+9PUnUBvnnr7kK69/UCnK4mjtqlT0QTuCbVq3Hinn94Zra7fGaO3nYrJUaZzitcFXTZO7/z+
Lx9+mF4biomGfgGGFe3pnJusH5t6csbQk3No0p0ju+zWN9XdclPdLdCqW25adAtUd2Pnl936prpb
bqq6ee2W3fqmultuqruFtOqWmxbdQqq7hfXXwvprYfm1sJ5bWM8tLOcWYlx1y02LbjHW3fIuWnTr
m+puuanuxrzqlpsW3Zjrbmm9S9J6l6TlLknBrLrlpkW3YOpupGm1Ate2umPfVvRUpDl1isiGTpG1
tj9Jq8bxJP3b337+06+//Pb+1+k0xeE0vX53efHWdSYpa7t3mWn03D7/z+ru3cfLS60tf9W9+6+L
scq4FJPtdPfuP7qXWruH/gFpFSgxxzA/8dcnUWkmTlM7m+urtIrEzu7+3r2+/p4UOw6e5gdxfBFz
8H5+kw3jAx+MMX56QH58lQ6W0vzAfN0/+PrdRVmXOmWD5045y1eiLtswTVNJU+7IqKvI9AvCchgJ
q0f6+aSZKS7pFBRHHRLP02MaHkS22hXTgz207R9YlWz0Jpm5hx1f5Zmcictltco5w0bPROcrbZ2K
HI3juFw+ryIZl/frYv3Ww8WjGl/lmF1wq62wfhUcrkvDcMk58twwjTh8whtLNrq5x/UEsNLJUTLc
MI1X49KStclRuIW6YiJaD5Z2OB1BsY8+8fxxM049mhivytnQY9wlLlBMtmFfOTd+I5mYmPf3rgtg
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
/RDKC3F8vtyffKLfD0qe53+18icSF3YMseMQrPMNDoMBkVrbKdDkObFU+QGH2x3qwXz6Ojhy9OKA
jBaXAj4eLe9l0fJp8rgO+zUpJg6+JN09gpXHHR5McGGFiEsCwGe+fjNQ6kkGlE60/H9rk+05Vs5A
b31bpHght+eoiDEnIxIl1g2OVLk9d48Y3WfquLtDoaVnGoJxmiscl8p62pk/T4/3ebFA8qMmv3MC
l4eUX1/RxAAqQ+8oKCkpCdqULggCsxdmW6kAoWC6JpigAqySu0mINamE4vuw6o+fh8DLqS7PFSU9
B2eJE0fkly4/qUX3TCtEPEc98B7YvPgOkGfqnZzslW8v3/Y67/8B+gICzgplbmRzdHJlYW0KZW5k
b2JqCjEwIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xXIDEKL01MIDQKL1NBIHRy
dWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTEgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEog
MAovTFcgMi41Ci9NTCA0Ci9TQSB0cnVlCi9CTSAvTm9ybWFsPj4KZW5kb2JqCjEyIDAgb2JqCjw8
L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNjcKL0Nv
bG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9E
Q1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyODE4ND4+IHN0cmVhbQr/2P/gABBK
RklGAAEBAAABAAEAAP/bAEMABwUFBgUEBwYGBggHBwgLEgsLCgoLFg8QDRIaFhsaGRYZGBwgKCIc
HiYeGBkjMCQmKistLi0bIjI1MSw1KCwtLP/bAEMBBwgICwkLFQsLFSwdGR0sLCwsLCwsLCwsLCws
LCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLP/AABEIAQsB4AMBIgACEQEDEQH/
xAAcAAAABwEBAAAAAAAAAAAAAAAAAQIDBAUGBwj/xABXEAABAgQEAgQJCAYFCAkFAQABAgMABAUR
BhIhMRNBFCIyUQcVFiMzQmFxkQgkNFKBobHRFyVDRMHwYmNzguEmNTZTg5KUshhUVmRydJOi8UVG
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
yA/vHX7o8UZ1fWO0KC1FQGYxaGx7Y/SngMpuMTSP+8fyhX6UMCHQYnp9/wC0/wAI8TKcUPWMJ4i/
rGFDY9vHwk4ILalDFFMATv54fhCR4SsDqTmGJ6cE+120eJOIvPbMYILV9YxKFHtlfhJwOEX8p6bq
belhwY8wYs3Tiil9bkZkCPEWdWXtH4wXEXY9YwoUe3zjbCH/AGnpP/FJgvLXCWawxPSc3/mkx4i4
iiO0YMrVbeFCke3lYvwpfKrE1JBP/ekfnARjDCrmbJiWkm2/zpP5x4ezqvvzg86tNYUSj3InEmGn
7BOIqWbG/VnUD+MPjEmHb/6QUr/jG/zjwsFHLfn7oMGw+yFCj3WjE2HCbDEFKuO6bb/OHPKXDoXk
NepgV3dLb/OPCV9DoPhBBZvy+EWhR71FdoirZavIEH/vCD/GFJrdGUNKrIm3dMI/OPBeYhOn4QoO
LCdDaAo96GsUgkDxnJf8Qn84LxtSlGwqUmT7H0/nHg0OrIvmN4JS1Z94lCke8jP01YNp+VUP7ZP5
wgzUksdSclj7nk/nHhAOuFOqjCS6saBZH2wFHu5TssTpMy//AKqfzhBWxqeksWHPip/OPCodcJHX
V8YCnnLEcRVvfAh6/wAV+EnDOD5Nxc1UGpucAPDlJZYWtR5A20SPaY8o4txTOYrxBNVaeUC6+rsj
soSNAkewCKZS1BBsbQ0qBT//2QplbmRzdHJlYW0KZW5kb2JqCjEzIDAgb2JqCjw8L1R5cGUgL1hP
YmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNjcKL0NvbG9yU3BhY2Ug
Wy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUK
L0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNDkxMD4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAAB
AAEAAP/bAEMABwUFBgUEBwYGBggHBwgLEgsLCgoLFg8QDRIaFhsaGRYZGBwgKCIcHiYeGBkjMCQm
KistLi0bIjI1MSw1KCwtLP/bAEMBBwgICwkLFQsLFSwdGR0sLCwsLCwsLCwsLCwsLCwsLCwsLCws
LCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLP/AABEIAQsB4AMBIgACEQEDEQH/xAAcAAABBAMB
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
MHg+t/WdjP8AunP8sRL8L3g+SCfKeXPsac/yx45JNhmYaVKuMzEJR6e4n+UFw3TpNaeH2nqrOEeY
txstMpPU3zPsAjzjXa7PV+rTFSqL5mJqYWVuLO56DoBoBGtJJhhgU//ZCmVuZHN0cmVhbQplbmRv
YmoKMTQgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAov
SGVpZ2h0IDI2NwovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVu
dCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDI1NzQ0Pj4g
c3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAHBQUGBQQHBgYGCAcHCAsSCwsKCgsWDxAN
EhoWGxoZFhkYHCAoIhweJh4YGSMwJCYqKy0uLRsiMjUxLDUoLC0s/9sAQwEHCAgLCQsVCwsVLB0Z
HSwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCws/8AAEQgB
CwHgAwEiAAIRAQMRAf/EABwAAAAHAQEAAAAAAAAAAAAAAAABAgMEBQYHCP/EAFcQAAECBAQCBAoF
BwgGCgIDAAECAwAEBREGEiExE0EUIjJRBxUWIzNCYXGBkSQ0UrHRCBclQ3KSoSY1NkRTYpPBGGSC
g7LhRUZUc3SElKLw8VVjN1bC/8QAGQEBAQEBAQEAAAAAAAAAAAAAAAECAwQF/8QALxEAAgIBAgUC
BQQDAQEAAAAAAAECEQMSIQQTMUFRFGEiIzJSoTNxgZEVQvBDYv/aAAwDAQACEQMRAD8A88toK1AD
cxucJ+Deq4lWngNKynna8UmEaaKnXpeXIvmUNI9f0SmS9Bo7MlLoCSEgrUBYqPtjpZhnHZf8nqYU
2C9UGW1d17/dD/8Ao8Af9Ks/x/CO0cSBxIWyUcXP5PBO1VZ/j+EI/wBHd2+lVZPzjtfFO0KDhvve
Fg4h/o7vg6VRiB/o8TNrCpMGO4Z4AXrCwcMV+TvOD/pOX+cGfyeJwJ0qUvHc89oLObwtg4T/AKPU
/f8AnBiEn8nmo7+MGPnHec+loIKhbKcFX+T1UwOpPS5PtIhg/k+V0/1mWPuWI9BZoGe0LZDz0fyf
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
y3ceURJH/W18qUcSPFHwO1604SMWchlDgOZIsSNEU+dX1lSmPuCw2A+TO8cM7Ch6nxRszykbdtFz
rHYtGWvMLo4dQWaWxve1HUu+CBL4vYPclr8l+gBKMauXO6YtLEcjwJBYUbsUByGfg960CxQ1i1tU
3UOzh7eHbVaWOpZjZEMuz4gjJEJsKFC0WS2IE8UjK0ydi81FR9kHVLAWimqzpJy4OQecZRL1a03t
rwib3PeZLFLhoNkx29VYwhl84nTZqCs+VPxY2VUIzfdKF3xMpCbcjU6QQNQTfZuW2xBnMoYk2KRs
L1git3XmWrvS5AbAoz5Ga7byMdnHy+ro8zFHbOHsY2Qv0B99SdoLOaOksHO83OHDEiImgw9zjcrg
qD3iXDC4qv7mVdFHyIixiaLIjcFjyjuZjtFlhAy7Ogf2hs6zXuNhJlo5Bi1d3HvRsiW38nCBmjdJ
d5tPAgUslfkE5eAeZqJ9a5gMahxE354NJvMZv3HdxUGpHJnGQV07tsLBanGLqrB8O4Keoc1l7IhE
+xJRV2e1ZwgJmxMkuigAjM3pbsf7mAZ3bdjV+uL08iEgli+2y8s9P39rdTFqgMWAUpYqLxKtDvOJ
bHT8X2Pn5dPdIDlh7jkWWe7SDqSs0NKmqiRtc+S8U9N2Z40q+kmp5xEzvrNOOTZSaJjSIa8Z39ms
WyqMxeIwsAf9uXYxLAgZe4zalojGHL1vbWrNyJ0NUVX+B5WbqUKvMRm8C1/Vscg8oFvBs6lZMzgw
RdJnJJ720h/fnb6bUhv/A+6fdvwKZW5kc3RyZWFtCmVuZG9iagoyIDAgb2JqCjw8L1R5cGUgL1Bh
Z2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1h
Z2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSPj4KL1hPYmplY3QgPDwvWDYgNiAwIFI+PgovRm9u
dCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEu
OTE5OThdCi9Db250ZW50cyA4IDAgUgovU3RydWN0UGFyZW50cyAwCi9UYWJzIC9TCi9QYXJlbnQg
MTggMCBSPj4KZW5kb2JqCjkgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NT
ZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMg
MyAwIFIKL0cxMCAxMCAwIFIKL0cxMSAxMSAwIFI+PgovWE9iamVjdCA8PC9YMTIgMTIgMCBSCi9Y
MTMgMTMgMCBSCi9YMTQgMTQgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+Pgov
TWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTUgMCBSCi9TdHJ1
Y3RQYXJlbnRzIDEKL1RhYnMgL1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKMTYgMCBvYmoKPDwv
VHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1h
Z2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgov
RjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50
cyAxNyAwIFIKL1N0cnVjdFBhcmVudHMgMgovVGFicyAvUwovUGFyZW50IDE4IDAgUj4+CmVuZG9i
agoxOCAwIG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQgMwovS2lkcyBbMiAwIFIgOSAwIFIgMTYg
MCBSXT4+CmVuZG9iagoyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjEgMCBSCi9QZyAyIDAgUgovSyA4Pj4KZW5kb2JqCjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0gxCi9QIDIwIDAgUgovSyAyMiAwIFI+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzIDAgUgovUGcgMiAwIFIKL0sgOT4+CmVu
ZG9iagoyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBS
Ci9LIDI0IDAgUj4+CmVuZG9iagoyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjUgMCBSCi9QZyAyIDAgUgovSyAxMD4+CmVuZG9iagoyNSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAyNiAwIFI+PgplbmRvYmoKMjkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDI4IDAgUgovUGcgMiAwIFIKL0sgMTE+Pgpl
bmRvYmoKMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4IDAg
UgovUGcgMiAwIFIKL0sgMTI+PgplbmRvYmoKMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI4IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMjggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjcgMCBSCi9LIFsyOSAwIFIgMzAgMCBSIDMx
IDAgUl0+PgplbmRvYmoKMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMy
IDAgUgovUGcgMiAwIFIKL0sgMTQ+PgplbmRvYmoKMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTU+PgplbmRvYmoKMzUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIK
L0sgMTY+PgplbmRvYmoKMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTc+PgplbmRvYmoKMzcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTg+PgplbmRvYmoK
MzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcg
MiAwIFIKL0sgMTk+PgplbmRvYmoKMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMjA+PgplbmRvYmoKMzIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjcgMCBSCi9LIFszMyAwIFIgMzQgMCBSIDM1IDAgUiAz
NiAwIFIgMzcgMCBSIDM4IDAgUiAzOSAwIFJdPj4KZW5kb2JqCjI3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0wKL1AgMjAgMCBSCi9LIFsyOCAwIFIgMzIgMCBSXQovQSBbPDwvTyAvTGlz
dAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iago0MSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAgMCBSCi9QZyAyIDAgUgovSyAyMT4+CmVuZG9iago0
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyA0MSAwIFI+Pgpl
bmRvYmoKNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9BbHQgKFJpY29j
aGVUM0sgcGVkYWwpCi9QIDIwIDAgUgovUGcgMiAwIFIKL0sgMjI+PgplbmRvYmoKNDQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzIDAgUgovUGcgMiAwIFIKL0sg
MjM+PgplbmRvYmoKNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBS
Ci9QZyAyIDAgUgovSyBbMCA0NCAwIFJdPj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0NyAwIFIKL1BnIDIgMCBSCi9LIDI0Pj4KZW5kb2JqCjQ3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDQ2IDAgUgovUGcgMiAwIFIKL0sg
WzEgNDggMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDAzOCk+
PgplbmRvYmoKNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5
IDAgUgovUGcgMiAwIFIKL0sgMjU+PgplbmRvYmoKNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEgKL1AgNDYgMCBSCi9QZyAyIDAgUgovSyBbMiA1MCAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQwKT4+CmVuZG9iago1MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTEgMCBSCi9QZyAyIDAgUgovSyAyNj4+CmVu
ZG9iago1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIg
MCBSCi9LIFszIDUyIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDAwNDIpPj4KZW5kb2JqCjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1
IDAgUgovSyBbNDcgMCBSIDQ5IDAgUiA1MSAwIFJdPj4KZW5kb2JqCjU1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NCAwIFIKL1BnIDIgMCBSCi9LIDI3Pj4KZW5k
b2JqCjU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUzIDAgUgovUGcgMiAw
IFIKL0sgWzQgNTUgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4K
ZW5kb2JqCjUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyA1
NCAwIFI+PgplbmRvYmoKNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDU3IDAgUgovUGcgMiAwIFIKL0sgMjg+PgplbmRvYmoKNTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNTYgMCBSCi9LIDU4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA1OSAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjU5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDU2IDAgUgovSyA2MCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjEgMCBSCi9QZyAyIDAgUgovSyAzMD4+CmVuZG9iago2
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNjIgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs1NyAwIFIgNTkgMCBSIDYxIDAg
Ul0+PgplbmRvYmoKNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDY0IDAgUgovUGcgMiAwIFIKL0sgMzE+PgplbmRvYmoKNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA2NiAwIFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjY2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYzIDAgUgovSyA2NyAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjggMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVuZG9iago2OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjkgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs2NCAwIFIgNjYgMCBSIDY4IDAgUl0+
PgplbmRvYmoKNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDcx
IDAgUgovUGcgMiAwIFIKL0sgMzQ+PgplbmRvYmoKNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNzAgMCBSCi9LIDcyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA3MyAwIFIKL1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjczIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAgUgovSyA3NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNzUgMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9iago3NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzYgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs3MSAwIFIgNzMgMCBSIDc1IDAgUl0+Pgpl
bmRvYmoKNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc4IDAg
UgovUGcgMiAwIFIKL0sgMzc+PgplbmRvYmoKNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNzcgMCBSCi9LIDc5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA4MCAwIFIKL1BnIDIgMCBSCi9LIDM4Pj4KZW5kb2JqCjgwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAgUgovSyA4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgODIgMCBSCi9QZyAyIDAgUgovSyAzOT4+CmVuZG9iago4MiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgODMgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs3OCAwIFIgODAgMCBSIDgyIDAgUl0+PgplbmRv
YmoKODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg1IDAgUgov
UGcgMiAwIFIKL0sgNDA+PgplbmRvYmoKODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgODQgMCBSCi9QZyAyIDAgUgovSyBbNSA4NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDUgMCBSCi9LIDg1IDAgUj4+CmVuZG9iago4OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODggMCBSCi9QZyAyIDAgUgovSyA0MT4+CmVuZG9iago4
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAwIFIKL0sgODkgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDkwIDAgUgovUGcgMiAwIFIKL0sgNDI+
PgplbmRvYmoKOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9L
IDkxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MiAwIFIKL1BnIDIg
MCBSCi9LIDQzPj4KZW5kb2JqCjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDg3IDAgUgovSyA5MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sg
Wzg4IDAgUiA5MCAwIFIgOTIgMCBSXT4+CmVuZG9iago5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTUgMCBSCi9QZyAyIDAgUgovSyA0ND4+CmVuZG9iago5NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5NCAwIFIKL0sgOTYgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk3IDAgUgovUGcgMiAwIFIKL0sgNDU+Pgpl
bmRvYmoKOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk4
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTkgMCBSCi9QZyAyIDAg
UgovSyA0Nj4+CmVuZG9iago5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5
NCAwIFIKL0sgMTAwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBb
OTUgMCBSIDk3IDAgUiA5OSAwIFJdPj4KZW5kb2JqCjEwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTAyIDAgUgovUGcgMiAwIFIKL0sgNDc+PgplbmRvYmoKMTAy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwMSAwIFIKL0sgMTAzIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwNSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA0IDAgUgovUGcgMiAwIFIKL0sg
NDg+PgplbmRvYmoKMTA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwMSAw
IFIKL0sgMTA1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjEwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA2IDAg
UgovUGcgMiAwIFIKL0sgNDk+PgplbmRvYmoKMTA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDEwMSAwIFIKL0sgMTA3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjEwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCA0NSAwIFIKL0sgWzEwMiAwIFIgMTA0IDAgUiAxMDYgMCBSXT4+CmVuZG9iagoxMTAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwOSAwIFIKL1BnIDIgMCBSCi9L
IDUwPj4KZW5kb2JqCjEwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDgg
MCBSCi9QZyAyIDAgUgovSyBbNiAxMTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAzPj5dPj4KZW5kb2JqCjEwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCA0NSAwIFIKL0sgMTA5IDAgUj4+CmVuZG9iagoxMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDExMiAwIFIKL1BnIDIgMCBSCi9LIDUxPj4KZW5kb2JqCjExMiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIDExMyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNCAwIFIKL1BnIDIgMCBSCi9LIDUy
Pj4KZW5kb2JqCjExNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBS
Ci9LIDExNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoxMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNiAwIFIK
L1BnIDIgMCBSCi9LIDUzPj4KZW5kb2JqCjExOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgMiAwIFIKL0sgNTQ+PgplbmRvYmoKMTE5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAyIDAgUgov
SyA1NT4+CmVuZG9iagoxMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDExNiAwIFIKL1BnIDIgMCBSCi9LIDU2Pj4KZW5kb2JqCjExNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIFsxMTcgMCBSIDExOCAwIFIgMTE5IDAgUiAx
MjAgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEx
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzExMiAwIFIg
MTE0IDAgUiAxMTYgMCBSXT4+CmVuZG9iagoxMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEyMiAwIFIKL1BnIDIgMCBSCi9LIDU3Pj4KZW5kb2JqCjEyMiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjEgMCBSCi9LIDEyMyAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyNCAwIFIKL1BnIDIgMCBSCi9LIDU4Pj4K
ZW5kb2JqCjEyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjEgMCBSCi9L
IDEyNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyNiAwIFIKL1Bn
IDIgMCBSCi9LIDU5Pj4KZW5kb2JqCjEyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMjEgMCBSCi9LIDEyNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUg
MCBSCi9LIFsxMjIgMCBSIDEyNCAwIFIgMTI2IDAgUl0+PgplbmRvYmoKMTMwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjkgMCBSCi9QZyAyIDAgUgovSyA2MD4+
CmVuZG9iagoxMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI4IDAgUgov
SyAxMzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzEgMCBSCi9Q
ZyAyIDAgUgovSyA2MT4+CmVuZG9iagoxMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTI4IDAgUgovSyAxMzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxMzMgMCBSCi9QZyAyIDAgUgovSyA2Mj4+CmVuZG9iagoxMzMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMTI4IDAgUgovSyAxMzQgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbMTI5IDAgUiAxMzEgMCBSIDEzMyAwIFJdPj4KZW5kb2Jq
CjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIwIDAgUgovUGcgMiAw
IFIKL0sgWzQ2IDAgUiA1MyAwIFIgNTYgMCBSIDYzIDAgUiA3MCAwIFIgNzcgMCBSIDg0IDAgUiA4
NyAwIFIgOTQgMCBSIDEwMSAwIFIgMTA4IDAgUiA3IDExMSAwIFIgMTIxIDAgUiAxMjggMCBSXT4+
CmVuZG9iagoxMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEz
NSAwIFIKL1BnIDkgMCBSCi9LIDM+PgplbmRvYmoKMTM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgOSAwIFIKL0sgWzAgMTM2IDAgUl0+PgplbmRvYmoKMTM4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzcgMCBSCi9QZyA5
IDAgUgovSyA0Pj4KZW5kb2JqCjEzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9Q
IDIwIDAgUgovSyAxMzggMCBSPj4KZW5kb2JqCjE0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTM5IDAgUgovUGcgOSAwIFIKL0sgNT4+CmVuZG9iagoxMzkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNDAgMCBS
Pj4KZW5kb2JqCjE0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjAgMCBSCi9QZyA5IDAgUgovSyA2Pj4KZW5kb2JqCjE0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyA3Pj4KZW5kb2JqCjE0NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQzIDAgUgovUGcgOSAw
IFIKL0sgOD4+CmVuZG9iagoxNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIwIDAgUgovSyAxNDQgMCBSPj4KZW5kb2JqCjE0NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyA5Pj4KZW5kb2JqCjE0
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5
IDAgUgovSyAxMD4+CmVuZG9iagoxNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE0NyAwIFIKL1BnIDkgMCBSCi9LIDExPj4KZW5kb2JqCjE0NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE0OCAwIFI+PgplbmRv
YmoKMTQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIK
L1BnIDkgMCBSCi9LIDEyPj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAxMz4+CmVuZG9iagoxNTIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1MSAwIFIKL1BnIDkgMCBSCi9L
IDE0Pj4KZW5kb2JqCjE1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjAgMCBSCi9LIDE1MiAwIFI+PgplbmRvYmoKMTUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDE1Pj4KZW5kb2JqCjE1NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAg
UgovSyAxNj4+CmVuZG9iagoxNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE1NSAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4KZW5kb2JqCjE1NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE1NiAwIFI+PgplbmRvYmoK
MTU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1Bn
IDkgMCBSCi9LIDE4Pj4KZW5kb2JqCjE1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxNjEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE2MCAwIFIKL1BnIDkgMCBSCi9LIDIwPj4KZW5k
b2JqCjE2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTYwIDAg
UgovUGcgOSAwIFIKL0sgMjE+PgplbmRvYmoKMTYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNjAgMCBSCi9QZyA5IDAgUgovSyAyMj4+CmVuZG9iagoxNjAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTU5IDAgUgovSyBbMTYxIDAgUiAxNjIg
MCBSIDE2MyAwIFJdPj4KZW5kb2JqCjE2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
YmwKL1AgMTY0IDAgUgovUGcgOSAwIFIKL0sgMjM+PgplbmRvYmoKMTY2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjQgMCBSCi9QZyA5IDAgUgovSyAyND4+CmVu
ZG9iagoxNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NCAw
IFIKL1BnIDkgMCBSCi9LIDI1Pj4KZW5kb2JqCjE2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9MSQovUCAxNTkgMCBSCi9LIFsxNjUgMCBSIDE2NiAwIFIgMTY3IDAgUl0+PgplbmRvYmoK
MTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNjggMCBSCi9QZyA5IDAg
UgovSyAyNj4+CmVuZG9iagoxNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE2OCAwIFIKL1BnIDkgMCBSCi9LIDI3Pj4KZW5kb2JqCjE3MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY4IDAgUgovUGcgOSAwIFIKL0sgMjg+Pgpl
bmRvYmoKMTY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE1OSAwIFIKL0sg
WzE2OSAwIFIgMTcwIDAgUiAxNzEgMCBSXT4+CmVuZG9iagoxNzMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTGJsCi9QIDE3MiAwIFIKL1BnIDkgMCBSCi9LIDI5Pj4KZW5kb2JqCjE3NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcyIDAgUgovUGcgOSAw
IFIKL0sgMzA+PgplbmRvYmoKMTc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAxNzIgMCBSCi9QZyA5IDAgUgovSyAzMT4+CmVuZG9iagoxNzIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTU5IDAgUgovSyBbMTczIDAgUiAxNzQgMCBSIDE3NSAw
IFJdPj4KZW5kb2JqCjE1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIwIDAg
UgovSyBbMTYwIDAgUiAxNjQgMCBSIDE2OCAwIFIgMTcyIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xp
c3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKMTc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxNzYgMCBSCi9QZyA5IDAgUgovSyAzMj4+CmVuZG9iagoxNzYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyBb
MSAxNzcgMCBSXT4+CmVuZG9iagoxODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJs
Ci9QIDE3OSAwIFIKL1BnIDkgMCBSCi9LIDMzPj4KZW5kb2JqCjE4MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc5IDAgUgovUGcgOSAwIFIKL0sgMzQ+PgplbmRv
YmoKMTgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzkgMCBS
Ci9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMTc4IDAgUgovSyBbMTgwIDAgUiAxODEgMCBSIDE4MiAwIFJdPj4KZW5kb2JqCjE4
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTgzIDAgUgovUGcgOSAwIFIK
L0sgMzY+PgplbmRvYmoKMTg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxODMgMCBSCi9QZyA5IDAgUgovSyAzNz4+CmVuZG9iagoxODYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4MyAwIFIKL1BnIDkgMCBSCi9LIDM4Pj4KZW5k
b2JqCjE4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNzggMCBSCi9LIFsx
ODQgMCBSIDE4NSAwIFIgMTg2IDAgUl0+PgplbmRvYmoKMTg4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xibAovUCAxODcgMCBSCi9QZyA5IDAgUgovSyAzOT4+CmVuZG9iagoxODkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4NyAwIFIKL1BnIDkgMCBS
Ci9LIDQwPj4KZW5kb2JqCjE5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTg3IDAgUgovUGcgOSAwIFIKL0sgNDE+PgplbmRvYmoKMTg3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE3OCAwIFIKL0sgWzE4OCAwIFIgMTg5IDAgUiAxOTAgMCBS
XT4+CmVuZG9iagoxOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE5MSAw
IFIKL1BnIDkgMCBSCi9LIDQyPj4KZW5kb2JqCjE5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTkxIDAgUgovUGcgOSAwIFIKL0sgNDM+PgplbmRvYmoKMTk0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTEgMCBSCi9QZyA5IDAg
UgovSyA0ND4+CmVuZG9iagoxOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1Ag
MTc4IDAgUgovSyBbMTkyIDAgUiAxOTMgMCBSIDE5NCAwIFJdPj4KZW5kb2JqCjE3OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIwIDAgUgovSyBbMTc5IDAgUiAxODMgMCBSIDE4
NyAwIFIgMTkxIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+Pgpl
bmRvYmoKMTk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTUg
MCBSCi9QZyA5IDAgUgovSyA0NT4+CmVuZG9iagoxOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvSDIKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyBbMiAxOTYgMCBSXT4+CmVuZG9iagoxOTgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NyAwIFIKL1BnIDkg
MCBSCi9LIDQ2Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9Q
IDIwIDAgUgovSyAxOTggMCBSPj4KZW5kb2JqCjIwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9GaWd1cmUKL1AgMTk5IDAgUgovUGcgOSAwIFIKL0sgNDc+PgplbmRvYmoKMjAyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDEgMCBSCi9QZyA5IDAgUgov
SyA0OD4+CmVuZG9iagoyMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIwMSAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDE5OSAwIFIKL0sgWzIwMiAwIFIgMjAzIDAgUl0+Pgpl
bmRvYmoKMTk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMCAwIFIK
L0sgWzIwMCAwIFIgMjAxIDAgUl0+PgplbmRvYmoKMjA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0ZpZ3VyZQovUCAyMDQgMCBSCi9QZyA5IDAgUgovSyA1MD4+CmVuZG9iagoyMDcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwNiAwIFIKL1BnIDkgMCBS
Ci9LIDUxPj4KZW5kb2JqCjIwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjA2IDAgUgovUGcgOSAwIFIKL0sgNTI+PgplbmRvYmoKMjA2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjA0IDAgUgovSyBbMjA3IDAgUiAyMDggMCBSXT4+
CmVuZG9iagoyMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwIDAg
UgovSyBbMjA1IDAgUiAyMDYgMCBSXT4+CmVuZG9iagoyMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvRmlndXJlCi9QIDIwOSAwIFIKL1BnIDkgMCBSCi9LIDUzPj4KZW5kb2JqCjIxMiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjExIDAgUgovUGcgOSAw
IFIKL0sgNTQ+PgplbmRvYmoKMjEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMTEgMCBSCi9QZyA5IDAgUgovSyA1NT4+CmVuZG9iagoyMTEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMDkgMCBSCi9LIFsyMTIgMCBSIDIxMyAwIFJd
Pj4KZW5kb2JqCjIwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjAg
MCBSCi9LIFsyMTAgMCBSIDIxMSAwIFJdPj4KZW5kb2JqCjIxNSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE0IDAgUgovUGcgOSAwIFIKL0sgNTY+PgplbmRvYmoK
MjE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDIxNSAwIFI+
PgplbmRvYmoKMjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MTYgMCBSCi9QZyAxNiAwIFIKL0sgMTI+PgplbmRvYmoKMjE2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMTYgMCBSCi9LIFswIDIxNyAwIFJdPj4KZW5kb2Jq
CjIxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE4IDAgUgov
UGcgMTYgMCBSCi9LIDEzPj4KZW5kb2JqCjIxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9QCi9QIDIwIDAgUgovSyAyMTkgMCBSPj4KZW5kb2JqCjIyMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIyIDAgUgovUGcgMTYgMCBSCi9LIDE0Pj4KZW5kb2Jq
CjIyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9QZyAxNiAw
IFIKL0sgWzEgMjIzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDAyNjYpPj4KZW5kb2JqCjIyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjI0IDAgUgovUGcgMTYgMCBSCi9LIDE1Pj4KZW5kb2JqCjIyNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzIgMjI1IDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNjgpPj4KZW5kb2JqCjIy
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI2IDAgUgovUGcg
MTYgMCBSCi9LIDE2Pj4KZW5kb2JqCjIyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
SAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzMgMjI3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9T
Y29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNzApPj4KZW5kb2JqCjIyOSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI4IDAgUgovUGcgMTYgMCBSCi9LIDE3Pj4KZW5k
b2JqCjIyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9QZyAx
NiAwIFIKL0sgWzQgMjI5IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2Rl
MDAwMDAyNzIpPj4KZW5kb2JqCjIzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjMwIDAgUgovUGcgMTYgMCBSCi9LIDE4Pj4KZW5kb2JqCjIzMCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzUgMjMxIDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNzQpPj4KZW5kb2Jq
CjIzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMyIDAgUgov
UGcgMTYgMCBSCi9LIDE5Pj4KZW5kb2JqCjIzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9USAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzYgMjMzIDAgUl0KL0EgWzw8L08gL1RhYmxl
Ci9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyNzYpPj4KZW5kb2JqCjIzNSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM0IDAgUgovUGcgMTYgMCBSCi9LIDIwPj4K
ZW5kb2JqCjIzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9Q
ZyAxNiAwIFIKL0sgWzcgMjM1IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChu
b2RlMDAwMDAyNzgpPj4KZW5kb2JqCjIzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjM2IDAgUgovUGcgMTYgMCBSCi9LIDIxPj4KZW5kb2JqCjIzNiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzggMjM3
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyODApPj4KZW5k
b2JqCjIzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM4IDAg
UgovUGcgMTYgMCBSCi9LIDIyPj4KZW5kb2JqCjIzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9USAovUCAyMjEgMCBSCi9QZyAxNiAwIFIKL0sgWzkgMjM5IDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyODIpPj4KZW5kb2JqCjIyMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMjAgMCBSCi9LIFsyMjIgMCBSIDIyNCAwIFIgMjI2
IDAgUiAyMjggMCBSIDIzMCAwIFIgMjMyIDAgUiAyMzQgMCBSIDIzNiAwIFIgMjM4IDAgUl0+Pgpl
bmRvYmoKMjQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDEg
MCBSCi9QZyAxNiAwIFIKL0sgMjM+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjQyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjQzIDAgUgovUGcgMTYgMCBSCi9LIDI0Pj4KZW5kb2JqCjI0MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNDAgMCBSCi9LIDI0NCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNDYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NSAwIFIKL1BnIDE2IDAgUgovSyAyNT4+CmVu
ZG9iagoyNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAy
NDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQ4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDcgMCBSCi9QZyAx
NiAwIFIKL0sgMjY+PgplbmRvYmoKMjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI0MCAwIFIKL0sgMjQ4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyNzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjQ5IDAgUgovUGcgMTYgMCBSCi9LIDI3Pj4KZW5kb2JqCjI0OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyNDAgMCBSCi9LIDI1MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjc0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI1MSAwIFIKL1BnIDE2IDAgUgovSyAyOD4+CmVuZG9iagoyNTEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNTIgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTMgMCBSCi9QZyAxNiAwIFIKL0sg
Mjk+PgplbmRvYmoKMjUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAw
IFIKL0sgMjU0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzgpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU1IDAg
UgovUGcgMTYgMCBSCi9LIDMwPj4KZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyNDAgMCBSCi9LIDI1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjgwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoyNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI1NyAwIFIKL1BnIDE2IDAgUgovSyAzMT4+CmVuZG9iagoyNTcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNTggMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDIyMCAwIFIKL0sgWzI0MSAwIFIgMjQzIDAgUiAyNDUgMCBSIDI0
NyAwIFIgMjQ5IDAgUiAyNTEgMCBSIDI1MyAwIFIgMjU1IDAgUiAyNTcgMCBSXT4+CmVuZG9iagoy
NjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MCAwIFIKL1Bn
IDE2IDAgUgovSyAzMj4+CmVuZG9iagoyNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjU5IDAgUgovSyAyNjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI2NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNjIgMCBSCi9QZyAxNiAwIFIKL0sgMzM+PgplbmRvYmoKMjYyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OSAwIFIKL0sgMjYzIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyNjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY0IDAgUgovUGcgMTYgMCBSCi9LIDM0Pj4KZW5kb2JqCjI2
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI2NSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2NiAwIFIKL1BnIDE2IDAgUgov
SyAzNT4+CmVuZG9iagoyNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5
IDAgUgovSyAyNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3Mild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjgg
MCBSCi9QZyAxNiAwIFIKL0sgMzY+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI1OSAwIFIKL0sgMjY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyNzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjcwIDAgUgovUGcgMTYgMCBSCi9LIDM3Pj4KZW5kb2JqCjI3MCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI3MSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MiAwIFIKL1BnIDE2IDAgUgovSyAzOD4+CmVu
ZG9iagoyNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAy
NzMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3OCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzQgMCBSCi9QZyAx
NiAwIFIKL0sgMzk+PgplbmRvYmoKMjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI1OSAwIFIKL0sgMjc1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyODApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjc2IDAgUgovUGcgMTYgMCBSCi9LIDQwPj4KZW5kb2JqCjI3NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI3NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjgyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgMjIwIDAgUgovSyBbMjYwIDAgUiAyNjIgMCBSIDI2NCAwIFIgMjY2IDAgUiAy
NjggMCBSIDI3MCAwIFIgMjcyIDAgUiAyNzQgMCBSIDI3NiAwIFJdPj4KZW5kb2JqCjI4MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc5IDAgUgovUGcgMTYgMCBS
Ci9LIDQxPj4KZW5kb2JqCjI3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NzggMCBSCi9LIDI4MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4
MSAwIFIKL1BnIDE2IDAgUgovSyA0Mj4+CmVuZG9iagoyODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjc4IDAgUgovSyAyODIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI2OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyODMgMCBSCi9QZyAxNiAwIFIKL0sgNDM+PgplbmRvYmoKMjgzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3OCAwIFIKL0sgMjg0IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg1IDAgUgovUGcgMTYgMCBSCi9LIDQ0Pj4K
ZW5kb2JqCjI4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9L
IDI4NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
ODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NyAwIFIKL1Bn
IDE2IDAgUgovSyA0NT4+CmVuZG9iagoyODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjc4IDAgUgovSyAyODggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI3NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjkwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyODkgMCBSCi9QZyAxNiAwIFIKL0sgNDY+PgplbmRvYmoKMjg5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3OCAwIFIKL0sgMjkwIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyNzYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkxIDAgUgovUGcgMTYgMCBSCi9LIDQ3Pj4KZW5kb2JqCjI5
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI5MiAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc4KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5MyAwIFIKL1BnIDE2IDAgUgov
SyA0OD4+CmVuZG9iagoyOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4
IDAgUgovSyAyOTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTUg
MCBSCi9QZyAxNiAwIFIKL0sgNDk+PgplbmRvYmoKMjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI3OCAwIFIKL0sgMjk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyODIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCAyMjAgMCBSCi9LIFsyNzkgMCBSIDI4MSAwIFIgMjgzIDAgUiAyODUgMCBSIDI4NyAwIFIg
Mjg5IDAgUiAyOTEgMCBSIDI5MyAwIFIgMjk1IDAgUl0+PgplbmRvYmoKMjk5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTggMCBSCi9QZyAxNiAwIFIKL0sgNTA+
PgplbmRvYmoKMjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIK
L0sgMjk5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjMwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAwIDAgUgov
UGcgMTYgMCBSCi9LIDUxPj4KZW5kb2JqCjMwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyOTcgMCBSCi9LIDMwMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjY4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMwMiAwIFIKL1BnIDE2IDAgUgovSyA1Mj4+CmVuZG9iagozMDIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDQgMCBSCi9QZyAxNiAwIFIKL0sgNTM+PgplbmRvYmoK
MzA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzA1IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA2IDAgUgovUGcgMTYgMCBS
Ci9LIDU0Pj4KZW5kb2JqCjMwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
OTcgMCBSCi9LIDMwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc0
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMw
OCAwIFIKL1BnIDE2IDAgUgovSyA1NT4+CmVuZG9iagozMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI3NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMTAgMCBSCi9QZyAxNiAwIFIKL0sgNTY+PgplbmRvYmoKMzEwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzExIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzEyIDAgUgovUGcgMTYgMCBSCi9LIDU3Pj4K
ZW5kb2JqCjMxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9L
IDMxMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgwKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
MTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNCAwIFIKL1Bn
IDE2IDAgUgovSyA1OD4+CmVuZG9iagozMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjk3IDAgUgovSyAzMTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI4MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIy
MCAwIFIKL0sgWzI5OCAwIFIgMzAwIDAgUiAzMDIgMCBSIDMwNCAwIFIgMzA2IDAgUiAzMDggMCBS
IDMxMCAwIFIgMzEyIDAgUiAzMTQgMCBSXT4+CmVuZG9iagozMTggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNyAwIFIKL1BnIDE2IDAgUgovSyA1OT4+CmVuZG9i
agozMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMTgg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzIwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTkgMCBSCi9QZyAxNiAw
IFIKL0sgNjA+PgplbmRvYmoKMzE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDMxNiAwIFIKL0sgMzIwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjMyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzIxIDAgUgovUGcgMTYgMCBSCi9LIDYxPj4KZW5kb2JqCjMyMSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzMTYgMCBSCi9LIDMyMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjcwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDMyMyAwIFIKL1BnIDE2IDAgUgovSyA2Mj4+CmVuZG9iagozMjMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMjQgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzI2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjUgMCBSCi9QZyAxNiAwIFIKL0sgNjM+
PgplbmRvYmoKMzI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIK
L0sgMzI2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzQpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjMyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI3IDAgUgov
UGcgMTYgMCBSCi9LIDY0Pj4KZW5kb2JqCjMyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzMTYgMCBSCi9LIDMyOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjc2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMyOSAwIFIKL1BnIDE2IDAgUgovSyA2NT4+CmVuZG9iagozMjkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMzAgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzMyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzEgMCBSCi9QZyAxNiAwIFIKL0sgNjY+PgplbmRvYmoK
MzMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzMyIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMzIDAgUgovUGcgMTYgMCBS
Ci9LIDY3Pj4KZW5kb2JqCjMzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
MTYgMCBSCi9LIDMzNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjIwIDAgUgov
SyBbMzE3IDAgUiAzMTkgMCBSIDMyMSAwIFIgMzIzIDAgUiAzMjUgMCBSIDMyNyAwIFIgMzI5IDAg
UiAzMzEgMCBSIDMzMyAwIFJdPj4KZW5kb2JqCjMzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTYgMCBSCi9LIDY4Pj4KZW5kb2JqCjMzNiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzUgMCBSCi9LIDMzNyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY2KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzOCAwIFIKL1BnIDE2IDAgUgovSyA2
OT4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAg
UgovSyAzMzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDAgMCBS
Ci9QZyAxNiAwIFIKL0sgNzA+PgplbmRvYmoKMzQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMzNSAwIFIKL0sgMzQxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjM0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzQyIDAgUgovUGcgMTYgMCBSCi9LIDcxPj4KZW5kb2JqCjM0MiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzUgMCBSCi9LIDM0MyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NCAwIFIKL1BnIDE2IDAgUgovSyA3Mj4+CmVuZG9i
agozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNDUg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBSCi9QZyAxNiAw
IFIKL0sgNzM+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDMzNSAwIFIKL0sgMzQ3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzQ4IDAgUgovUGcgMTYgMCBSCi9LIDc0Pj4KZW5kb2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzMzUgMCBSCi9LIDM0OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjc4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM1MCAwIFIKL1BnIDE2IDAgUgovSyA3NT4+CmVuZG9iagozNTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNTEgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzUzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTIgMCBSCi9QZyAxNiAwIFIKL0sgNzY+
PgplbmRvYmoKMzUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIK
L0sgMzUzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODIpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjMzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMjAgMCBSCi9LIFszMzYg
MCBSIDMzOCAwIFIgMzQwIDAgUiAzNDIgMCBSIDM0NCAwIFIgMzQ2IDAgUiAzNDggMCBSIDM1MCAw
IFIgMzUyIDAgUl0+PgplbmRvYmoKMjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1Rh
YmxlCi9QIDIwIDAgUgovUGcgMTYgMCBSCi9LIFsyMjEgMCBSIDEwIDI0MCAwIFIgMjU5IDAgUiAy
NzggMCBSIDI5NyAwIFIgMzE2IDAgUiAzMzUgMCBSXT4+CmVuZG9iagozNTUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NCAwIFIKL1BnIDE2IDAgUgovSyA3Nz4+
CmVuZG9iagozNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9Q
ZyAxNiAwIFIKL0sgWzExIDM1NSAwIFJdPj4KZW5kb2JqCjM1NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU2IDAgUgovUGcgMTYgMCBSCi9LIDc4Pj4KZW5kb2Jq
CjM1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAzNTcgMCBS
Pj4KZW5kb2JqCjM1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzU4IDAgUgovUGcgMTYgMCBSCi9LIDc5Pj4KZW5kb2JqCjM1OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAzNTkgMCBSPj4KZW5kb2JqCjIwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0RvY3VtZW50Ci9MYW5nIChlbikKL1AgMTkgMCBSCi9LIFsyMSAw
IFIgMjMgMCBSIDI1IDAgUiAyNyAwIFIgNDAgMCBSIDQyIDAgUiA0MyAwIFIgNDUgMCBSIDEzNSAw
IFIgMTM3IDAgUiAxMzkgMCBSIDE0MSAwIFIgMTQyIDAgUiAxNDMgMCBSIDE0NSAwIFIgMTQ2IDAg
UiAxNDcgMCBSIDE0OSAwIFIgMTUwIDAgUiAxNTEgMCBSIDE1MyAwIFIgMTU0IDAgUiAxNTUgMCBS
IDE1NyAwIFIgMTU4IDAgUiAxNTkgMCBSIDE3NiAwIFIgMTc4IDAgUiAxOTUgMCBSIDE5NyAwIFIg
MTk5IDAgUiAyMDQgMCBSIDIwOSAwIFIgMjE0IDAgUiAyMTYgMCBSIDIxOCAwIFIgMjIwIDAgUiAz
NTQgMCBSIDM1NiAwIFIgMzU4IDAgUl0+PgplbmRvYmoKMzYwIDAgb2JqCls0MyAwIFIgNDcgMCBS
IDQ5IDAgUiA1MSAwIFIgNTQgMCBSIDg1IDAgUiAxMDkgMCBSIDQ1IDAgUiAyMiAwIFIgMjQgMCBS
IDI2IDAgUiAyOSAwIFIgMzAgMCBSIDMxIDAgUiAzMyAwIFIgMzQgMCBSIDM1IDAgUiAzNiAwIFIg
MzcgMCBSIDM4IDAgUiAzOSAwIFIgNDEgMCBSIDQyIDAgUiA0NCAwIFIgNDggMCBSIDUwIDAgUiA1
MiAwIFIgNTUgMCBSIDU4IDAgUiA2MCAwIFIgNjIgMCBSIDY1IDAgUiA2NyAwIFIgNjkgMCBSIDcy
IDAgUiA3NCAwIFIgNzYgMCBSIDc5IDAgUiA4MSAwIFIgODMgMCBSIDg2IDAgUiA4OSAwIFIgOTEg
MCBSIDkzIDAgUiA5NiAwIFIgOTggMCBSIDEwMCAwIFIgMTAzIDAgUiAxMDUgMCBSIDEwNyAwIFIg
MTEwIDAgUiAxMTMgMCBSIDExNSAwIFIgMTE3IDAgUiAxMTggMCBSIDExOSAwIFIgMTIwIDAgUiAx
MjMgMCBSIDEyNSAwIFIgMTI3IDAgUiAxMzAgMCBSIDEzMiAwIFIgMTM0IDAgUl0KZW5kb2JqCjM2
MSAwIG9iagpbMTM1IDAgUiAxNzYgMCBSIDE5NSAwIFIgMTM2IDAgUiAxMzggMCBSIDE0MCAwIFIg
MTQxIDAgUiAxNDIgMCBSIDE0NCAwIFIgMTQ1IDAgUiAxNDYgMCBSIDE0OCAwIFIgMTQ5IDAgUiAx
NTAgMCBSIDE1MiAwIFIgMTUzIDAgUiAxNTQgMCBSIDE1NiAwIFIgMTU3IDAgUiAxNTggMCBSIDE2
MSAwIFIgMTYyIDAgUiAxNjMgMCBSIDE2NSAwIFIgMTY2IDAgUiAxNjcgMCBSIDE2OSAwIFIgMTcw
IDAgUiAxNzEgMCBSIDE3MyAwIFIgMTc0IDAgUiAxNzUgMCBSIDE3NyAwIFIgMTgwIDAgUiAxODEg
MCBSIDE4MiAwIFIgMTg0IDAgUiAxODUgMCBSIDE4NiAwIFIgMTg4IDAgUiAxODkgMCBSIDE5MCAw
IFIgMTkyIDAgUiAxOTMgMCBSIDE5NCAwIFIgMTk2IDAgUiAxOTggMCBSIDIwMCAwIFIgMjAyIDAg
UiAyMDMgMCBSIDIwNSAwIFIgMjA3IDAgUiAyMDggMCBSIDIxMCAwIFIgMjEyIDAgUiAyMTMgMCBS
IDIxNSAwIFJdCmVuZG9iagozNjIgMCBvYmoKWzIxNiAwIFIgMjIyIDAgUiAyMjQgMCBSIDIyNiAw
IFIgMjI4IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjM0IDAgUiAyMzYgMCBSIDIzOCAwIFIgMjIwIDAg
UiAzNTQgMCBSIDIxNyAwIFIgMjE5IDAgUiAyMjMgMCBSIDIyNSAwIFIgMjI3IDAgUiAyMjkgMCBS
IDIzMSAwIFIgMjMzIDAgUiAyMzUgMCBSIDIzNyAwIFIgMjM5IDAgUiAyNDIgMCBSIDI0NCAwIFIg
MjQ2IDAgUiAyNDggMCBSIDI1MCAwIFIgMjUyIDAgUiAyNTQgMCBSIDI1NiAwIFIgMjU4IDAgUiAy
NjEgMCBSIDI2MyAwIFIgMjY1IDAgUiAyNjcgMCBSIDI2OSAwIFIgMjcxIDAgUiAyNzMgMCBSIDI3
NSAwIFIgMjc3IDAgUiAyODAgMCBSIDI4MiAwIFIgMjg0IDAgUiAyODYgMCBSIDI4OCAwIFIgMjkw
IDAgUiAyOTIgMCBSIDI5NCAwIFIgMjk2IDAgUiAyOTkgMCBSIDMwMSAwIFIgMzAzIDAgUiAzMDUg
MCBSIDMwNyAwIFIgMzA5IDAgUiAzMTEgMCBSIDMxMyAwIFIgMzE1IDAgUiAzMTggMCBSIDMyMCAw
IFIgMzIyIDAgUiAzMjQgMCBSIDMyNiAwIFIgMzI4IDAgUiAzMzAgMCBSIDMzMiAwIFIgMzM0IDAg
UiAzMzcgMCBSIDMzOSAwIFIgMzQxIDAgUiAzNDMgMCBSIDM0NSAwIFIgMzQ3IDAgUiAzNDkgMCBS
IDM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUl0KZW5kb2JqCjM2MyAwIG9i
ago8PC9UeXBlIC9QYXJlbnRUcmVlCi9OdW1zIFswIDM2MCAwIFIgMSAzNjEgMCBSIDIgMzYyIDAg
Ul0+PgplbmRvYmoKMzY0IDAgb2JqCjw8L0xpbWl0cyBbKG5vZGUwMDAwMDAzOCkgKG5vZGUwMDAw
MDI4MildCi9OYW1lcyBbKG5vZGUwMDAwMDAzOCkgNDcgMCBSIChub2RlMDAwMDAwNDApIDQ5IDAg
UiAobm9kZTAwMDAwMDQyKSA1MSAwIFIgKG5vZGUwMDAwMDI2NikgMjIyIDAgUiAobm9kZTAwMDAw
MjY4KSAyMjQgMCBSIChub2RlMDAwMDAyNzApIDIyNiAwIFIgKG5vZGUwMDAwMDI3MikgMjI4IDAg
UiAobm9kZTAwMDAwMjc0KSAyMzAgMCBSIChub2RlMDAwMDAyNzYpIDIzMiAwIFIgKG5vZGUwMDAw
MDI3OCkgMjM0IDAgUiAobm9kZTAwMDAwMjgwKSAyMzYgMCBSIChub2RlMDAwMDAyODIpIDIzOCAw
IFJdPj4KZW5kb2JqCjM2NSAwIG9iago8PC9LaWRzIFszNjQgMCBSXT4+CmVuZG9iagoxOSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RUcmVlUm9vdAovSyAyMCAwIFIKL1BhcmVudFRyZWVOZXh0S2V5IDMK
L1BhcmVudFRyZWUgMzYzIDAgUgovSURUcmVlIDM2NSAwIFI+PgplbmRvYmoKMzY2IDAgb2JqCjw8
L1R5cGUgL0NhdGFsb2cKL1BhZ2VzIDE4IDAgUgovTWFya0luZm8gPDwvVHlwZSAvTWFya0luZm8K
L01hcmtlZCB0cnVlPj4KL1N0cnVjdFRyZWVSb290IDE5IDAgUgovVmlld2VyUHJlZmVyZW5jZXMg
PDwvVHlwZSAvVmlld2VyUHJlZmVyZW5jZXMKL0Rpc3BsYXlEb2NUaXRsZSB0cnVlPj4KL0xhbmcg
KGVuKT4+CmVuZG9iagozNjcgMCBvYmoKPDwvTGVuZ3RoMSA0NDYyMAovRmlsdGVyIC9GbGF0ZURl
Y29kZQovTGVuZ3RoIDEwODk2Pj4gc3RyZWFtCnic7XwJdFRV1u4+Z59zp5puJVWVVIYaEooQAyQk
JBAGKZE5iIiITIEwFYMMkYCIAQltO0sLjYyijI2oiBFoFQyKGLuVoYGWaCPSaAPqryXSPkQMycn7
760E0e5e/b+1/rf+t96qb1fde+qO5+x99nRO3QsEAOxQBQhlt96emz9jonU2AHkKAIZNmDGuvPNj
llsASBQAtky4Z07gxj0dFADeDYAOjZRPnjGK3nURgC4FgO2Tx1WUgwwyABjHWydPnx8573hwAkDR
aoA2l6dMGjexzbSB3QDIaAAomjJl0jj7y6kBANL5P6/fasqMOfcOuif9Q4CxSwEG1UyfNWHcuunb
xgA4OgNklc0Yd2+595LUDgCuAEBg5rgZk0Lbb7ofAI1rivJZFXOaTsFIAJJs7C+fPal8wbhNXwDI
SwHk5wCAggK0qQkQCEDiyzgIcuBesAIFHcJgtOwbGgQFGCCYaPqLcb1/AgIgzxDpAHrwh9k/5juO
GFuuR+LL5hY65nXxu3Pnxzq6fQ9+xdzzaf3x4pb1D7MbdjiOqJOBGDVruTZbQWuAA/ACvgaA+GJr
/AgiNAGAWhREiVHKjGPDAOGWew6O9J4IAQhcJZJLuMhaeQY5Wwakqamp+QDjDkbLXDEOgAsYGLIL
QACYuQ5BNrSFAiiEHtAX7oA7YSqUw30ZCVeJeRXjiDaQA+3NI26CErgTxsFdMDsj4So0NTWd/Vf0
1ePJL/2SR/+I12SJM6QE2gb0ahrqP7E6fNvwwHsjgu3a/uJnQJcD1TC42jY/8HpT0+DhLJWPqOZp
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
/XfvYDfAthj/ugGQOoAmeaGGn4GItAVq+LzYV1r2Uz3N4wqghnuhRr4MNdJOqJGOQISfjq2lbKjh
78ByPhc0aZExFwSgfGCMmP978AgM53thO3vTXI/mM2A4VkKWWd4J2+mbRhYCwIfEysoweMHYzhfF
zjP58R1sZ+/ANPwAUvlO2MA7gV+eCP14Nvh5J/CybYYuxxFHHHHEEUccccQRRxxxxBFHHHHEEUcc
ccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUccccQRRxxx/L8L49mR/+k6xBFHHHHEEUccccQR
RxxxxBFHHHHEEUccccQRRxxxxBFHHP9vQDLex3YBcv43tMB1MAplbmRzdHJlYW0KZW5kb2JqCjM2
OCAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUgL0FBQUFBQStEZWphVnVT
YW5zLUJvbGQKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAov
U3RlbVYgOTEuNzk2ODc1Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250
QkJveCBbLTEwNjkuMzM1OTQgLTQxNS4wMzkwNiAxOTc1LjA5NzcgMTE3NS4yOTI5N10KL0ZvbnRG
aWxlMiAzNjcgMCBSPj4KZW5kb2JqCjM2OSAwIG9iago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3Jp
cHRvciAzNjggMCBSCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovU3VidHlwZSAv
Q0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVn
aXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAg
WzYwMC4wOTc2NiAwIDAgMzQ4LjE0NDUzXSA4IFsxMDAxLjk1MzEzIDAgMCA0NTcuMDMxMjUgNDU3
LjAzMTI1IDAgODM3Ljg5MDYzIDM3OS44ODI4MSAwIDM3OS44ODI4MSAzNjUuMjM0MzhdIDE5IDI0
IDY5NS44MDA3OCAzNCBbNTgwLjA3ODEzIDAgNzczLjkyNTc4IDc2Mi4yMDcwMyA3MzMuODg2NzIg
ODMwLjA3ODEzIDY4My4xMDU0NyA2ODMuMTA1NDcgODIwLjgwMDc4IDAgMCAwIDc3NC45MDIzNCA2
MzcuMjA3MDMgOTk1LjExNzE5IDgzNi45MTQwNiA4NTAuMDk3NjYgNzMyLjkxMDE2IDg1MC4wOTc2
NiA3NzAuMDE5NTMgNzIwLjIxNDg0IDY4Mi4xMjg5MSA4MTIuMDExNzIgMCAxMTAzLjAyNzM0XSA2
OCBbNjc0LjgwNDY5IDcxNS44MjAzMSA1OTIuNzczNDQgNzE1LjgyMDMxIDY3OC4yMjI2NiA0MzUu
MDU4NTkgNzE1LjgyMDMxIDcxMS45MTQwNiAzNDIuNzczNDQgMCA2NjUuMDM5MDYgMzQyLjc3MzQ0
IDEwNDEuOTkyMTkgNzExLjkxNDA2IDY4Ny4wMTE3MiA3MTUuODIwMzEgMCA0OTMuMTY0MDYgNTk1
LjIxNDg0IDQ3OC4wMjczNCA3MTEuOTE0MDYgNjUxLjg1NTQ3IDkyMy44MjgxMyA2NDUuMDE5NTMg
NjUxLjg1NTQ3IDU4Mi4wMzEyNV0gMzIyOSBbODM3Ljg5MDYzXSA1MDM3IFs4MTAuMDU4NTkgNzQx
LjIxMDk0XV0KL0RXIDA+PgplbmRvYmoKMzcwIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUK
L0xlbmd0aCAzNDI+PiBzdHJlYW0KeJxdkstugzAQRff+Ci+TReQHkIeELBEIEos+VJoPIGagSMVY
xlnw9xWeNJW6AHSGe7kzjFleFZUZPGXvbtI1eNoNpnUwT3engd6gHwwRkraD9g8Kdz02lrC8Kupl
9jBWpptImlLKPqAfZu8Wusna6QZbwt5cC24wPd1c83pLWH239htGMJ5yohRtoSMsf2nsazMCZcG2
q1owfvDL7prXf4rPxQKVgQV2o6cWZttocI3pgaScc65oWpZlqQiY9t/7Pbpunf5qXFBHiqacS64C
HZGSQAIpQpISqQwUZYGSw0r5qVA0lVLIkPn4+uk366+1czDxHFOOmHnBYonFM0aLQGKPxQt2ECNh
dCywiPYIe43RHqMyxqA9KmNUJjjxHpVJgsUiPA5SkVRE2UoiylZDeeb8MRXOsf7UdfnPjem7c2B8
OCFhS+t+BgPPQ2Qnu7rW6we/3avdCmVuZHN0cmVhbQplbmRvYmoKNCAwIG9iago8PC9UeXBlIC9G
b250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0Vu
Y29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzM2OSAwIFJdCi9Ub1VuaWNvZGUg
MzcwIDAgUj4+CmVuZG9iagozNzEgMCBvYmoKPDwvTGVuZ3RoMSA0NzEzMgovRmlsdGVyIC9GbGF0
ZURlY29kZQovTGVuZ3RoIDEyODM4Pj4gc3RyZWFtCnic7X0JdFRVuu6/pzPVeGrIPFRSGQhTQkKA
AEoZAZnUqIAEDQYIYVAEjYAQ6TBIQgSaMQExQlRAjIoRERPAOYoQcGiINg19bSWKQ0Taph1CZeet
fSqBQHe/e/u+t9Zd7636/tQ5J+dU7fOff+9/3LsSQABghSVAIP/WO1LT7xv0nRkAbQKA8VNnT577
VejksQCoBQCqps5/yAMzo7MAmAKAeOHc6bMf6Dt/FgBeCQDPT59cNBdkkAFAvN88/b6FhUNCfs0C
yDgDkDl3xrTJBcm5Y24FQHcDQL8ZM6ZNtmyP9ACgAQCQMGP2Qw+v+FNqX4CZYwBu+fC+OVMndx8a
VQJgnguQPGv25IfnhsVJDwDArwDguX/y7Glxedd9B0D6AqCTc+cUPdR+GiYCoDBxfe6D0+YOkv8K
ALICwGYAAAYFcHs7EEAAzn1kLPSAGWAGDHZ4HBQA6sYhoAAFAgba/yja+ydAAPJsHg1g5b982nqb
NVec6QrnK8YZPKluzFH/y/fYBv8dYhXjyl9aP8nq3P/yqX+MNVc9AyA462ybWtE6YAAsgz0OgGIC
e/IZFGIHADZJhCgUYwoAxAfg67xnTuGwAvCB5xKWXNyFtsqz0dl8QO2ft3e8QdxBPJkrIAFwAQXR
dzFgBwJW8EAKDICBcDPkwJ2wCJ6Dl+E1+CzecUlIDcADidADBsINcCvcDpO7XIf29vaz19A7Afpu
VdjL10rnWrwmS4wSjKCnx16LE0cW1Ppum+D5IDeuV89rfvXYZU8t5NRaFnrq2ttzJtBIllvLompJ
olJLE71f/KuLX/TqOTpngqe2bdjQjlaH5Q/t1XP0HRNqcaL4bWhuXFyvnsOGGtfETWtZYi1LHJlf
65k6w/OY/THvwMfs0wb2EuzKMFFIkKoAKA1GdRwjCIG+HcdipPXsOCZdztMuxwzCAj1BVZDABQBD
YRrMgskwHubBHTAZ7ociGA/T4EEogpkwB+4HD6RDb8iA/pANc2AO3HvVZzyXP3UjzIG5sBAehJkw
HWbAQ+CBbjAVUowW0iANMsADU2AheCAbZsJDUAQPwYMwDSbDbOgJHhgJ98NU6A0euAHug/vAA7df
bqvI+G0aFBm8zYdpUAC9Qfsv3LXf5buOhckwH2bDLOO5pht8TIYZ/+Ydr376qTDDeP7pxjs9MNl4
Ig/MNCQ3F+bBFLgPZsJU8EABzIHZMNm4pqFMqINGaIS3oQaq0C6og0IAeAAaoRrvhRUwD+rgXdSI
ynEvaIRdcAFOQA2UQSOpoYBGQQY0AsAphuEiGgv7oAplIRfKkiUK9Ba6j95O6+g5ehz60yJ6nObT
IpRBnmbj2S42nmWR97ADjkAs1KHPoQgOkG9JBjlEh1IrfE6Okxr4itRQoe2NsBZ2QDHUgQvNgRJc
jG+HtXCYHYetsBXmQCMcR9vQCbgAB9ByaIIthOIRsA01wdvQCD/DcjIWlwCQDFwIJ+Aw7IDjsBa2
QhEF1oQ04LgH7BDcA8AUYxtNerEmgy5ACRTDWNgh1Uku2YtOGBLbhd5FLdJGqIYT5G7yADmNVlAv
3U1HwNqABEg+rGVNaKv4jFSIFtJ8g4pF63gBzUc18C3Nl6dAMbwnnggA9uHb2XEohENQCAskOxxH
g9AKUg5rQVyNhuPyKJoKVaIFeTHMAYA5JNMYR8WwB/ZCL1IJa3Fx4Hml/uxnWAtV9AtcCGvRGvwz
HCdDIQUK6XkoEiYQKgHq8BJf+yVOWl3kt0Tyazr5pZL8bCV/5+QiJ39LJD9ZyV8ryYVE8uNjN7Af
OTlfSX6oJC2t5PtW8h0n3w4k32STc5x8nU6+ar6DfVVJmh+7gTXfQc5+mcrOtpIvU8kXnPyFk8/T
yX+4yJ8ryRlOTjvInxaTUwfJHzn59LEb2KeLSdPJm1jTYnLyJnLiD5HsBCd/iCSfcPIxJx9x8iEn
xyvJscYYdoyTxhhyNJ0c4eT9FTp7P4q8F0IaOHmXk3c4eZuTtzh5k5M3OHmdk0OcHOTkgE7qSxNZ
PSd1rx1kdZy8tj+PvXaQvLaE7n81ke3P87WT/T76aiLZx8krlWQvJy9zUsvJS5zsKSAvWskLzyey
FwrI8zUO9nwiqXGQ5x67gT3XSnZz8iwnuzjZ6SA7OHnmaSt7Jp08bSVPFZDqx25g1ZVkOyfbnjSz
bZw8aSZVT4SzqgLyxFY7eyKcbLWTxzWyhZPNlRa2mZNKC6l47AZWUUk2bbSyTd3IRivZ0ErWrzvI
1nOybm0eW3eQrFtC1/4+ka3NI2t99PeJZA0nq1f1Zqs5WdWbPFaayB67gZSvNLFyF1lpImWliays
gJSu0FlpIlmhk0c5Wb5MZ8s5WaaTpZws4aSEE1/77xYvZr/jZPFi8kgBKR7rZsWJZBEnCzl52EoW
mMl8jczj5KFWUtRKHmwlD7SSuZzM4eR+Tu6LI/dyMkvPZrPuIDM5mbGYTNezWSEn0zgp4GQqJ1M4
mTyQ5LeSSWaSx8ldnEzkJHeCxnJbyQSN3BkSzu5MJ+M5GTfWzcZlk7FucgeyszvCyO0uctsoJ7uN
kxwTuZWTW262s1s4udlOxnAyepSTjeZk1Eg7G+UkI6MtbKSdjLCQmzgZXkmGVZKhnNyIe7EbW0n2
QXLDaOLjZAgn11/nYNe7yHWDbew6Bxk8yMIG+9ptZJCFDOQki5MB/V1sQCvp38/O+rtIv0wT62cn
mSbSN4ZkWEh6HxNL56SPiaSlmliahaSaSO9eKuttJ71U0jOd9OieyHoUkO4pDtY9kaQ4SLfkRNbt
BpKcSJISTSzJRhJNJIETLyfxNhKH7CzOQTwFJLaVxERbWEwBibaQKD2bRXES2Uoiskm4ns3COQkr
IKEh4SyUkxBkZyHhxM2JixMnJw49mzk40XEvpmcT+2JiKyBWTizmEGbhxIzszBxCTJxodqJyouBe
TOFEdhGpgFBkZ5QTn5vgXoxwgpGd4V4E2QlwgupQwYo1qMf/C4D/aQb+t4gGgPhr6FX0LXbgUXge
noe344P4E/wV0cgYspxiOp+eYOnsSfalNFoaLc26is7JQ+TH5CPyr0q8Mk95RjmscHW9+oqWpqVp
87RXtVdNQ0wHTX8zZ5p3Wpb9I1nDrAXWl6yXbNNsL9vd9tvsC+379d76GP1F/VvHQEe5449Om/MN
5yXXda4P3X8JeTq0LPSHf01hv7uGXu1CR//PKLx3kIIUpCAFKUhBClKQghSkIAUpSEEKUpCCFKQg
BSlIQfr/loYGKUj/RcoPnx1eHr4z/JXwj4IUpCAFKUhBClKQghSkIP3/SxHJEQsj6oxvexTySlrI
dgABGSJ8ZnoJpEtIYSWYQmrDyZY+YD/ZcrIlzanH6YlxelwhBX8RifR/xStl668/PSilAIMH2s/K
KewCmCAUvJAMGVDu65dgS0xKTLIlJyRnwwZzzIbea8I2JEgbzGuSHKu7JazvmxwXmagSi9uqWmxx
lh7WSIutj6mv3T+6Vh07utY09q7RtWaxcYmNVWwsY++aUA992t8akNvQcrHFfv7n83qW7sjqA/bm
9IuDm40z9vNpo++YINvZD+KVG4/iJbcrJCO9X2bfpOT0ELdL8sYnZfbt1/V8YgbyOrtcY5/cOXXq
neOmTh237cDBJ6sPHPRvHj91yp13Ti0gfar9E6tjtx06uH17/QG8ftOjyyoqli2vKDlz8ODp0wcP
ncaTK5Y9umnTo0srS377m2Q5ffD1P50+dOCMkPTS9rOMswugQho67qu0IKu5VHfoplLN5HDoaimo
7hC3jCSlNCTEjRFBpdEx0VCqQkxMtCcWx8XomlMLDXGTMJfu1GQFS6rudGoYYQKBSzjMrTs1lzib
7TCpRAIthnRzW6VuyVJFWI+K5E0J68NWW51ab5NVhd4Od7I1hvR2JMdZdZszjjgi7X3s/paGkydb
7O8HRJulix89qw+kvt/889fn7eft7+uOLD1U/FwWNPtBD80SR112V59TfpDt1sCh9cqZy2dz4/fa
0hHK8+2VTSxeTYmCKBSLQ03doTtKcgyEvo6hpkmQiyZq4xwTIybG5qZNjymGJ2ArehxvVipMG90V
IRXxj/eKVU2qWdHNyeZuYThSDTeFm8P1KFeUOyQ6Nj0ZklGK6nV0d3Z3dXOnpg9S+zqynEPSR6lj
XKPdw8NvTR+PJqq55nGOXOfdsfekzzLP1PPT56GF5kX6RtiINuMKViVXKduVreoTpq3mdenV6bXp
WXmQh6woMJb6q+h61D9DwjLyJluRNx4y+/br3xtl9u2XkR4S6u6NvMawQz/dNe5k9T27RvJi5B+U
LR0wz8hDof61M5qX/5V/WFqalv4fdXfsHHfntqEzlw8i3tuemrDhnSE+vLbt19zGBx/l/Hf87Mbc
O5HzsyVfTB2yePDT7yUk7E/tM2dCxnRA8B6pQXNYExDo79PQo7CUAsOUCs1yjB1d6zS0CAstEtp9
sSUN+Sw+lsPy2Vy2jlUzKQ/pXh3NqWFNbU24ByCo5T/hYskBFujvs0lbYLPVIgNxSODUrPYzoskJ
9aCJFkfX2oxj8A3IbU5v0bOEcvpb0pCE3S5HqDcJZ/Z19MfFpcuWr6iurNi0WXJ8za8/d44P+up7
9P5fPkcNLYBgB/8JzzHuF+uzyeJ+MgKTgzoVsNrPDL54pV1nRojD7cKyt58jsy/eUV1ZUVFZvWL5
csnRwgd//hc+8Puv0HvnzqF3AMEpAHaaUTCB16eDiqpkwrCbQqgmuRWz/Yx/sH9wSx9IPTnYP7gh
Delx7jjdq8dlxulkD+7VdmJ32wnci9G2EzXioAb3AgTb2h3oXeDAINxnJttguUQoCocwye5vOXks
wGP/DDfxOi+c2LH0dv4Cfwv5AEEB+hyX4OVAQN8PVZgioPYzxwxjm+aMc8cV4Mi2r/DyHeJbhKcB
0B7g4r2vwXIsmqd2v+DUaNt7+sQJzsW359qz8V6j33v5XBCBMMIRBEg23g5LKQZEUhsMsV1sucZC
ZiAvVmrafq1hTb/NFpaqrP0sXdtpz31OqdoB1eb1jtVhapQthkS5I8Ps/paLYvQ0CzOchuKxbndk
pDt0O05OB90O3nixxauqnnyy6sknn3zyElL5L5cu8V+QynL4cX6MH+fHUQbKQH1RRjUv4qW8jBeh
NWghWoTWiKf+AoBOZE1iKPnc2aSa4mq2VIZqVYmVogjEIpP9ZMdoQ2K0tTQERJJ+Ubir0XdMyI1H
+2zERnFe/zidZSZmiA7laBR/HE07ikb5d9TQohF1I1qbagCJ7/fQUewCRME2X3J4RCQJi9IZBZ0x
mm1/St9kqXatp1CNwa5hpEWF2okULRTKPXZ0bUiHl5pQD8TwTSdb3nrLcEsGN13EzX5AtVF2w94h
X/o4Op6NlxfRRWx+ZFm4TIGG0wgayaIegvnSvIiiyIeilkFp+LKIZZHLonbD7kg9D/IS49xxmf2g
//Uos2+SN16SM69HGenU7ZJkCVA5fts/pgityZh887Ol95x4eNHJCd8g17C7wvnFmpqaBWj9wNmb
Ry6ozL7xWJ/0b965e+fcaP49IKhqP0uL2AXoBnN9vcHt1ErV2FKPs9ptqVY3SlHVno3e9dJq9zMp
IVFOIK7wqCSPPYq4YlUpRQghZGzn86vG8zecbLnYoocag62l+WJzi91wHOft53VHVhryqQUxk2Mn
ewriKOShGOR20bj4pOTMGBTwxj1QZuDgqscjQ9Y/wz/m30w6PGvsB7PfOFy/c8/+im3PbLnjjQeL
juR+jcy/J4mxDev+/FNi4rt90ivXPlqxa8HcouKEpH0ezyd7H3lejOsCALqDNQEGCyz1RSMLsQAh
lmwgJrmaIbJURWYNoiSFmg27ZhrbGXSYxYOdHNzQkm74wuaTg1vSHR0OkB6R7eyI6NLuJugOIyAX
ZsICeAzkENQDklAP0g/dgm4132oZjwrRPLSIrECWPMhTURzJ0DPcXsPKEIljxDN5U9ORtkks0X+W
HPdn7ObVKP9dw86cpQWsCaJhks9LI2S91B4dUS27qu3lFlwNSy2r5R0xoVFII1Gg2aUYux917Rd7
F9tsF9rScLLF3nBeKLDQ4K/P23lDoHeE8dGFzMHtgqu6RfTGn0l4W3XPCT1bUQI/yX+c9O6MiW/d
++LRoy/e9tRY1lTDN9hs/Px3f+V/93ga+6Ttr6ran5AEGNa2n6WVhj1JgAm+BKcEllIzVIdI1VEh
O+3V5vL49VGrE83xalR4jDOKxMVGJtr9LS0XW5oNE9Psb74yfHyuRmhEx/Fxcpw2skZJ3hGzNwbn
obyuAR0yPC0mnQ/i9QhzFJcegnes3L595crt25E65okxH5ywDdp77xeI8Qtf8jZ+HuWgyDFPkEEH
nn7q4MGnnj6AF9YlJPGf+I935vEfv/+af2cYqCloZ4ywULsB6AzWBBJM9YUxHRNMdMpoNquGpYQR
RBFIst1/rMHwVqn/YHZFB014HWQQDkEGuf2tAXr/Abk+xwSMJBLBstgINp3UQq0k50GeM86NvChu
N3mr7csTiLdlsKbxrUtZD/Ft7VXtZ+kqQ75eSIUbfYlhZqhOlqpjelU71sesTn4mLcyc0D3KnRBl
U6PckTEkyhYXmWb3N7RcbGgxBNupq8ZvWVlpV0XHIn5JyDDiY9lQV298Qmbffs7ON3jjJbxq3c6d
69bt2sl3LlsP7f/xOV+/dMMz/JdffuG/7BixfvmyjRuXLV+P39taVrb1idKyreM9e5e88vHHryzZ
64l/f+2pb745tfZ9NPmhZcseemjZMsBwAQC9S71GVhLls0rL6S5YjhkiFMIUu39wS7qwrhcDDlDo
0IUTJ4QbpF5ufFMf2AxDzzV4x3cD6Agoo1hYc6RrRAMdAyGarDMqiZOqTjRFXMgGIlcIO8BURZaM
b5urTDPZTzaEii4c3HyyxdE17L28U37o7FhxnBu/12MW4Wy2DdmwTbYpNpgA82EurAZVRgqWiEpD
UDgejybgHPN0NAM/jObjR8iDdIH8sFKGVuIl5i34cVJJQwOGQvhoEke8+BA/jxN58Vc46w8r2+5Z
2cSsbeFkT2sPVMKXAoEjALSFNYECOnjgRp83HCo0tcKxFFVoL8bqJgU7w2MZWKNCWHhUbxWiHDTO
7m9J97ecNCy24bSM3Corba8tHqE8pMcFOvnyQWJc16EQhzaioc88+eQz/BDqsWn9+k3chOm51iWP
VOzkFy61fYOPtP25bNXqFbiQXz/nwQfm7nrr5fKnXZ7GLR/8CRAUtZ9lyewChEM/X4TlKeserUJH
T8EeWhG6Xl8dIYdbIM1ljxAsdoQbgbwvbZ8tMjYSozxD0zu0u19/t/XyLyEsufDcsnbgF5AdwbJz
hbN+eJS/yBehUnRH6Q9sStM9k/hh/kd+ih+edM+JESPQdjQdzUDbbwIspMhqO6TY2+eGCnUpqrAr
2K4BC7ekQ5RKHUYEpGd1iOxiS9refKchrowAA4lxxj4FoY0XUSaK5V/wRp6NtqO9qJLP4Dl8Mku9
tACFod6oJwrdxTfzJfx3vBKQ0YerWBOYxL2lCoorYKlSQV/UGFJlEgXULMRxsqHhcl+l7Y21IJRn
2O6O1xFS2xaBD7dl4V/91wvTPLym7WxNR+te1gQqpPgcHa3TFxWGjKa1QNOBRxIN20xdG/YeIRPb
5uKcttqjos0RNW39oaMXhf2JhiyfB1gkqiCRFYrjKX2Pu8K6XlkdgyFK70szwsJN9hi7v8Xf7G+4
3Jv8pDA/aYlGpC3Rzv6joV17lr7L92PHPP51NX+az0Or0KQNSJ4z17+Kn+c/ICdy3Lu7Ca3f1VZy
xzj0OJqN7kePjxj+2T35/EP+Cf8D/zAx8ORskCHXnj6XUoFfpLBUk2QSxQaoqFOsfsOyDG5O97ek
7c0xpJqhx+kZwkfr3iNH8X8cPdoWf5Q1tVXhgtYeQsIQaBttNGLv3q/BS1g0ZyRcduFxwYhPjXgd
+SxpLJBsrWXbmSRa9x45epQ1tfYAQO2VvNBoxwTZPqcJg1zBamGpmSlSVgeLV7XZbNjtZr8YiEbb
Fp8lx5JvWWvZbjHatksd0dSRo8fP3jyk9H7W1LqR/3SxpvKdDonMMmLsH33dFJ1JTNYliRluzLCW
2QrDhMBLqsQQlRTBgikwQowwaHBLemcVgHYxgFQYQIUIA7jBhRHFqhKCu7FuSn/cj/VVbsLD2Y3K
ODwdz8cL2HK8kq1VNuEnlHPYLRGVqVIkCZeZRjQ5jHRjPaTucj/aj/WTMuU08w3ER4cxn+STfeYp
JJ/OYNPlBWyueRVZxX4vrZXXmreSJ6Un5f3kVfk98p78GflU/oZ8S79h30m/kF/Zb1LPvAcg7wFn
ho7ihF01+nQbom2RJIL/3JYherYcL2gb4T+LP2rr09G3VEiJQaLPbKgLiiIDgYocT/Rqc0uaT02T
c+QlZAmlgQHjjjtyFH/mv4c1BfKLIwBSLGsCM7zp60t0WZGxjrAidgSrmop0TVOzNRkThcBLiomp
CsGIaVIUvV6LAmoRWiMstJC6iEK7VF8ul1JEVLF3rlXIfTwRTkfFmhu7ZKeWhJNkj5ykebS+cqY2
Ez+Ci+WF2hK8TF6mrcMhFJmIE0USL+pJkpVual80mIxXctVpyix1vrJQXYrWkAr0BHEZcYiKRF6M
vEJ2qBdajEpQr/d4SSMvaWBNfoX82tqDxfqBQusXgA3bcKpLLlnhgIpALhluyyDhbnuY8Whdckmh
8hlGFpkcUH9jS5LP8DZEzpxBiLefQQPRw3wlf5+/x8vQQjaG1/Gv+Ne8Do1AESgSjdjB7+Lb+HZ+
F9qBpoiILWDV6RrDqjthoC8MVdiFYXfYNQVTYdeH6MKwuwJWICBqI5f0mWzuWPcQ9z3ul9zMsPCX
/SB1u2gPpHvRRr5m69Y1fAD64JLg7xI/ylLbPtpQVrph19nTf/6ybXeHVxnLmsAJUfCyL1NVZKJJ
OqGE6ZSSbImCm1B3heqqsCw1USYRXYWoECvTwsOpPsSlRZlptMFcg+BOD3iewYJFR5agruFloKbm
izGCkEVOxIAhhiUiUze4kQuHkFCaCIkoESeRZClJTlKSVE9MP9QPD0fD8Qw2j85jC5wrpZXyFmmL
HJtnJGqhTi/pjcTz6nEeEQJcFgVZc0Px9cdPvTlq1cNnjqIPEPiXt5XzDRUVG/ChkHW/4zNQSeWU
tnLW9Okf1xzAt7adL1u+fIXQLVFpeJpdgGT4nW+wxYytJhwTG6OoWNZwbGxMtmaKiaVuBO6nXJvC
KnRaAZsS1+uru8VopthIGeIjw6295HBXfDf7mYYWf0uzKFkGbOLFjnLw+5dVpWv9URQcUxDK2x+b
kppyawoJxBFG0Bv7T1LSVNQZA9MRRcfu2fnKgl2LvvyM/5mfm/XjkuKWB188VLa1+MujKPTvM//E
drzXv9+S+VOnxYb3OLX/1F/SUj8eNnzl7+5/JDas11vPv9+cJOx8KwD9ljWBDKN8VilgVHwkCnxM
sZ9s9jcbYy89DY2u1USOoBg5ggJKZ47gBDUW7MiOY2W76lPnqttVNY90VKwk+mPb+ca286ypprVJ
ZAgI9rafZSmsCXTw+UIUrJuAVVhXq7DUoURpA1AU3OC44lqM0mBAJdM7Ypw0tD/Wuda53UmEeQsE
/npGh3Lubdzz7jt7Gvnn/Gv+Ff+cNfnnXThx4gJZ5b+bn+Gfou4oQfDQGZVL8JovmQpvQ3RMAv5G
/K0prCME2YSil0CE3sAYkjsj75b0f2XvchQxxqcA6U5uojexiWQxWU5kCWSsUFUSYz2CRrDukISS
cApNYYmSRxkAGSgDD6aDWX9pBAxDw/BIOpLdJOXCeKkQz6Qz2SKYj+bjhXQhmyctUbbAZiklD/Li
UIaKMhAe1fb+CXQK/ekPbYdZ06VQ+m2rqJIOBZB3CRuPin0jWYTEVE2lEZpKIjSThiMQNpk0SZh+
plPWYfrNYEY6gDlbY5hIBF4yKWaTpiqBP3VlksFiP3kstMPXpv9zo395fzn5AMMH/CRhiWENNNAc
WjeWoHm06/H1rK+Wpo3BN7Nszafl4ln4XjZdy9eKcQl+hJWwJVolrmDRMqhYIUAlBgwkJFMFFFkF
lWqaGawRxE3dSrjZbvXQOOaRPLJH8aoJWqLJY/VYB+OBJJNmsDSln5plGmJOsw6H4WgUNjw3y5ay
5WzFp/jUodrNZp/VZ52Axyu55hxrIZ5OJtMpLF/Kl/OVArVAKzAtgPmoGD9MFtCH2EJpobxAmas8
bC4xl1hLcRlZScvZCvUx01rrZrrd+pL1LuGfRBeJXvKqyDv0GBqIss6KzXFezvl7/B3Omi456Hnx
au3B7K0XAENx+1naixaDBolwyJccHmsKVa3wXKhUb9U9pbEHouq9dfrqUDOEkjCLqphiieIalmT3
txw72ZKeHkjvG5ov+i+KeRORTevCHPvuT4tOi0mLTfOkxaXFD0n2RftifLE+jy/OF58TnROTE5vj
yYnLic9Jnpu8Irospiy2zFMWtyJ+XXJ18oXkmM6Pdn6o8wP5Mfmx+Z78uLkxc2PneubGLYlZErvE
syQurGsN5DrUX/dmihkIMZ+VEde1mhaC3/j8haVzHq+vqxtyaOULjW2XEH52c/7+sdPemPi3Czij
sHhK0al9KWPaltYUTn776dffcpSs6t27JjnZL2poB9rP0h2SC0wQBQN84aTebFPrw9yrbXWRm8PB
4bgpzCwpEcMNT5V+0Yh6m0WV4f3zafvzY5bEVMcQlIcMdgKsIqNIo9uxNz4pWSTz5KtnN2x4Vrza
fj/w5eJj0N5+rPjlgfX1OLXx3LnGxnPn8O0Fk/kh/iv/lR+aXLBbcgESc5DkHC2GcBjii4RStJJa
Sy0rtXqd1ofWiVTSYYERrmERdn9zZypp5xfP2/9+Xjj4SHvkksh1kdWRDHVxBRkdKWV8R0pJzt3y
ZM4r77//Ss6Tt9y8M6+Nf4p6IWnc0zTzhR49zh4/frZHj5qEBHQ9siIHGugFLLiiEyUX2APSiqgH
q6ueKautdWgzCaWg4Jt0h2lYtJFNpqdfllbDVdIS6YfRmdgIjUJQl8oLebqubuDLjzS2Q3vjIy+3
HX52w4bduzdseJbsx5N+a9ldMBkNRQpS0NDJ3N0hvg6+SmgxuCAS5voSwI3UUmUlcz+HWL0ZHQyr
d9SZV0dFurHiVmA0dtiGRRksNnRMt15sCZTkLgZqcilDoudGV0d/HH0hmg2BIWgIHuIeEsl6yqlK
qtpTmwNz0Bw8xz0nUs17QAg4znCsV9L1jHSQDaHLtMS/13z8tVmHp0z9+F5+kR9GKf4vkVyHd67c
Wm/Fkya+cbhv3z3de6IBSENOdCP/c8PmfXu2Cf+SCoB/lVzghFxfFLMjs/KchMpgs1U6pGGnDLLK
FIvNNMYlPJ0mPJ1JJFFiclkcC683uME/uKHBYSi0SAHt59MdhvPzuXPc1W4RJnjjpWgUcLTezAyh
XPjX2qk3o1T+SX1t7Z7XJdfjOTOmrvWnkk/W3nLweSFrPp5OpMVggm4wyucNN0erjlJnSL2N1Cd5
65IPqfW21yOik8JBMd8kORyeYSlGZS4wHBqaAwOCNwlJZ6Xtz+++pHt192t0KNSOr8Qr16GOoeIQ
c46ZGeTpnRWbdu7cVLGzjvPWyS/cdtu221/dl7X3kQ/9/g8f2ZtVh6/74MyZDw6fOfM9/5J/Gx3z
Ss/ur79519QpaCASVcyBU6bWCPkeAKAFhnz7+sKJCsSKpDKrXmferCGswC3CMg43wmdD7QeL4qLu
CM1K25vvNiojXj3Asu7VM4wacwgtqHvkkYoX6uuzX5n39vt4R9vdeNv2bW/saCuTXG3bphX8KCzO
2wBooeQyaoE9fFbpDfoyHMIMKRSGX64FNvtFoC5ioRw1X52rMiMPM0qDb9fV1dXR/EvVkutbANx+
mo832jOBDYb6okxYBusbZrmMvQ6HzC/bFTuTbrUgxQzD7UbrzVmOK9VRoxN8Jrvu03P0fH2uHriR
qzPPDtzwmVeH95k5xrjr6k/fqpr8uNTt2w4JVkku0OCQL+Vf59uHYHNnwq3A8KsT7uZ/mXDbjYrj
PRRrSghOximshzIeF+LpShFewJbhcvZ7ZSOuZJuVZ7BDZNnYRDS5G0mmIsfuIfvMM0i+uZysoOVs
jbRW3ko2yzXkWbZffk/+VP6FXCC/0As0QmTPInnOUI0E8EA9Tvy+bQ++90Lb4XrJ5Z+JzrZdbHsB
e9v+DKhLz8W/BpuxeJrLM5c+i511zjpfYFKgu96uq5Ncv7V0jDY5mhZDPEz0JUkONcwGUrTsNpdF
e0hd5KFwuwy6TVGkHF2x5USFKRHDvUZy5Pe3BObeBg9uvmikymII+pxpCTkJcxPWJVQnVCe8mfB5
QnuCivIM3xPi7joyrwxRd2CIpgx7a9lLb9Q/OG/trvoHF6zZVV8/pHbhoudJ+SPz//6lGLBPVYkB
i7c9/cSbz7SV0fw906c8cllfaDE4od/V+nLon+tLc6e+7Mt3f+TG12qM+z/RGJq/RyhMwLbPM+xN
KIzyOaV6B9Sb60TG7bDdRhzuYdfM3vq8Q8KLoVgqkUuUErVEKzEVm0ssJdYSW4m9RC92VIdfCNev
nl+5apK3aNMLz1dsfOGFjReQg5+/8Ff+I9LJ5+eOHDn3zQeHv63iH/AW/gM/jLKQE7nQABFD8PF0
By02vOL1vshOr1hnXY1eJ4eidYfpJsM3doki7M3NnY7RpwY8419iKMpLvCyajhDiqtCiqL7+SgSB
B3TGFbvb9khaTZcYAn3f6RqvstcGd50RTp1tdeTr4YeijfjmJnA4unjtTu7ev4a7ro4adXHgoZkZ
uheldvpqXHTFgw+sq7sc57Tt6eK+C2p++zkwqsgoWgw6pPlckkkG3UTKrHXqIVmTFFCGO4TzMCzi
xZaGk8eEe96X49zuFOMpENdcGUyhZFTsyJ5Vz9bXDzywwtk7iuxz6I1vtO2l+XsKpzIGCOa0nyWH
aTEkw7mO/PyOjvT8jivpOZSicuoqdZeHiWgrse5Kfn57pGKVFVf8sG6Cq5NX5ectdv53EX45rs7P
O9NzSBbmbHaUFmWKMvdWe2o9TT3Ng9RB2iDTILPJAx6UgLtp3UzdnamuVHf3kG4x3WJTPClxCcml
Wqmp1FxqcYi/k4yxpEkmYiYWYiU2YifhJIJEkigarSanpgxJuSelJGVJyrqU6pQLKWF5kPfAtYUA
sSTs2kKAWMxDVt2ye2J5+ZRNQxp2/vLHie/eV/j+5GWrpz3ve37LXz4s3EeH7OnWbexY38g4a/fH
y6v2e71vZGbm3jY6J9GWULFs2wvGDGJ/APwT2wZOERtamWIjz4GODillmklRMQXF7rAKC2GEJekd
Mw2BSeistL0vBbyqiEVcIYNEZJKUKWISHS1AxXzF6KLXX296uqyMbePvrG2rLr9l6/Y/4Py16Hox
xve0n6UTDNvkgkG+qCvWabWGDrnqzBZVcZluwQoMd4tBnhUYUc3pl03UHPdbwkQ59S7VgI6EA+0R
JurFurobX5739gfoI3QA72qbvH37Gztw8aXqFwqnXiC7xdNfB0BLaD5IcMmX3OEDEWZiR7AEkkiM
pWxM4E1RKsCIUZDFmg/tcv1bTG+LNRh3dVYt/pNiAfL9fgSehUWuW4qX4PV4B1bEjVSiGnWxCBJB
kyAJpZAU6lEyIRMNJANpmiLy15FkJB3ORkg+ZTyMR7kkl+YohVCIZpKZdDqbIeUr8+AhVEyK6Ty2
SFoBK1A5KaflrFSqhEq0GW8lW+gWtlnazZ6VapW3lM+VduX6znwVea97F01Ck97ld7fSfP9Y8sKl
akAwHkDKpPlgRt/7RrJxgYrCOE0l40RFYdx/qaLw5j+pKAgZjq7VxboVh9g4xcYUEKOQKxJLL42l
D6IkdFm6/3YhAvnaGQ7BISxey9RG4pFsuObT7sJ3sXFajnY/vp8VagtxCV7ISlgZfhxvYZu0Q/gQ
+xAfJh+xaIZVIlET0xSTSk3M7MbhJIRGsEglUnWZ3GZRv/TiZBJHE1m8FC8nKslqghZn8pqzSD/a
T8kSlQc8ggynPpodmDNQhqpDtaEmUXUQvTge59Db2O3S7XKOcoc6VhtnmgoFaBqeRabRWWyWNEu+
X51smm6eY50H89BCvJg8TBezRVKJtEgukR9WFqolarE237TYXCZmMaybYTPahDeSKvoEE3XTxxVf
aqV5u3UX7EI78A7yPH2ePSc9Jz+v7DC/ZH0Vv0xepwdZnfqmtQG/S47Ro2yhMSIikfhBXhPyjq/7
+qtTX39Vx0+f+utPp2i+v5LMEq9L1aTSPwsQDAKgC2k+mNCNvuFMl2SJ6oTKYscowojoGCOTDgg0
XdWQ2Jk0WZFVXVHkbE2miCrwJsMdR1iRzJ0DxNbR/8ZQmVAPUqfOiePASqcGPfSaiaBrh8Q/6uAW
jVItgrq1JO062kcbR++UJ2iF2ny0iM6XH9LW0GXa43Q73Sxv0NZpu9Bz9CW6U35Gq9aiNEIZUzVT
BHEztxphSiFJLFHtbvJYBqIs0p/1lUXFKc0ykgxnw9RRJp8lV+gqziV3svFSrjxeGa/mmnIscywP
oxLLE2iT/DzaIddaPrJ8bmm3pIqpdizKRkYFiRbwe1HNKX6AHziFXuEPnkIpKIXmt33e9jaq4yPw
KBzCH0BrDUvGxxuWzIZW+W6UFazqYBNiBrBZdRvYLLrZAmJntWgmzaybTFq2xaTawcTKyOtW0yG7
1WLWVImAYqM2k72zAxRD7KYuYjcFFlgZUu+ozupXlf6v0Ub2Q2i6kPkFCZgiqcQSooVa7BavJdMy
UrtVu8UyUZ2ozdLKLEssGy0ODTRVMjGzyWqyhSI3tlM7C9VcJpc5whphS4YElIA91MNSlG5qopZg
SjAnW7pbu9s8en/IRJk4jaaxAVo/Uz/zAEuWNcuWpt8APuTDPuKjvg4NzFaHaTdZRlpH2nz6WLgN
3YbHkRyaw8ZL4+Txyp3qndo40zhzrjXXlqMXokI8Q5tpnWnL14uVh60P28rhMXWFaYW53FJuLbc9
rlaYKsxbrVttO0w7zM9bn7fV6h/pn+vt+rQ8yGNWFEjKhiCjIog33rLpkY33jRmbEccHBcztjA8W
bR1ROpbe4t9E7hM9OQGAnKb5oMKTvgglsKZHVuRs5Tk4RJ5jCkFAkaR1Lg4zB/QisLrKWAVr6EhD
esean5Z/WPTjyxYWMQnfhEfKzKTYTGEkUumheEz9SJaSZhLSGmZI60blTpKr3GPKR/m4kOTTfDZF
KTEtMb1kiuxYDSRWAqK4B8istjF4n38x3tc2jebv9p/euJskAhAUCSB9xY5DKKTCSLjRl3Rd4/UD
j91wNKFPY1rfYzcdDTsCHyQcMfefPPS6tEndVWnopBhVcoyynznmb7HzH9Lt5/tA6vmfedv5T8/b
xSYNpdPQwHpbSawBSg6s5u2XEBovycYS6NBAXcdYnJjcG4X+YyUtKRA9UdiC5Nmz77tv9mz+25Yt
/LfAMZK3LP9y0qT8/EmTvlz+6NlJeXmT7p509tnsZdkVzz7/hG9R9o3lw/946dIfR65kx++fPZu3
bt3CL82eff/9s2cjtmUrkmbPvn/6pEmTvlq29OykSffcMynvy+UrzuZNmvT3pXGel57cvic2viQ6
6uLHn/wUJaKgKyuCbdDbF8Y+lkkVfKwic5XVYqwMNituTbLbxWq/zjVHJwe3+Ae3XLU8WPRElyXC
bScYbuWM8sU1fDFaXoOWX9ol5oBP4xFoDxkOBByv4eUg1glTe8c3LNKcgYW8ZDgHhMJhCKui74EJ
Vvhu1qoC9rpKUWRaZZh2ViXMfFXAvlcJ+14l7HuVYd+zNbF0CSNQGDGpwvfLjBKkYDBM++Bj6Ybx
CBwERue1tvrqfW68imUVJauov4pYFe+PjizgmTxzPvqAD5iPGlEjHcMzef+FqJFnLkRHUONCnoka
xYpr3Iudxp9dtcpZLC7pXOV8SggKf2ZUl2rb/CRH3gAmAOTNtDsdzgwgWEdF71Yf2FXN/RNL2vzf
kc3oS5yGSNvfeGnbef8Pgc+hIrlc/M8SUUGoffddufznIqNF7iI5crnRols06MUE65moqGRjY/XH
66rl8u/8O/md3MWnoWHoPE4i6d9dy0mmnWCU4XA6dDdeUzKR+6t3HagWjDixAy3EVt7W9jGP8c/8
DhBeY3yuHCiAyNzTSI7BirrmGl4y3HaCiVc0ite8W73u4+rGjSWCmeNtp7mDH0RPoBb0HLmro6bJ
aiQXJMAInzPJKGGa48IsMYpujrO7xiSK3CBdZAd2sWhdLAny6apFf86BI8ogbLMU6zhksqUO/jo9
nQ8+n24/n56edlUJ80oZ00ggZHFBaCir6axpctkoa+6pnZqchH67qr7ZWeN8vFu3GVMDtc5UsY5a
coEbwuF2nx45HEKVEJuLKgoJ0aQxEVf45WKtvc+hkOfAXmYNeyPkZetmFQ4xJLg9z431nulpPlN7
ZHXkusglkXajNP+PLEvRCGW4vXRUgNMXX6kXnP9WXy8qfp08vvaSYBrt/bZDph089vfZQocjhWpm
RbFTh3VMiOAvwJ7gzmIzPafSMtisq4csWDDGDa6MBRBx1xaC8SgM9fy1K7VgUcpixV2rwfS48T9D
Av9oZ9U//o8beSs8IF0HS3EGvEdioZbEwg5xXtoHp/Aq2IbPQgFeBafxXgAWCmUsFL5goVDJQqGK
hUIBC4VtLBTWslDYzULBuAPeK1ZT/nOwhWBni+EIq4QiKQWOMCscoVvhiJQBRRKFI/hu8WqvZEPg
CJ0HR6RzYhUDgDQGiuiJwDFbC0eYC8ro2fZWdhr2ijblb8Vs6H8Oeg6KmQsO0EJ4gLngAdoCD+BP
IFUcMwccwFnwNs5qP02fDhzLjXBAnKdfGe8/IN5HRsEB2gPmEC/0Zw7YQw/BddIqGE8PwSBxTDOE
V//3oYDwoP8aok/+2XnRP/+d+/3fgrQPhf9P3j+IIIIIIogggggiiCCCCCKIIIIIIogggggiiCCC
CCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCC+Pfxr76nEEQQQQTx3wUFqL36hdeI/f80X0EE
EUQQQQQRRBBBBBFEEEEEEUQQQQQRRBBBBBHEvw+2HFKZBqni7+j9L86X/VkKZW5kc3RyZWFtCmVu
ZG9iagozNzIgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9CQUFBQUEr
RGVqYVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0
Ci9TdGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0Zv
bnRCQm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIuNDIxODhdCi9Gb250
RmlsZTIgMzcxIDAgUj4+CmVuZG9iagozNzMgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2Ny
aXB0b3IgMzcyIDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9TdWJ0eXBlIC9DSURG
b250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3Ry
eSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAw
LjA5NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYgMjc0LjkwMjM0IDM5
MC4xMzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44Mzk4NCAzMTcuODcx
MDkgMzM2LjkxNDA2XSAxOSAyNyA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNl0gMzYgWzY4NC4wODIw
MyA2ODYuMDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1MyA2MzEuODM1OTQgNTc1LjE5NTMxIDc3NC45
MDIzNCA3NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45MjE4OCA2NTUuNzYxNzIgNTU3LjEyODkxIDg2
Mi43OTI5NyAwIDc4Ny4xMDkzOCA2MDMuMDI3MzQgMCA2OTQuODI0MjIgNjM0Ljc2NTYzIDYxMC44
Mzk4NCA3MzEuOTMzNTkgNjg0LjA4MjAzIDk4OC43Njk1M10gNjggWzYxMi43OTI5NyA2MzQuNzY1
NjMgNTQ5LjgwNDY5IDYzNC43NjU2MyA2MTUuMjM0MzggMzUyLjA1MDc4IDYzNC43NjU2MyA2MzMu
Nzg5MDYgMjc3LjgzMjAzIDI3Ny44MzIwMyA1NzkuMTAxNTYgMjc3LjgzMjAzIDk3NC4xMjEwOSA2
MzMuNzg5MDYgNjExLjgxNjQxIDYzNC43NjU2MyA2MzQuNzY1NjMgNDExLjEzMjgxIDUyMC45OTYw
OSAzOTIuMDg5ODQgNjMzLjc4OTA2IDU5MS43OTY4OCA4MTcuODcxMDkgNTkxLjc5Njg4IDU5MS43
OTY4OCA1MjQuOTAyMzRdIDExNSBbODM3Ljg5MDYzXSAxMjEgWzMxNy44NzEwOV0gMTUzIDMyMjkg
ODM3Ljg5MDYzIDUwNDEgWzY4OC45NjQ4NCA2MjkuODgyODEgNjI5Ljg4MjgxXV0KL0RXIDEwMDA+
PgplbmRvYmoKMzc0IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzMzU+PiBz
dHJlYW0KeJxdks9ugzAMxu95ihzXQ0USoB0SQiowJA77o7E+AAXDIo2AQnrg7afYXSvtQKyf8Rd/
iRMUdVkb7XjwYeeuAccHbXoL63y1HfALjNowqXivO3cjXLupXVhQ1GWzrQ6m2gwzS1POg08Y9ers
xp9O/XyBHQvebQ9Wm5E/nYtmx4Lmuiw/MIFxXLAs4z0MLChe2+WtnYAHKNvXPRin3bY/F82j4mtb
gCtkSW66uYd1aTuwrRmBpUIIkfG0qqoqY2D6f/+PpLoM3XdrsTrMeCqEEpknWSKFJ6RDjnRKkI5U
mUuihOiIlBCVSEXid1FKKnRw63Xv/DD6jCJRkIMYdxIvSJJaqxyTKiJbAkNEDkJFSbIVVZSM/w7g
Q6wwGZE8psMdvFyGucy4D15e5ULcvJI7f3F+wPepdFdrwTh8BTgJPwNt4P5QlnnxKv/9AocqpkUK
ZW5kc3RyZWFtCmVuZG9iago1IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9C
YXNlRm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5k
YW50Rm9udHMgWzM3MyAwIFJdCi9Ub1VuaWNvZGUgMzc0IDAgUj4+CmVuZG9iagp4cmVmCjAgMzc1
CjAwMDAwMDAwMDAgNjU1MzUgZiAKMDAwMDAwMDAxNSAwMDAwMCBuIAowMDAwMTE3MzQ0IDAwMDAw
IG4gCjAwMDAwMDAyODcgMDAwMDAgbiAKMDAwMDE2OTYxNCAwMDAwMCBuIAowMDAwMTg0Mjk4IDAw
MDAwIG4gCjAwMDAwMDA2OTIgMDAwMDAgbiAKMDAwMDAwMDMyNCAwMDAwMCBuIAowMDAwMDExODY0
IDAwMDAwIG4gCjAwMDAxMTc2MDcgMDAwMDAgbiAKMDAwMDAxOTQ0MSAwMDAwMCBuIAowMDAwMDE5
NTE4IDAwMDAwIG4gCjAwMDAwMTk1OTcgMDAwMDAgbiAKMDAwMDA0Nzk3NCAwMDAwMCBuIAowMDAw
MDczMDc3IDAwMDAwIG4gCjAwMDAwOTkwMTQgMDAwMDAgbiAKMDAwMDExNzkyMSAwMDAwMCBuIAow
MDAwMTEzNTA5IDAwMDAwIG4gCjAwMDAxMTgxNjMgMDAwMDAgbiAKMDAwMDE1NjgwMCAwMDAwMCBu
IAowMDAwMTU0MzQyIDAwMDAwIG4gCjAwMDAxMTgzMDkgMDAwMDAgbiAKMDAwMDExODIzMiAwMDAw
MCBuIAowMDAwMTE4NDUxIDAwMDAwIG4gCjAwMDAxMTgzNzQgMDAwMDAgbiAKMDAwMDExODYwMSAw
MDAwMCBuIAowMDAwMTE4NTIzIDAwMDAwIG4gCjAwMDAxMTk2MjMgMDAwMDAgbiAKMDAwMDExODg5
MyAwMDAwMCBuIAowMDAwMTE4NjY1IDAwMDAwIG4gCjAwMDAxMTg3MzcgMDAwMDAgbiAKMDAwMDEx
ODgxNSAwMDAwMCBuIAowMDAwMTE5NTE0IDAwMDAwIG4gCjAwMDAxMTg5NzQgMDAwMDAgbiAKMDAw
MDExOTA0NiAwMDAwMCBuIAowMDAwMTE5MTI0IDAwMDAwIG4gCjAwMDAxMTkyMDIgMDAwMDAgbiAK
MDAwMDExOTI4MCAwMDAwMCBuIAowMDAwMTE5MzU4IDAwMDAwIG4gCjAwMDAxMTk0MzYgMDAwMDAg
biAKMDAwMDExOTgxMyAwMDAwMCBuIAowMDAwMTE5NzM1IDAwMDAwIG4gCjAwMDAxMTk4NzcgMDAw
MDAgbiAKMDAwMDEyMDA1NCAwMDAwMCBuIAowMDAwMTE5OTc2IDAwMDAwIG4gCjAwMDAxMzAyNDYg
MDAwMDAgbiAKMDAwMDEyMDkxMyAwMDAwMCBuIAowMDAwMTIwMjExIDAwMDAwIG4gCjAwMDAxMjAx
MzMgMDAwMDAgbiAKMDAwMDEyMDQ3MSAwMDAwMCBuIAowMDAwMTIwMzkzIDAwMDAwIG4gCjAwMDAx
MjA3MzEgMDAwMDAgbiAKMDAwMDEyMDY1MyAwMDAwMCBuIAowMDAwMTIxMjQ2IDAwMDAwIG4gCjAw
MDAxMjEwNzIgMDAwMDAgbiAKMDAwMDEyMDk5NCAwMDAwMCBuIAowMDAwMTIyMDI1IDAwMDAwIG4g
CjAwMDAxMjEzODkgMDAwMDAgbiAKMDAwMDEyMTMxMSAwMDAwMCBuIAowMDAwMTIxNjI3IDAwMDAw
IG4gCjAwMDAxMjE1NDkgMDAwMDAgbiAKMDAwMDEyMTg2NSAwMDAwMCBuIAowMDAwMTIxNzg3IDAw
MDAwIG4gCjAwMDAxMjI4MjAgMDAwMDAgbiAKMDAwMDEyMjE4NCAwMDAwMCBuIAowMDAwMTIyMTA2
IDAwMDAwIG4gCjAwMDAxMjI0MjIgMDAwMDAgbiAKMDAwMDEyMjM0NCAwMDAwMCBuIAowMDAwMTIy
NjYwIDAwMDAwIG4gCjAwMDAxMjI1ODIgMDAwMDAgbiAKMDAwMDEyMzYxNSAwMDAwMCBuIAowMDAw
MTIyOTc5IDAwMDAwIG4gCjAwMDAxMjI5MDEgMDAwMDAgbiAKMDAwMDEyMzIxNyAwMDAwMCBuIAow
MDAwMTIzMTM5IDAwMDAwIG4gCjAwMDAxMjM0NTUgMDAwMDAgbiAKMDAwMDEyMzM3NyAwMDAwMCBu
IAowMDAwMTI0NDEwIDAwMDAwIG4gCjAwMDAxMjM3NzQgMDAwMDAgbiAKMDAwMDEyMzY5NiAwMDAw
MCBuIAowMDAwMTI0MDEyIDAwMDAwIG4gCjAwMDAxMjM5MzQgMDAwMDAgbiAKMDAwMDEyNDI1MCAw
MDAwMCBuIAowMDAwMTI0MTcyIDAwMDAwIG4gCjAwMDAxMjQ3NDMgMDAwMDAgbiAKMDAwMDEyNDU2
OSAwMDAwMCBuIAowMDAwMTI0NDkxIDAwMDAwIG4gCjAwMDAxMjU1MjIgMDAwMDAgbiAKMDAwMDEy
NDg4NiAwMDAwMCBuIAowMDAwMTI0ODA4IDAwMDAwIG4gCjAwMDAxMjUxMjQgMDAwMDAgbiAKMDAw
MDEyNTA0NiAwMDAwMCBuIAowMDAwMTI1MzYyIDAwMDAwIG4gCjAwMDAxMjUyODQgMDAwMDAgbiAK
MDAwMDEyNjMxOSAwMDAwMCBuIAowMDAwMTI1NjgxIDAwMDAwIG4gCjAwMDAxMjU2MDMgMDAwMDAg
biAKMDAwMDEyNTkxOSAwMDAwMCBuIAowMDAwMTI1ODQxIDAwMDAwIG4gCjAwMDAxMjYxNTggMDAw
MDAgbiAKMDAwMDEyNjA3OSAwMDAwMCBuIAowMDAwMTI3MTI5IDAwMDAwIG4gCjAwMDAxMjY0ODAg
MDAwMDAgbiAKMDAwMDEyNjQwMCAwMDAwMCBuIAowMDAwMTI2NzIzIDAwMDAwIG4gCjAwMDAxMjY2
NDMgMDAwMDAgbiAKMDAwMDEyNjk2NiAwMDAwMCBuIAowMDAwMTI2ODg2IDAwMDAwIG4gCjAwMDAx
Mjc0NzEgMDAwMDAgbiAKMDAwMDEyNzI5NCAwMDAwMCBuIAowMDAwMTI3MjE0IDAwMDAwIG4gCjAw
MDAxMjg1MzMgMDAwMDAgbiAKMDAwMDEyNzYxOCAwMDAwMCBuIAowMDAwMTI3NTM4IDAwMDAwIG4g
CjAwMDAxMjc4NjEgMDAwMDAgbiAKMDAwMDEyNzc4MSAwMDAwMCBuIAowMDAwMTI4MzQ0IDAwMDAw
IG4gCjAwMDAxMjgwMjQgMDAwMDAgbiAKMDAwMDEyODEwNCAwMDAwMCBuIAowMDAwMTI4MTg0IDAw
MDAwIG4gCjAwMDAxMjgyNjQgMDAwMDAgbiAKMDAwMDEyOTM0NyAwMDAwMCBuIAowMDAwMTI4Njk4
IDAwMDAwIG4gCjAwMDAxMjg2MTggMDAwMDAgbiAKMDAwMDEyODk0MSAwMDAwMCBuIAowMDAwMTI4
ODYxIDAwMDAwIG4gCjAwMDAxMjkxODQgMDAwMDAgbiAKMDAwMDEyOTEwNCAwMDAwMCBuIAowMDAw
MTMwMTYxIDAwMDAwIG4gCjAwMDAxMjk1MTIgMDAwMDAgbiAKMDAwMDEyOTQzMiAwMDAwMCBuIAow
MDAwMTI5NzU1IDAwMDAwIG4gCjAwMDAxMjk2NzUgMDAwMDAgbiAKMDAwMDEyOTk5OCAwMDAwMCBu
IAowMDAwMTI5OTE4IDAwMDAwIG4gCjAwMDAxMzA1MDMgMDAwMDAgbiAKMDAwMDEzMDQyNCAwMDAw
MCBuIAowMDAwMTMwNjYzIDAwMDAwIG4gCjAwMDAxMzA1ODQgMDAwMDAgbiAKMDAwMDEzMDgwOCAw
MDAwMCBuIAowMDAwMTMwNzI5IDAwMDAwIG4gCjAwMDAxMzA4ODIgMDAwMDAgbiAKMDAwMDEzMDk2
MCAwMDAwMCBuIAowMDAwMTMxMTE3IDAwMDAwIG4gCjAwMDAxMzEwMzggMDAwMDAgbiAKMDAwMDEz
MTE5MSAwMDAwMCBuIAowMDAwMTMxMjY5IDAwMDAwIG4gCjAwMDAxMzE0MjggMDAwMDAgbiAKMDAw
MDEzMTM0OCAwMDAwMCBuIAowMDAwMTMxNTAyIDAwMDAwIG4gCjAwMDAxMzE1ODEgMDAwMDAgbiAK
MDAwMDEzMTc0MCAwMDAwMCBuIAowMDAwMTMxNjYwIDAwMDAwIG4gCjAwMDAxMzE4MTQgMDAwMDAg
biAKMDAwMDEzMTg5MyAwMDAwMCBuIAowMDAwMTMyMDUyIDAwMDAwIG4gCjAwMDAxMzE5NzIgMDAw
MDAgbiAKMDAwMDEzMjEyNiAwMDAwMCBuIAowMDAwMTMyMjA1IDAwMDAwIG4gCjAwMDAxMzM1NjQg
MDAwMDAgbiAKMDAwMDEzMjUxOCAwMDAwMCBuIAowMDAwMTMyMjg0IDAwMDAwIG4gCjAwMDAxMzIz
NTggMDAwMDAgbiAKMDAwMDEzMjQzOCAwMDAwMCBuIAowMDAwMTMyODM4IDAwMDAwIG4gCjAwMDAx
MzI2MDQgMDAwMDAgbiAKMDAwMDEzMjY3OCAwMDAwMCBuIAowMDAwMTMyNzU4IDAwMDAwIG4gCjAw
MDAxMzMxNTggMDAwMDAgbiAKMDAwMDEzMjkyNCAwMDAwMCBuIAowMDAwMTMyOTk4IDAwMDAwIG4g
CjAwMDAxMzMwNzggMDAwMDAgbiAKMDAwMDEzMzQ3OCAwMDAwMCBuIAowMDAwMTMzMjQ0IDAwMDAw
IG4gCjAwMDAxMzMzMTggMDAwMDAgbiAKMDAwMDEzMzM5OCAwMDAwMCBuIAowMDAwMTMzNzc1IDAw
MDAwIG4gCjAwMDAxMzM2OTUgMDAwMDAgbiAKMDAwMDEzNTEzNiAwMDAwMCBuIAowMDAwMTM0MDkw
IDAwMDAwIG4gCjAwMDAxMzM4NTYgMDAwMDAgbiAKMDAwMDEzMzkzMCAwMDAwMCBuIAowMDAwMTM0
MDEwIDAwMDAwIG4gCjAwMDAxMzQ0MTAgMDAwMDAgbiAKMDAwMDEzNDE3NiAwMDAwMCBuIAowMDAw
MTM0MjUwIDAwMDAwIG4gCjAwMDAxMzQzMzAgMDAwMDAgbiAKMDAwMDEzNDczMCAwMDAwMCBuIAow
MDAwMTM0NDk2IDAwMDAwIG4gCjAwMDAxMzQ1NzAgMDAwMDAgbiAKMDAwMDEzNDY1MCAwMDAwMCBu
IAowMDAwMTM1MDUwIDAwMDAwIG4gCjAwMDAxMzQ4MTYgMDAwMDAgbiAKMDAwMDEzNDg5MCAwMDAw
MCBuIAowMDAwMTM0OTcwIDAwMDAwIG4gCjAwMDAxMzUzNDcgMDAwMDAgbiAKMDAwMDEzNTI2NyAw
MDAwMCBuIAowMDAwMTM1NTA4IDAwMDAwIG4gCjAwMDAxMzU0MjggMDAwMDAgbiAKMDAwMDEzNTg5
NCAwMDAwMCBuIAowMDAwMTM1NTc0IDAwMDAwIG4gCjAwMDAxMzU4MTEgMDAwMDAgbiAKMDAwMDEz
NTY1MSAwMDAwMCBuIAowMDAwMTM1NzMxIDAwMDAwIG4gCjAwMDAxMzYyOTUgMDAwMDAgbiAKMDAw
MDEzNTk3NSAwMDAwMCBuIAowMDAwMTM2MjEyIDAwMDAwIG4gCjAwMDAxMzYwNTIgMDAwMDAgbiAK
MDAwMDEzNjEzMiAwMDAwMCBuIAowMDAwMTM2Njk2IDAwMDAwIG4gCjAwMDAxMzYzNzYgMDAwMDAg
biAKMDAwMDEzNjYxMyAwMDAwMCBuIAowMDAwMTM2NDUzIDAwMDAwIG4gCjAwMDAxMzY1MzMgMDAw
MDAgbiAKMDAwMDEzNjg1NyAwMDAwMCBuIAowMDAwMTM2Nzc3IDAwMDAwIG4gCjAwMDAxMzcwMDQg
MDAwMDAgbiAKMDAwMDEzNjkyMyAwMDAwMCBuIAowMDAwMTM3MTY3IDAwMDAwIG4gCjAwMDAxMzcw
ODYgMDAwMDAgbiAKMDAwMDE1Mzc1MCAwMDAwMCBuIAowMDAwMTM5NjM2IDAwMDAwIG4gCjAwMDAx
MzczMTQgMDAwMDAgbiAKMDAwMDEzNzIzMyAwMDAwMCBuIAowMDAwMTM3NTgxIDAwMDAwIG4gCjAw
MDAxMzc1MDAgMDAwMDAgbiAKMDAwMDEzNzg0OCAwMDAwMCBuIAowMDAwMTM3NzY3IDAwMDAwIG4g
CjAwMDAxMzgxMTUgMDAwMDAgbiAKMDAwMDEzODAzNCAwMDAwMCBuIAowMDAwMTM4MzgyIDAwMDAw
IG4gCjAwMDAxMzgzMDEgMDAwMDAgbiAKMDAwMDEzODY0OSAwMDAwMCBuIAowMDAwMTM4NTY4IDAw
MDAwIG4gCjAwMDAxMzg5MTYgMDAwMDAgbiAKMDAwMDEzODgzNSAwMDAwMCBuIAowMDAwMTM5MTgz
IDAwMDAwIG4gCjAwMDAxMzkxMDIgMDAwMDAgbiAKMDAwMDEzOTQ1MCAwMDAwMCBuIAowMDAwMTM5
MzY5IDAwMDAwIG4gCjAwMDAxNDE5NjYgMDAwMDAgbiAKMDAwMDEzOTg1MSAwMDAwMCBuIAowMDAw
MTM5NzcwIDAwMDAwIG4gCjAwMDAxNDAwOTUgMDAwMDAgbiAKMDAwMDE0MDAxNCAwMDAwMCBuIAow
MDAwMTQwMzM5IDAwMDAwIG4gCjAwMDAxNDAyNTggMDAwMDAgbiAKMDAwMDE0MDU4MyAwMDAwMCBu
IAowMDAwMTQwNTAyIDAwMDAwIG4gCjAwMDAxNDA4MjcgMDAwMDAgbiAKMDAwMDE0MDc0NiAwMDAw
MCBuIAowMDAwMTQxMDcxIDAwMDAwIG4gCjAwMDAxNDA5OTAgMDAwMDAgbiAKMDAwMDE0MTMxNSAw
MDAwMCBuIAowMDAwMTQxMjM0IDAwMDAwIG4gCjAwMDAxNDE1NTkgMDAwMDAgbiAKMDAwMDE0MTQ3
OCAwMDAwMCBuIAowMDAwMTQxODAzIDAwMDAwIG4gCjAwMDAxNDE3MjIgMDAwMDAgbiAKMDAwMDE0
NDI5NiAwMDAwMCBuIAowMDAwMTQyMTgxIDAwMDAwIG4gCjAwMDAxNDIxMDAgMDAwMDAgbiAKMDAw
MDE0MjQyNSAwMDAwMCBuIAowMDAwMTQyMzQ0IDAwMDAwIG4gCjAwMDAxNDI2NjkgMDAwMDAgbiAK
MDAwMDE0MjU4OCAwMDAwMCBuIAowMDAwMTQyOTEzIDAwMDAwIG4gCjAwMDAxNDI4MzIgMDAwMDAg
biAKMDAwMDE0MzE1NyAwMDAwMCBuIAowMDAwMTQzMDc2IDAwMDAwIG4gCjAwMDAxNDM0MDEgMDAw
MDAgbiAKMDAwMDE0MzMyMCAwMDAwMCBuIAowMDAwMTQzNjQ1IDAwMDAwIG4gCjAwMDAxNDM1NjQg
MDAwMDAgbiAKMDAwMDE0Mzg4OSAwMDAwMCBuIAowMDAwMTQzODA4IDAwMDAwIG4gCjAwMDAxNDQx
MzMgMDAwMDAgbiAKMDAwMDE0NDA1MiAwMDAwMCBuIAowMDAwMTQ2NjI2IDAwMDAwIG4gCjAwMDAx
NDQ1MTEgMDAwMDAgbiAKMDAwMDE0NDQzMCAwMDAwMCBuIAowMDAwMTQ0NzU1IDAwMDAwIG4gCjAw
MDAxNDQ2NzQgMDAwMDAgbiAKMDAwMDE0NDk5OSAwMDAwMCBuIAowMDAwMTQ0OTE4IDAwMDAwIG4g
CjAwMDAxNDUyNDMgMDAwMDAgbiAKMDAwMDE0NTE2MiAwMDAwMCBuIAowMDAwMTQ1NDg3IDAwMDAw
IG4gCjAwMDAxNDU0MDYgMDAwMDAgbiAKMDAwMDE0NTczMSAwMDAwMCBuIAowMDAwMTQ1NjUwIDAw
MDAwIG4gCjAwMDAxNDU5NzUgMDAwMDAgbiAKMDAwMDE0NTg5NCAwMDAwMCBuIAowMDAwMTQ2MjE5
IDAwMDAwIG4gCjAwMDAxNDYxMzggMDAwMDAgbiAKMDAwMDE0NjQ2MyAwMDAwMCBuIAowMDAwMTQ2
MzgyIDAwMDAwIG4gCjAwMDAxNDg5NTYgMDAwMDAgbiAKMDAwMDE0Njg0MSAwMDAwMCBuIAowMDAw
MTQ2NzYwIDAwMDAwIG4gCjAwMDAxNDcwODUgMDAwMDAgbiAKMDAwMDE0NzAwNCAwMDAwMCBuIAow
MDAwMTQ3MzI5IDAwMDAwIG4gCjAwMDAxNDcyNDggMDAwMDAgbiAKMDAwMDE0NzU3MyAwMDAwMCBu
IAowMDAwMTQ3NDkyIDAwMDAwIG4gCjAwMDAxNDc4MTcgMDAwMDAgbiAKMDAwMDE0NzczNiAwMDAw
MCBuIAowMDAwMTQ4MDYxIDAwMDAwIG4gCjAwMDAxNDc5ODAgMDAwMDAgbiAKMDAwMDE0ODMwNSAw
MDAwMCBuIAowMDAwMTQ4MjI0IDAwMDAwIG4gCjAwMDAxNDg1NDkgMDAwMDAgbiAKMDAwMDE0ODQ2
OCAwMDAwMCBuIAowMDAwMTQ4NzkzIDAwMDAwIG4gCjAwMDAxNDg3MTIgMDAwMDAgbiAKMDAwMDE1
MTI4NiAwMDAwMCBuIAowMDAwMTQ5MTcxIDAwMDAwIG4gCjAwMDAxNDkwOTAgMDAwMDAgbiAKMDAw
MDE0OTQxNSAwMDAwMCBuIAowMDAwMTQ5MzM0IDAwMDAwIG4gCjAwMDAxNDk2NTkgMDAwMDAgbiAK
MDAwMDE0OTU3OCAwMDAwMCBuIAowMDAwMTQ5OTAzIDAwMDAwIG4gCjAwMDAxNDk4MjIgMDAwMDAg
biAKMDAwMDE1MDE0NyAwMDAwMCBuIAowMDAwMTUwMDY2IDAwMDAwIG4gCjAwMDAxNTAzOTEgMDAw
MDAgbiAKMDAwMDE1MDMxMCAwMDAwMCBuIAowMDAwMTUwNjM1IDAwMDAwIG4gCjAwMDAxNTA1NTQg
MDAwMDAgbiAKMDAwMDE1MDg3OSAwMDAwMCBuIAowMDAwMTUwNzk4IDAwMDAwIG4gCjAwMDAxNTEx
MjMgMDAwMDAgbiAKMDAwMDE1MTA0MiAwMDAwMCBuIAowMDAwMTUzNjE2IDAwMDAwIG4gCjAwMDAx
NTE1MDEgMDAwMDAgbiAKMDAwMDE1MTQyMCAwMDAwMCBuIAowMDAwMTUxNzQ1IDAwMDAwIG4gCjAw
MDAxNTE2NjQgMDAwMDAgbiAKMDAwMDE1MTk4OSAwMDAwMCBuIAowMDAwMTUxOTA4IDAwMDAwIG4g
CjAwMDAxNTIyMzMgMDAwMDAgbiAKMDAwMDE1MjE1MiAwMDAwMCBuIAowMDAwMTUyNDc3IDAwMDAw
IG4gCjAwMDAxNTIzOTYgMDAwMDAgbiAKMDAwMDE1MjcyMSAwMDAwMCBuIAowMDAwMTUyNjQwIDAw
MDAwIG4gCjAwMDAxNTI5NjUgMDAwMDAgbiAKMDAwMDE1Mjg4NCAwMDAwMCBuIAowMDAwMTUzMjA5
IDAwMDAwIG4gCjAwMDAxNTMxMjggMDAwMDAgbiAKMDAwMDE1MzQ1MyAwMDAwMCBuIAowMDAwMTUz
MzcyIDAwMDAwIG4gCjAwMDAxNTM5NjUgMDAwMDAgbiAKMDAwMDE1Mzg4NCAwMDAwMCBuIAowMDAw
MTU0MTI5IDAwMDAwIG4gCjAwMDAxNTQwNDggMDAwMDAgbiAKMDAwMDE1NDI3NiAwMDAwMCBuIAow
MDAwMTU0MTk1IDAwMDAwIG4gCjAwMDAxNTQ3MzEgMDAwMDAgbiAKMDAwMDE1NTIwOSAwMDAwMCBu
IAowMDAwMTU1Njg0IDAwMDAwIG4gCjAwMDAxNTYzNDMgMDAwMDAgbiAKMDAwMDE1NjQyMCAwMDAw
MCBuIAowMDAwMTU2NzYzIDAwMDAwIG4gCjAwMDAxNTY5MDkgMDAwMDAgbiAKMDAwMDE1NzEwNiAw
MDAwMCBuIAowMDAwMTY4MDkxIDAwMDAwIG4gCjAwMDAxNjgzNDMgMDAwMDAgbiAKMDAwMDE2OTIw
MCAwMDAwMCBuIAowMDAwMTY5NzYzIDAwMDAwIG4gCjAwMDAxODI2OTAgMDAwMDAgbiAKMDAwMDE4
MjkzNiAwMDAwMCBuIAowMDAwMTgzODkxIDAwMDAwIG4gCnRyYWlsZXIKPDwvU2l6ZSAzNzUKL1Jv
b3QgMzY2IDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJlZgoxODQ0NDIKJSVFT0YK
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
