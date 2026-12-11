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
  lv2:minorVersion 2 ; lv2:microVersion 22 ;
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
    <div class="r3k-row r3k-r1"><div class="r3k-c"><span>PITCH</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i mod-role="input-control-value" mod-port-symbol="pitch"></i></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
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
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 24px 10px;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin-top:16px;align-items:flex-end}
.mod-pedal.r3k{{{cns}}} .r3k-c{width:72px;display:flex;flex-direction:column;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-c span{font-size:9px;font-weight:700;letter-spacing:1px;color:#d8be8a;margin-bottom:2px;white-space:nowrap}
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
.mod-pedal.r3k{{{cns}}} .r3k-sw span{color:rgba(160,170,184,.35);text-shadow:none}
.mod-pedal.r3k{{{cns}}} .r3k-sw.is-on .t-on.st,.mod-pedal.r3k{{{cns}}} .r3k-sw.is-off .t-off.gl{color:#f3cf82;text-shadow:0 0 6px rgba(243,207,130,.7)}
.mod-pedal.r3k{{{cns}}} .r3k-sw.is-off .t-off.st,.mod-pedal.r3k{{{cns}}} .r3k-sw.is-on .t-on.gl{color:#8ad4f5;text-shadow:0 0 6px rgba(138,212,245,.7)}
.mod-pedal.r3k{{{cns}}} .r3k-f span{margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-led{width:10px;height:10px;border-radius:50%;margin-bottom:4px;background:#26282e;border:1px solid rgba(200,204,212,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-led.l-dn.on{background:#56c8ff;border-color:#a8e4ff;box-shadow:0 0 8px #56c8ff}
.mod-pedal.r3k{{{cns}}} .r3k-led.l-up.on{background:#f5c352;border-color:#ffe39a;box-shadow:0 0 8px #f5c352}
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
    [togStep, togGlide].forEach(function (t) {
      if (!t || !t.parentNode) return;
      setClass(t.parentNode, 'is-on', t.classList.contains('on'));
      setClass(t.parentNode, 'is-off', !t.classList.contains('on'));
    });
    ['glide_up', 'glide_down'].forEach(function (s) {
      var a = !!st[s];
      setClass(root.querySelector('[r-mom="' + s + '"]'), 'on', a);
      setClass(root.querySelector('[r-led="' + s + '"]'), 'on', a);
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAHcCAMAAACQ6oOgAAADAFBMVEXd2NnPyMTbv4rBwMTMto20
tLbArIaqq6ytpZiwm3GhoqWen6GYmZqWkouWinOHh4x/fXt+dmZwcndqam1rZFZhY2piXFBZXGFU
V11VUUlcUDdZTjVPUVhMTlRQSkBHSlBGQz85TVk+P0FAPTk6PUU6PUQ6PUIvPUc+PDpCOzBBOi1D
Oyo9Ozg6NjE3NjY2NDA2My81NDE1Mi8xNDk1MS0yMC0yLyoxLiguLzEvLSstLCsuKycrKikrKSYo
Ki8nKCwmJyomJickJiwkJiskJSskJSkhKzIjJSsjJSojJSkhJSojJCojIyokJCUiJCoiJCkiJCgi
IykiIyYhJCkhIykhIyghIychIighIiYgIyggIiggIicgIiYeIighIScgISchISYgISYhISQfIScf
ISYfISUgICEfICYfICUfICQfHyMeISYeICYeICUeICQeHyUeHyQeHiQeHyMdICQdHyUdHyQdHyMd
HiQdHiMdHiEZICUcHiQcHiMcHiIcHiEbHiIdHSIcHSMcHSIcHCIbHSIbHCIdHR4bHSEbHSAbHCEb
HCAaHCEaHCAZHCAaHB8bGyAaGyEaGyAaGx8ZGyAZGx8ZGx4aGh8ZGiAZGh8aGhoZGh4ZGRwWHCIY
Gh8YGh4YGh0UGh8YGR4YGR0YGRwXGR4XGR0XGRwUGR4YGBwXGB0XGBwXGBsWGBwWGBsTGB0XFxwW
FxwWFxsWFxkVFxwVFxsVFxoTFxwWFhoVFhsVFhoVFhkUFhoUFhkUFhgRFhoVFRkUFRoUFRkTFRkU
FRgTFRgUFBgTFBkTFBgUFBQTFBcTFBYTExYSFBcSExcSExYSExURExYSEhYREhUREhQQEhURERQQ
ERUQERQQERIPERQQEBMPEBQPEBMPDxMPEBEOEBMODxMODxINDxIODxENDg8MDhAMDRAMDQ8LDQ8M
DA0LDA8LDA0LCw4KCw4LCwwKCgsJCg0JCgsJCQwICQwJCQoICAsICAgHCAkHBwkHBwgHBwcGBwgG
BggGBgYFBgcDAwMXxoV1AAChIklEQVR42u39DVyUV57vixJU/KCEggKEpHlx0NBtOkYjaogaVDSt
PTlKsKFxIDMMWkqZOyV1nVNQzq3K7NSptrqkJpnCSm6lpkM29MaJJZ5YHLyxkJ6EYJrUqEQxGU1O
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
/yVL4JcF2GQqAAAAAElFTkSuQmCC
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACsAAABACAMAAAC0sH5rAAADAFBMVEW2tragoKCPj49raWpkYV5g
WlJaU0VSUlNSTkZLTFNOSD5MRjpHSE1GRURGQj5AQUVDPjZAPj1AOzM7PEE6Ojw8ODI3ODw3NTI0
NjwzNDgyMzcyMjIvMTYwLy8uLzUtLjItLS8qLDApKi0nKS4pKCknKC0mKC0mJywlJy0lJywmJyol
JiwkJiwkJiskJSsjJSsjJCslJiomJSQkJiokJSkmJCEjJSojJSkjJCkjJCgjJCcjIyYiJSoiJCsi
JCoiJCkiJCgiIykiIygiIyciIyYhIyohIykhIyghIyccJCokIiEhIighIichIiYhIiUhISUjIBsg
IikgIiggIicgIScgIiYgISYgISUgISQgISMgICQgICMfIikfISgfIScfISYfISUfICYfICUfICQf
ICMfICIfHyIfHyEeIigeICYeICUeICQeHyUeHyQeHyMeHyIeHyEdICYdHyUdHyQdHyMZICYdHiQd
HiMeHiIdHiIdHiEdHSEfHhwdHSAdHR8cHiQcHiMcHiIcHSMcHSIcHSAcHR8bHiQbHSMbHSIbHSEc
HCEcHB8dHBwbHCIbHCEbHCAbHB8bHB4bGxwaHSUaHCIaHCEaHCAaGyAaGx4aGx0XHSIZGyIZGyAZ
Gx8WGyEaGh4ZGiAZGh4aGh0ZGh0aGhwZGhwYGiAYGh4VGh8YGR0ZGRwYGRwXGSAXGR4XGR0XGRwX
GBwYGRsYGBsYGBkXGBsWGR8WGB4WGBwWGBsUGB0XFxsXFxoWFxsVFxwVFxoVFhsWFhkXFhYVFhgV
FRgVFRcVFRUUFhoTFxwTFRsTFRkSFRwUFRgTFBYSFBcRFBoTExUSExYSEhYREhYSEhMRERIQEhcP
ERQQEBIPEBIODxIPDhENDhENDhANDg8NDQ8MDhEMDRAMDQ8LDRAMDA8LDBALDA8MDA0LCw0LCwwK
DA8KCw8KCw4JCw4KCwwJCg4KCgwJCgwKCgoJCQsJCQoICg4ICQ0HCQ0ICQsICAkHCAoHBwcGBwoG
BgUFBgsFBQUDAwP0NXZpAAAJeUlEQVR42n2Vf1QTVxbHwyb8pgXBAEVAIAVBElJOYwTcJvLDjJwo
0kxEVnczJrB0HTKwdpBRKjgSLbFIMFsCWLBS2EahQFW6iVvMim5FEVEKFETZNmiDLliwKD+aKt03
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
3wAAAABJRU5ErkJggg==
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
MTk0ODI5KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTExOTQ4MjkrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAy
NDAKL0hlaWdodCAzNTcKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAxMTY4
Mz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABgQEBQQEBgUFBQYGBgcJDgkJCAgJ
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
Qj7Xbwz22LrzIdMxKO0SeTsT2ZpBq/YuaO+KN8bSdsQx+PXMzzDUWBzGN6+MPP5pn/W1W9pyTQTh
5CeWYNgH424/SLbpIBWy6gmPEgY02LWZmZFU5GRjMUy8gs9Z0lHsA5mL++mYUqHN3eWCp3uYjOIr
oTBjgADCedVqICfBaID8prHzrmc8Dx6/S66rvLrnEzl/q3I18tSuajOkAuM68cbDthu024LOxBnp
B+4vhCaj3F11uMqxxDiLaS+sTn6RzNFc4EckJLcJ8uiUMxRjMa/7Kplo/G3RM9awMpGyTj+N/0Cu
3NOXsf3M5PWJXit5ACjc9dB/cl74ym8jEEaef4mVp/NKGp2Ziyu/yA4eZbkWX/aRCsgbX+gkrpl8
uO6Y4OpKeR5Bm1oF8wgqIHVnBQUiOc0XGp9XXfMONyWKE+nlp/eA4w2GiexUpn9ElsvCD5LV989k
PgXuEsclbEx16f2eapixiZEL8wNG8JkwfmqR0WsmTqedNWvYekPgmuFBctEQNTB/eBlkdZu9KTbc
BA8RRxNSwwTtpKAubuWQT/AloIyn4HbSuIti573IFaN30p0n97QfKD3VVOj/t3eb34Eih+LrtZ7V
QjpQdOs5Gbb8dNx5v7XV/Ttw27q89BSsYtW0Q6vOm7KBIRFhNnClL8uzaJu0+Cr2/7Zs4KfS4qdo
gAMGpFj/fQH+OgFOc94tsnfMBcYGgZfFiaTZxxjH1SEO3qzCi9bq/ZnO95FNBxNcWGH3ktAHnmNu
bjU6PImNjomc/28P2p4Rf4ZK7tuCHwoGOK0Lvkpc7uK87VrN23y4z5uC+ZwpyS8U7j8NgMVJ5c87
85fpvj7P73RjxcWmuq+4loq8hGwTA6gUyqOapqR+TlNU7WboqHOmqvJeRdWGlQq0A/hXVzSWoEpy
NwmxJstGXJMew8S3mVVyqstDqtPkHZbHFZ15R/od8mBeaB7VS1QD72FvicvwvlDEabJYvrl806u8
/wfYxmdwCmVuZHN0cmVhbQplbmRvYmoKMTAgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEog
MAovTFcgMQovTUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMSAwIG9iago8PC9D
QSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAyLjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+
PgplbmRvYmoKMTIgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRo
IDQ4MAovSGVpZ2h0IDI2NwovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNv
bXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDI4
MTg0Pj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAHBQUGBQQHBgYGCAcHCAsSCwsK
CgsWDxANEhoWGxoZFhkYHCAoIhweJh4YGSMwJCYqKy0uLRsiMjUxLDUoLC0s/9sAQwEHCAgLCQsV
CwsVLB0ZHSwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCws
/8AAEQgBCwHgAwEiAAIRAQMRAf/EABwAAAAHAQEAAAAAAAAAAAAAAAABAgMEBQYHCP/EAFcQAAEC
BAQCBAkIBgUICQUBAAECAwAEBREGEiExE0EUIjJRBxUWIzNCYXGRCCQ0UoGhsdEXJUNEwfBiY3OC
4SY1NlODkpSyGFRWZHJ0k6LxRUZVwtKE/8QAGQEBAQEBAQEAAAAAAAAAAAAAAAECAwQF/8QAMREA
AgIBAgUCBgIBBAMAAAAAAAECEQMSIRMUMUFRBGEjMjNScZEioYE0QkNi0eHw/9oADAMBAAIRAxEA
PwDzylJUQI2mDfB7U8WPkSyQhlIut1eiUjvJjLUuX6TPsNfXWEx7FwpQ5egYck5VttOiErUQN1Eb
mNGGc5kvk9U8spMzV3Su37NrT74kq+TzRyNKxMA/2Yjq6nb31guJ7Ypizkp+TrS73Fbf+1ofnCD8
nWQv1a47/wCiPzjrvEg+Ie+A1HHz8nSTO1dcH+xH5wlXyc5c7V9Y97A/OOx8T2wA4b6XgXUcaPyc
2r2FePvLH+MJ/wCjkjlXx9rH+MdoKzbeAFnvgVM4or5ORt/pAjT+oP5wj/o5uf8A55v7WDHb8+ms
ALMCnD1/JzeyEprjV/7ExEV8naoAm1aYI/sVR3vN7YGY33gSzgR+TrUuVYlv/RXAPydqrf8AzvKH
/Zrjv2fSBmgWzz8Pk8VY7VSV+1pf5QR+TxWgLCpyZ9uRf5R6DzQM9oCzzwfk9V4G3jCSP91z8oL/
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
qp/OEFbGp6SxYc+Kn848Kh1wkddXxgKecsRxFW98CHr/ABX4ScM4Pk3FzVQam5wA8OUllha1HkDb
RI9pjyji3FM5ivEE1Vp5QLr6uyOyhI0CR7AIplLUEGxtDSoFP//ZCmVuZHN0cmVhbQplbmRvYmoK
MTMgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVp
Z2h0IDI2NwovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4
Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDI0OTEwPj4gc3Ry
ZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAHBQUGBQQHBgYGCAcHCAsSCwsKCgsWDxANEhoW
GxoZFhkYHCAoIhweJh4YGSMwJCYqKy0uLRsiMjUxLDUoLC0s/9sAQwEHCAgLCQsVCwsVLB0ZHSws
LCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCws/8AAEQgBCwHg
AwEiAAIRAQMRAf/EABwAAAEEAwEAAAAAAAAAAAAAAAEAAgMGBAUHCP/EAFgQAAECBAQDAgkGCAoH
BwUBAAECAwAEBRESITFBBhNRFDIHFRYiQmFxgZEIIzM0UtEkRGKhscHh8BcYJSY1NkNjk9JTcnN0
kpSzRVVWgoOi8UZUZKPCsv/EABoBAQEBAQEBAQAAAAAAAAAAAAABAgMEBQb/xAAwEQACAgECBQIG
AgICAwAAAAAAAQIRAxIhBBMUMVFBYSMyM1JxkSKBofA0sWLR4f/aAAwDAQACEQMRAD8A8+MsqdcC
Ui5OQjpvB/geqfEcumYeUmVl1HJa8r+wbxp/BXw+1XuLpaXe7mIEx6uaaalWUNNIShCE4UgaAdBG
0c2cla+TvS8A5tYdCt8LX7YkPyd6QB5tZe97Q++OrlzPWFzI1RDkp+TtTTmmtuX9bIt+mG/xdZA3
tW1gf7H9sdc5sODhO8KFnIP4ucjr49X/AIX7YB+TlJbV1Q/9H9sdgx+uCFxKLZx7+LlKWzrqv8H9
sNPycZXaun3tR2PmeuCHL7woWcaPyc2AMq5/+qGfxdGrf04P8KO0FcLH64UWzibvychb5uuJv62o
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
8seMgtVu8YONX2jDSXY9nDwxeD2/9ZGf8Jf3Q/8Ahg8HxH9ZmB/5F/dHi7Gr7R+MHGr7R+MKB7TH
hj8H3/iNj/DX/lhHwx+D5OvEcv8A8C/ujxdjV1MNK1A5KPxhQ2Paf8MXg/KT/OWWT/5VD9URjwze
D1Yv5Rs5dW15/mjxipavtH4w3Eq3ePxhQ2PZivDR4PrE+P0jL/QOfdCHhh8HjgCvKNkEjO7Lg/VH
jMrV9owsSramFCj2Wrwv+DxI/rKxb1NOf5YYfDD4PdPKRo+xhz/LHjfGq3eMLEephQo9jnwweD05
HiRnP+6c/wAsL+GLwfDzfKNoAb8ly36I8cAnqfjCxKv3jEoUexx4XvB46kpVxGypJyIUy5/liUeG
Lweg2HErOX905/ljxoFqGij8YWJXUxaB7NHhl8HunlI1/hOf5YKvDT4PUqSnygbVfcMuWH5o8Y41
dTCxqPpGAPaY8M3g9sD5SS4HrQv7oQ8M/g/ur+cTGX92vP8ANHi3Er7R+MEKV1MKB7QPhn8HxA/n
A1n/AHS8vzQ3+GnwfEf1iaGf+iX90eMsR6mAVq+0YUD2d/DJ4PbC/ETKfa0v7oarww+D639ZWB/6
a/8ALHjPGrXEfjCKlW1MCUj2SrwweD639Z2M/wC6c/yxEvwveD5IJ8p5c+xpz/LHjkk2GZhpUq4z
MQlHp7if5QXDdOk1p4faeqs4R5i3Gy0yk9TfM+wCPONdrs9X6tMVKovmYmphZW4s7noOgGgEa0km
GGBT/9kKZW5kc3RyZWFtCmVuZG9iagoxNCAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBl
IC9JbWFnZQovV2lkdGggNDgwCi9IZWlnaHQgMjY3Ci9Db2xvclNwYWNlIFsvSUNDQmFzZWQgNyAw
IFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRyYW5zZm9y
bSAwCi9MZW5ndGggMjU3NDQ+PiBzdHJlYW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAcFBQYF
BAcGBgYIBwcICxILCwoKCxYPEA0SGhYbGhkWGRgcICgiHB4mHhgZIzAkJiorLS4tGyIyNTEsNSgs
LSz/2wBDAQcICAsJCxULCxUsHRkdLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCwsLCws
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
yz0/f2t1MWqAxYBSliovEq0O84lsdPxfY+fl090gOWHuORZZ7tIOpKzQ0qaqJG1z5LxT03ZnjSr6
SannETO+s045NlJomNIhrxnf2axbKozF4jCwB/25djEsCBl7jNqWiMYcvW9tas3InQ1RVf4HlZup
Qq8xGbwLX9WxyDygW8GzqVkzODBF0mcknvbSH9+dvptSG/8D7p92/AplbmRzdHJlYW0KZW5kb2Jq
CjIgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQg
L0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovWE9iamVj
dCA8PC9YNiA2IDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94
IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRzIDggMCBSCi9TdHJ1Y3RQYXJlbnRz
IDAKL1RhYnMgL1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKOSAwIG9iago8PC9UeXBlIC9QYWdl
Ci9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdl
SV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUgovRzEwIDEwIDAgUgovRzExIDExIDAgUj4+Ci9YT2Jq
ZWN0IDw8L1gxMiAxMiAwIFIKL1gxMyAxMyAwIFIKL1gxNCAxNCAwIFI+PgovRm9udCA8PC9GNCA0
IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9D
b250ZW50cyAxNSAwIFIKL1N0cnVjdFBhcmVudHMgMQovVGFicyAvUwovUGFyZW50IDE4IDAgUj4+
CmVuZG9iagoxNiAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BE
RiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+
Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2
IDg0MS45MTk5OF0KL0NvbnRlbnRzIDE3IDAgUgovU3RydWN0UGFyZW50cyAyCi9UYWJzIC9TCi9Q
YXJlbnQgMTggMCBSPj4KZW5kb2JqCjE4IDAgb2JqCjw8L1R5cGUgL1BhZ2VzCi9Db3VudCAzCi9L
aWRzIFsyIDAgUiA5IDAgUiAxNiAwIFJdPj4KZW5kb2JqCjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMSAwIFIKL1BnIDIgMCBSCi9LIDg+PgplbmRvYmoKMjEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDEKL1AgMjAgMCBSCi9LIDIyIDAgUj4+CmVu
ZG9iagoyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMgMCBS
Ci9QZyAyIDAgUgovSyA5Pj4KZW5kb2JqCjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMCAwIFIKL0sgMjQgMCBSPj4KZW5kb2JqCjI2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIKL1BnIDIgMCBSCi9LIDEwPj4KZW5k
b2JqCjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDI2IDAg
Uj4+CmVuZG9iagoyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjggMCBS
Ci9QZyAyIDAgUgovSyAxMT4+CmVuZG9iagozMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjggMCBSCi9QZyAyIDAgUgovSyAxMj4+CmVuZG9iagozMSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjggMCBSCi9QZyAyIDAgUgovSyAx
Mz4+CmVuZG9iagoyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNyAwIFIK
L0sgWzI5IDAgUiAzMCAwIFIgMzEgMCBSXT4+CmVuZG9iagozMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MYmwKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxND4+CmVuZG9iagozNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgov
SyAxNT4+CmVuZG9iagozNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxNj4+CmVuZG9iagozNiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxNz4+CmVuZG9iagoz
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAy
IDAgUgovSyAxOD4+CmVuZG9iagozOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxOT4+CmVuZG9iagozOSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAyMD4+CmVu
ZG9iagozMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNyAwIFIKL0sgWzMz
IDAgUiAzNCAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUl0+PgplbmRvYmoK
MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzI4IDAgUiAz
MiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjQx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MCAwIFIKL1BnIDIg
MCBSCi9LIDIxPj4KZW5kb2JqCjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1Ag
MjAgMCBSCi9LIDQxIDAgUj4+CmVuZG9iago0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9GaWd1cmUKL0FsdCAoUmljb2NoZVQzSyBwZWRhbCkKL1AgMjAgMCBSCi9QZyAyIDAgUgovSyAy
Mj4+CmVuZG9iago0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDMgMCBSCi9QZyAyIDAgUgovSyAyMz4+CmVuZG9iago0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIFswIDQ0IDAgUl0+PgplbmRvYmoKNDgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3IDAgUgovUGcgMiAw
IFIKL0sgMjQ+PgplbmRvYmoKNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
NDYgMCBSCi9QZyAyIDAgUgovSyBbMSA0OCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0Nv
bHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Ci9JRCAobm9kZTAwMDAwMDM4KT4+CmVuZG9iago1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDkgMCBSCi9QZyAyIDAgUgovSyAyNT4+CmVuZG9iago0OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFsyIDUw
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDApPj4KZW5k
b2JqCjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MSAwIFIK
L1BnIDIgMCBSCi9LIDI2Pj4KZW5kb2JqCjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RICi9QIDQ2IDAgUgovUGcgMiAwIFIKL0sgWzMgNTIgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0Mik+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs0NyAwIFIgNDkgMCBSIDUxIDAgUl0+PgplbmRv
YmoKNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0IDAgUgov
UGcgMiAwIFIKL0sgMjc+PgplbmRvYmoKNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNTMgMCBSCi9QZyAyIDAgUgovSyBbNCA1NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDUgMCBSCi9LIDU0IDAgUj4+CmVuZG9iago1OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTcgMCBSCi9QZyAyIDAgUgovSyAyOD4+CmVuZG9iago1
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNTggMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU5IDAgUgovUGcgMiAwIFIKL0sgMjk+
PgplbmRvYmoKNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTYgMCBSCi9L
IDYwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2MSAwIFIKL1BnIDIg
MCBSCi9LIDMwPj4KZW5kb2JqCjYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDU2IDAgUgovSyA2MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sg
WzU3IDAgUiA1OSAwIFIgNjEgMCBSXT4+CmVuZG9iago2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAgUgovSyAzMT4+CmVuZG9iago2NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjUgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAgUgovUGcgMiAwIFIKL0sgMzI+Pgpl
bmRvYmoKNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY3
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2OCAwIFIKL1BnIDIgMCBS
Ci9LIDMzPj4KZW5kb2JqCjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYz
IDAgUgovSyA2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzY0
IDAgUiA2NiAwIFIgNjggMCBSXT4+CmVuZG9iago3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgovSyAzND4+CmVuZG9iago3MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzIgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgovUGcgMiAwIFIKL0sgMzU+PgplbmRv
YmoKNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9LIDc0IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3NSAwIFIKL1BnIDIgMCBSCi9L
IDM2Pj4KZW5kb2JqCjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAg
UgovSyA3NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzcxIDAg
UiA3MyAwIFIgNzUgMCBSXT4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzNz4+CmVuZG9iago3OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgNzkgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcgMiAwIFIKL0sgMzg+PgplbmRvYmoK
ODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDgxIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjgzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MiAwIFIKL1BnIDIgMCBSCi9LIDM5
Pj4KZW5kb2JqCjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAgUgov
SyA4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzc4IDAgUiA4
MCAwIFIgODIgMCBSXT4+CmVuZG9iago4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgODUgMCBSCi9QZyAyIDAgUgovSyA0MD4+CmVuZG9iago4NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NCAwIFIKL1BnIDIgMCBSCi9LIFs1IDg2IDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago4NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgODUgMCBSPj4KZW5kb2JqCjg5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4OCAwIFIKL1BnIDIg
MCBSCi9LIDQxPj4KZW5kb2JqCjg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDg3IDAgUgovSyA4OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTAg
MCBSCi9QZyAyIDAgUgovSyA0Mj4+CmVuZG9iago5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA4NyAwIFIKL0sgOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDkyIDAgUgovUGcgMiAwIFIKL0sgNDM+PgplbmRvYmoKOTIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDQ1IDAgUgovSyBbODggMCBSIDkwIDAgUiA5MiAwIFJdPj4KZW5kb2JqCjk2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5NSAwIFIKL1BnIDIgMCBS
Ci9LIDQ0Pj4KZW5kb2JqCjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0
IDAgUgovSyA5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTcgMCBS
Ci9QZyAyIDAgUgovSyA0NT4+CmVuZG9iago5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA5NCAwIFIKL0sgOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA5OSAwIFIKL1BnIDIgMCBSCi9LIDQ2Pj4KZW5kb2JqCjk5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgovSyAxMDAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDUgMCBSCi9LIFs5NSAwIFIgOTcgMCBSIDk5IDAgUl0+PgplbmRvYmoKMTAzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDIgMCBSCi9QZyAyIDAg
UgovSyA0Nz4+CmVuZG9iagoxMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTAxIDAgUgovSyAxMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAz
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MDQgMCBSCi9QZyAyIDAgUgovSyA0OD4+CmVuZG9iagoxMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyAyIDAgUgovSyA0OT4+CmVuZG9iagoxMDYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDcgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTAxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbMTAyIDAgUiAxMDQgMCBSIDEwNiAwIFJd
Pj4KZW5kb2JqCjExMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTA5IDAgUgovUGcgMiAwIFIKL0sgNTA+PgplbmRvYmoKMTA5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEwOCAwIFIKL1BnIDIgMCBSCi9LIFs2IDExMCAwIFJdCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKMTA4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyAxMDkgMCBSPj4KZW5kb2JqCjExMyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTEyIDAgUgovUGcgMiAwIFIK
L0sgNTE+PgplbmRvYmoKMTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEx
MSAwIFIKL0sgMTEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjExNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE0
IDAgUgovUGcgMiAwIFIKL0sgNTI+PgplbmRvYmoKMTE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgMTE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjExNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgMiAwIFIKL0sgNTM+PgplbmRvYmoKMTE4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyAyIDAgUgovSyA1
ND4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDExNiAwIFIKL1BnIDIgMCBSCi9LIDU1Pj4KZW5kb2JqCjEyMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgMiAwIFIKL0sgNTY+PgplbmRvYmoK
MTE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgWzExNyAw
IFIgMTE4IDAgUiAxMTkgMCBSIDEyMCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9Q
IDQ1IDAgUgovSyBbMTEyIDAgUiAxMTQgMCBSIDExNiAwIFJdPj4KZW5kb2JqCjEyMyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTIyIDAgUgovUGcgMiAwIFIKL0sg
NTc+PgplbmRvYmoKMTIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAw
IFIKL0sgMTIzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjEyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI0IDAg
UgovUGcgMiAwIFIKL0sgNTg+PgplbmRvYmoKMTI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDEyMSAwIFIKL0sgMTI1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjEyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTI2IDAgUgovUGcgMiAwIFIKL0sgNTk+PgplbmRvYmoKMTI2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzEyMiAwIFIgMTI0IDAgUiAxMjYgMCBSXT4+CmVu
ZG9iagoxMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyOSAw
IFIKL1BnIDIgMCBSCi9LIDYwPj4KZW5kb2JqCjEyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAxMjggMCBSCi9LIDEzMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDEzMSAwIFIKL1BnIDIgMCBSCi9LIDYxPj4KZW5kb2JqCjEzMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMyAwIFIKL1BnIDIgMCBSCi9LIDYyPj4KZW5kb2Jq
CjEzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzNCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMjkgMCBSIDEzMSAw
IFIgMTMzIDAgUl0+PgplbmRvYmoKNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFi
bGUKL1AgMjAgMCBSCi9QZyAyIDAgUgovSyBbNDYgMCBSIDUzIDAgUiA1NiAwIFIgNjMgMCBSIDcw
IDAgUiA3NyAwIFIgODQgMCBSIDg3IDAgUiA5NCAwIFIgMTAxIDAgUiAxMDggMCBSIDcgMTExIDAg
UiAxMjEgMCBSIDEyOCAwIFJdPj4KZW5kb2JqCjEzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTM1IDAgUgovUGcgOSAwIFIKL0sgMz4+CmVuZG9iagoxMzUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyBbMCAx
MzYgMCBSXT4+CmVuZG9iagoxMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDEzNyAwIFIKL1BnIDkgMCBSCi9LIDQ+PgplbmRvYmoKMTM3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDEzOCAwIFI+PgplbmRvYmoKMTQwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzkgMCBSCi9QZyA5IDAgUgov
SyA1Pj4KZW5kb2JqCjEzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjAgMCBSCi9LIDE0MCAwIFI+PgplbmRvYmoKMTQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDY+PgplbmRvYmoKMTQyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBS
Ci9LIDc+PgplbmRvYmoKMTQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNDMgMCBSCi9QZyA5IDAgUgovSyA4Pj4KZW5kb2JqCjE0MyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE0NCAwIFI+PgplbmRvYmoKMTQ1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkg
MCBSCi9LIDk+PgplbmRvYmoKMTQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDEwPj4KZW5kb2JqCjE0OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQ3IDAgUgovUGcgOSAwIFIKL0sgMTE+Pgpl
bmRvYmoKMTQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAw
IFIKL0sgMTQ4IDAgUj4+CmVuZG9iagoxNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTI+PgplbmRvYmoKMTUwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDEz
Pj4KZW5kb2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTUxIDAgUgovUGcgOSAwIFIKL0sgMTQ+PgplbmRvYmoKMTUxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTUyIDAgUj4+CmVuZG9iagoxNTMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIK
L0sgMTU+PgplbmRvYmoKMTU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjE1NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU1IDAgUgovUGcgOSAwIFIKL0sgMTc+PgplbmRv
YmoKMTU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIK
L0sgMTU2IDAgUj4+CmVuZG9iagoxNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMTg+PgplbmRvYmoKMTU4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDE5Pj4K
ZW5kb2JqCjE2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTYwIDAgUgov
UGcgOSAwIFIKL0sgMjA+PgplbmRvYmoKMTYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNjAgMCBSCi9QZyA5IDAgUgovSyAyMT4+CmVuZG9iagoxNjMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2MCAwIFIKL1BnIDkgMCBSCi9L
IDIyPj4KZW5kb2JqCjE2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNTkg
MCBSCi9LIFsxNjEgMCBSIDE2MiAwIFIgMTYzIDAgUl0+PgplbmRvYmoKMTY1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxNjQgMCBSCi9QZyA5IDAgUgovSyAyMz4+CmVuZG9i
agoxNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NCAwIFIK
L1BnIDkgMCBSCi9LIDI0Pj4KZW5kb2JqCjE2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTY0IDAgUgovUGcgOSAwIFIKL0sgMjU+PgplbmRvYmoKMTY0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE1OSAwIFIKL0sgWzE2NSAwIFIgMTY2IDAg
UiAxNjcgMCBSXT4+CmVuZG9iagoxNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJs
Ci9QIDE2OCAwIFIKL1BnIDkgMCBSCi9LIDI2Pj4KZW5kb2JqCjE3MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY4IDAgUgovUGcgOSAwIFIKL0sgMjc+PgplbmRv
YmoKMTcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjggMCBS
Ci9QZyA5IDAgUgovSyAyOD4+CmVuZG9iagoxNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMTU5IDAgUgovSyBbMTY5IDAgUiAxNzAgMCBSIDE3MSAwIFJdPj4KZW5kb2JqCjE3
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTcyIDAgUgovUGcgOSAwIFIK
L0sgMjk+PgplbmRvYmoKMTc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNzIgMCBSCi9QZyA5IDAgUgovSyAzMD4+CmVuZG9iagoxNzUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MiAwIFIKL1BnIDkgMCBSCi9LIDMxPj4KZW5k
b2JqCjE3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNTkgMCBSCi9LIFsx
NzMgMCBSIDE3NCAwIFIgMTc1IDAgUl0+PgplbmRvYmoKMTU5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0wKL1AgMjAgMCBSCi9LIFsxNjAgMCBSIDE2NCAwIFIgMTY4IDAgUiAxNzIgMCBS
XQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoxNzcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3NiAwIFIKL1BnIDkgMCBS
Ci9LIDMyPj4KZW5kb2JqCjE3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAy
MCAwIFIKL1BnIDkgMCBSCi9LIFsxIDE3NyAwIFJdPj4KZW5kb2JqCjE4MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTc5IDAgUgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoK
MTgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzkgMCBSCi9Q
ZyA5IDAgUgovSyAzND4+CmVuZG9iagoxODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE3OSAwIFIKL1BnIDkgMCBSCi9LIDM1Pj4KZW5kb2JqCjE3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNzggMCBSCi9LIFsxODAgMCBSIDE4MSAwIFIg
MTgyIDAgUl0+PgplbmRvYmoKMTg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAov
UCAxODMgMCBSCi9QZyA5IDAgUgovSyAzNj4+CmVuZG9iagoxODUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4MyAwIFIKL1BnIDkgMCBSCi9LIDM3Pj4KZW5kb2Jq
CjE4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTgzIDAgUgov
UGcgOSAwIFIKL0sgMzg+PgplbmRvYmoKMTgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xJCi9QIDE3OCAwIFIKL0sgWzE4NCAwIFIgMTg1IDAgUiAxODYgMCBSXT4+CmVuZG9iagoxODgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4NyAwIFIKL1BnIDkgMCBSCi9L
IDM5Pj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTg3IDAgUgovUGcgOSAwIFIKL0sgNDA+PgplbmRvYmoKMTkwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODcgMCBSCi9QZyA5IDAgUgovSyA0MT4+CmVuZG9i
agoxODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTc4IDAgUgovSyBbMTg4
IDAgUiAxODkgMCBSIDE5MCAwIFJdPj4KZW5kb2JqCjE5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MYmwKL1AgMTkxIDAgUgovUGcgOSAwIFIKL0sgNDI+PgplbmRvYmoKMTkzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTEgMCBSCi9QZyA5IDAgUgov
SyA0Mz4+CmVuZG9iagoxOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE5MSAwIFIKL1BnIDkgMCBSCi9LIDQ0Pj4KZW5kb2JqCjE5MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9MSQovUCAxNzggMCBSCi9LIFsxOTIgMCBSIDE5MyAwIFIgMTk0IDAgUl0+
PgplbmRvYmoKMTc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjAgMCBSCi9L
IFsxNzkgMCBSIDE4MyAwIFIgMTg3IDAgUiAxOTEgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51
bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoxOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDE5NSAwIFIKL1BnIDkgMCBSCi9LIDQ1Pj4KZW5kb2JqCjE5NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIFsyIDE5
NiAwIFJdPj4KZW5kb2JqCjE5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTk3IDAgUgovUGcgOSAwIFIKL0sgNDY+PgplbmRvYmoKMTk3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDE5OCAwIFI+PgplbmRvYmoKMjAwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAxOTkgMCBSCi9QZyA5IDAgUgovSyA0
Nz4+CmVuZG9iagoyMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwMSAwIFIKL1BnIDkgMCBSCi9LIDQ4Pj4KZW5kb2JqCjIwMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcgOSAwIFIKL0sgNDk+PgplbmRvYmoK
MjAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMTk5IDAgUgovSyBb
MjAyIDAgUiAyMDMgMCBSXT4+CmVuZG9iagoxOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvRmlndXJlCi9QIDIwIDAgUgovSyBbMjAwIDAgUiAyMDEgMCBSXT4+CmVuZG9iagoyMDUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwNCAwIFIKL1BnIDkgMCBSCi9L
IDUwPj4KZW5kb2JqCjIwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjA2IDAgUgovUGcgOSAwIFIKL0sgNTE+PgplbmRvYmoKMjA4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDYgMCBSCi9QZyA5IDAgUgovSyA1Mj4+CmVuZG9i
agoyMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMDQgMCBSCi9L
IFsyMDcgMCBSIDIwOCAwIFJdPj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9GaWd1cmUKL1AgMjAgMCBSCi9LIFsyMDUgMCBSIDIwNiAwIFJdPj4KZW5kb2JqCjIxMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjA5IDAgUgovUGcgOSAwIFIK
L0sgNTM+PgplbmRvYmoKMjEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMTEgMCBSCi9QZyA5IDAgUgovSyA1ND4+CmVuZG9iagoyMTMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxMSAwIFIKL1BnIDkgMCBSCi9LIDU1Pj4KZW5k
b2JqCjIxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIwOSAwIFIK
L0sgWzIxMiAwIFIgMjEzIDAgUl0+PgplbmRvYmoKMjA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0ZpZ3VyZQovUCAyMCAwIFIKL0sgWzIxMCAwIFIgMjExIDAgUl0+PgplbmRvYmoKMjE1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTQgMCBSCi9QZyA5
IDAgUgovSyA1Nj4+CmVuZG9iagoyMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAov
UCAyMCAwIFIKL0sgMjE1IDAgUj4+CmVuZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIxNiAwIFIKL1BnIDE2IDAgUgovSyAxMj4+CmVuZG9iagoyMTYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9QZyAxNiAwIFIKL0sg
WzAgMjE3IDAgUl0+PgplbmRvYmoKMjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMTggMCBSCi9QZyAxNiAwIFIKL0sgMTM+PgplbmRvYmoKMjE4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDIxOSAwIFI+PgplbmRvYmoKMjIz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjIgMCBSCi9QZyAx
NiAwIFIKL0sgMTQ+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbMSAyMjMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDI2Nik+PgplbmRvYmoKMjI1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjQgMCBSCi9QZyAxNiAwIFIKL0sgMTU+PgplbmRv
YmoKMjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIKL1BnIDE2
IDAgUgovSyBbMiAyMjUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUw
MDAwMDI2OCk+PgplbmRvYmoKMjI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMjYgMCBSCi9QZyAxNiAwIFIKL0sgMTY+PgplbmRvYmoKMjI2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbMyAyMjcgMCBS
XQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3MCk+PgplbmRvYmoK
MjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjggMCBSCi9Q
ZyAxNiAwIFIKL0sgMTc+PgplbmRvYmoKMjI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RICi9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbNCAyMjkgMCBSXQovQSBbPDwvTyAvVGFibGUK
L1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3Mik+PgplbmRvYmoKMjMxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzAgMCBSCi9QZyAxNiAwIFIKL0sgMTg+Pgpl
bmRvYmoKMjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIKL1Bn
IDE2IDAgUgovSyBbNSAyMzEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5v
ZGUwMDAwMDI3NCk+PgplbmRvYmoKMjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMzIgMCBSCi9QZyAxNiAwIFIKL0sgMTk+PgplbmRvYmoKMjMyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbNiAyMzMg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3Nik+PgplbmRv
YmoKMjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzQgMCBS
Ci9QZyAxNiAwIFIKL0sgMjA+PgplbmRvYmoKMjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbNyAyMzUgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI3OCk+PgplbmRvYmoKMjM3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzYgMCBSCi9QZyAxNiAwIFIKL0sgMjE+
PgplbmRvYmoKMjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIK
L1BnIDE2IDAgUgovSyBbOCAyMzcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQg
KG5vZGUwMDAwMDI4MCk+PgplbmRvYmoKMjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMzggMCBSCi9QZyAxNiAwIFIKL0sgMjI+PgplbmRvYmoKMjM4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIyMSAwIFIKL1BnIDE2IDAgUgovSyBbOSAy
MzkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4Mik+Pgpl
bmRvYmoKMjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIyMCAwIFIKL0sg
WzIyMiAwIFIgMjI0IDAgUiAyMjYgMCBSIDIyOCAwIFIgMjMwIDAgUiAyMzIgMCBSIDIzNCAwIFIg
MjM2IDAgUiAyMzggMCBSXT4+CmVuZG9iagoyNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI0MSAwIFIKL1BnIDE2IDAgUgovSyAyMz4+CmVuZG9iagoyNDEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNDIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2NildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDMgMCBSCi9QZyAxNiAwIFIKL0sgMjQ+
PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIK
L0sgMjQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjgpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ1IDAgUgov
UGcgMTYgMCBSCi9LIDI1Pj4KZW5kb2JqCjI0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNDAgMCBSCi9LIDI0NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjcwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0NyAwIFIKL1BnIDE2IDAgUgovSyAyNj4+CmVuZG9iagoyNDcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNDggMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDkgMCBSCi9QZyAxNiAwIFIKL0sgMjc+PgplbmRvYmoK
MjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjUwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzQpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUxIDAgUgovUGcgMTYgMCBS
Ci9LIDI4Pj4KZW5kb2JqCjI1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NDAgMCBSCi9LIDI1MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1
MyAwIFIKL1BnIDE2IDAgUgovSyAyOT4+CmVuZG9iagoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjQwIDAgUgovSyAyNTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI3OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNTUgMCBSCi9QZyAxNiAwIFIKL0sgMzA+PgplbmRvYmoKMjU1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI0MCAwIFIKL0sgMjU2IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU3IDAgUgovUGcgMTYgMCBSCi9LIDMxPj4K
ZW5kb2JqCjI1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNDAgMCBSCi9L
IDI1OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
NDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjIwIDAgUgovSyBbMjQxIDAg
UiAyNDMgMCBSIDI0NSAwIFIgMjQ3IDAgUiAyNDkgMCBSIDI1MSAwIFIgMjUzIDAgUiAyNTUgMCBS
IDI1NyAwIFJdPj4KZW5kb2JqCjI2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjYwIDAgUgovUGcgMTYgMCBSCi9LIDMyPj4KZW5kb2JqCjI2MCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI2MSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MiAwIFIKL1BnIDE2IDAgUgovSyAzMz4+CmVuZG9i
agoyNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNjMg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI2OCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjQgMCBSCi9QZyAxNiAw
IFIKL0sgMzQ+PgplbmRvYmoKMjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI1OSAwIFIKL0sgMjY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjY2IDAgUgovUGcgMTYgMCBSCi9LIDM1Pj4KZW5kb2JqCjI2NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNTkgMCBSCi9LIDI2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjcyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI2OCAwIFIKL1BnIDE2IDAgUgovSyAzNj4+CmVuZG9iagoyNjggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNjkgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjcxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzAgMCBSCi9QZyAxNiAwIFIKL0sgMzc+
PgplbmRvYmoKMjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OSAwIFIK
L0sgMjcxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcyIDAgUgov
UGcgMTYgMCBSCi9LIDM4Pj4KZW5kb2JqCjI3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyNTkgMCBSCi9LIDI3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjc4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI3NCAwIFIKL1BnIDE2IDAgUgovSyAzOT4+CmVuZG9iagoyNzQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU5IDAgUgovSyAyNzUgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzYgMCBSCi9QZyAxNiAwIFIKL0sgNDA+PgplbmRvYmoK
Mjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OSAwIFIKL0sgMjc3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI1OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMjAgMCBSCi9LIFsyNjAgMCBSIDI2MiAw
IFIgMjY0IDAgUiAyNjYgMCBSIDI2OCAwIFIgMjcwIDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc2IDAg
Ul0+PgplbmRvYmoKMjgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNzkgMCBSCi9QZyAxNiAwIFIKL0sgNDE+PgplbmRvYmoKMjc5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI3OCAwIFIKL0sgMjgwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjgxIDAgUgovUGcgMTYgMCBSCi9LIDQyPj4KZW5kb2JqCjI4MSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI4MiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjY4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MyAwIFIKL1BnIDE2IDAgUgovSyA0
Mz4+CmVuZG9iagoyODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAg
UgovSyAyODQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODUgMCBS
Ci9QZyAxNiAwIFIKL0sgNDQ+PgplbmRvYmoKMjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI3OCAwIFIKL0sgMjg2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyNzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjg3IDAgUgovUGcgMTYgMCBSCi9LIDQ1Pj4KZW5kb2JqCjI4NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI4OCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4OSAwIFIKL1BnIDE2IDAgUgovSyA0Nj4+CmVuZG9i
agoyODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAgUgovSyAyOTAg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3NildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTEgMCBSCi9QZyAxNiAw
IFIKL0sgNDc+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI3OCAwIFIKL0sgMjkyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
NzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjkzIDAgUgovUGcgMTYgMCBSCi9LIDQ4Pj4KZW5kb2JqCjI5MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNzggMCBSCi9LIDI5NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjgwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI5NSAwIFIKL1BnIDE2IDAgUgovSyA0OT4+CmVuZG9iagoyOTUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc4IDAgUgovSyAyOTYgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIyMCAwIFIKL0sgWzI3OSAwIFIgMjgxIDAgUiAyODMg
MCBSIDI4NSAwIFIgMjg3IDAgUiAyODkgMCBSIDI5MSAwIFIgMjkzIDAgUiAyOTUgMCBSXT4+CmVu
ZG9iagoyOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5OCAw
IFIKL1BnIDE2IDAgUgovSyA1MD4+CmVuZG9iagoyOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjk3IDAgUgovSyAyOTkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI2NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMDAgMCBSCi9QZyAxNiAwIFIKL0sgNTE+PgplbmRvYmoKMzAwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzAxIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwMyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAyIDAgUgovUGcgMTYgMCBSCi9LIDUyPj4KZW5k
b2JqCjMwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMw
MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcwKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNCAwIFIKL1BnIDE2
IDAgUgovSyA1Mz4+CmVuZG9iagozMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjk3IDAgUgovSyAzMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI3MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMDYgMCBSCi9QZyAxNiAwIFIKL0sgNTQ+PgplbmRvYmoKMzA2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzA3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyNzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzA4IDAgUgovUGcgMTYgMCBSCi9LIDU1Pj4KZW5kb2JqCjMwOCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMwOSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc2KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMCAwIFIKL1BnIDE2IDAgUgovSyA1
Nj4+CmVuZG9iagozMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAg
UgovSyAzMTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3OCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTIgMCBS
Ci9QZyAxNiAwIFIKL0sgNTc+PgplbmRvYmoKMzEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI5NyAwIFIKL0sgMzEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyODApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMxNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzE0IDAgUgovUGcgMTYgMCBSCi9LIDU4Pj4KZW5kb2JqCjMxNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMxNSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgMjIwIDAgUgovSyBbMjk4IDAgUiAzMDAgMCBSIDMwMiAwIFIgMzA0
IDAgUiAzMDYgMCBSIDMwOCAwIFIgMzEwIDAgUiAzMTIgMCBSIDMxNCAwIFJdPj4KZW5kb2JqCjMx
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE3IDAgUgovUGcg
MTYgMCBSCi9LIDU5Pj4KZW5kb2JqCjMxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMTYgMCBSCi9LIDMxOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjY2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMxOSAwIFIKL1BnIDE2IDAgUgovSyA2MD4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI2OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMjEgMCBSCi9QZyAxNiAwIFIKL0sgNjE+PgplbmRvYmoKMzIx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzIyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzApXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIzIDAgUgovUGcgMTYgMCBSCi9L
IDYyPj4KZW5kb2JqCjMyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTYg
MCBSCi9LIDMyNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjcyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNSAw
IFIKL1BnIDE2IDAgUgovSyA2Mz4+CmVuZG9iagozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzE2IDAgUgovSyAzMjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI3NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMjcgMCBSCi9QZyAxNiAwIFIKL0sgNjQ+PgplbmRvYmoKMzI3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzI4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI5IDAgUgovUGcgMTYgMCBSCi9LIDY1Pj4KZW5k
b2JqCjMyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTYgMCBSCi9LIDMz
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjc4KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMSAwIFIKL1BnIDE2
IDAgUgovSyA2Nj4+CmVuZG9iagozMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzE2IDAgUgovSyAzMzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI4MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMzMgMCBSCi9QZyAxNiAwIFIKL0sgNjc+PgplbmRvYmoKMzMzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMxNiAwIFIKL0sgMzM0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyODIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCAyMjAgMCBSCi9LIFszMTcgMCBSIDMxOSAwIFIgMzIxIDAgUiAzMjMgMCBSIDMy
NSAwIFIgMzI3IDAgUiAzMjkgMCBSIDMzMSAwIFIgMzMzIDAgUl0+PgplbmRvYmoKMzM3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzYgMCBSCi9QZyAxNiAwIFIK
L0sgNjg+PgplbmRvYmoKMzM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMz
NSAwIFIKL0sgMzM3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNjYp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjMzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM4
IDAgUgovUGcgMTYgMCBSCi9LIDY5Pj4KZW5kb2JqCjMzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAzMzUgMCBSCi9LIDMzOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMjY4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDM0MCAwIFIKL1BnIDE2IDAgUgovSyA3MD4+CmVuZG9iagozNDAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNDEgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI3MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDIgMCBSCi9QZyAxNiAwIFIKL0sgNzE+Pgpl
bmRvYmoKMzQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIKL0sg
MzQzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ0IDAgUgovUGcg
MTYgMCBSCi9LIDcyPj4KZW5kb2JqCjM0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMzUgMCBSCi9LIDM0NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjc0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM0NiAwIFIKL1BnIDE2IDAgUgovSyA3Mz4+CmVuZG9iagozNDYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNDcgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI3NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNDggMCBSCi9QZyAxNiAwIFIKL0sgNzQ+PgplbmRvYmoKMzQ4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMzNSAwIFIKL0sgMzQ5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyNzgpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUwIDAgUgovUGcgMTYgMCBSCi9L
IDc1Pj4KZW5kb2JqCjM1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMzUg
MCBSCi9LIDM1MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgwKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1MiAw
IFIKL1BnIDE2IDAgUgovSyA3Nj4+CmVuZG9iagozNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzM1IDAgUgovSyAzNTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDIyMCAwIFIKL0sgWzMzNiAwIFIgMzM4IDAgUiAzNDAgMCBSIDM0MiAwIFIgMzQ0IDAgUiAz
NDYgMCBSIDM0OCAwIFIgMzUwIDAgUiAzNTIgMCBSXT4+CmVuZG9iagoyMjAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1AgMjAgMCBSCi9QZyAxNiAwIFIKL0sgWzIyMSAwIFIg
MTAgMjQwIDAgUiAyNTkgMCBSIDI3OCAwIFIgMjk3IDAgUiAzMTYgMCBSIDMzNSAwIFJdPj4KZW5k
b2JqCjM1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU0IDAg
UgovUGcgMTYgMCBSCi9LIDc3Pj4KZW5kb2JqCjM1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9IMgovUCAyMCAwIFIKL1BnIDE2IDAgUgovSyBbMTEgMzU1IDAgUl0+PgplbmRvYmoKMzU3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTYgMCBSCi9QZyAx
NiAwIFIKL0sgNzg+PgplbmRvYmoKMzU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AK
L1AgMjAgMCBSCi9LIDM1NyAwIFI+PgplbmRvYmoKMzU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNTggMCBSCi9QZyAxNiAwIFIKL0sgNzk+PgplbmRvYmoKMzU4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDM1OSAwIFI+Pgpl
bmRvYmoKMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRG9jdW1lbnQKL0xhbmcgKGVu
KQovUCAxOSAwIFIKL0sgWzIxIDAgUiAyMyAwIFIgMjUgMCBSIDI3IDAgUiA0MCAwIFIgNDIgMCBS
IDQzIDAgUiA0NSAwIFIgMTM1IDAgUiAxMzcgMCBSIDEzOSAwIFIgMTQxIDAgUiAxNDIgMCBSIDE0
MyAwIFIgMTQ1IDAgUiAxNDYgMCBSIDE0NyAwIFIgMTQ5IDAgUiAxNTAgMCBSIDE1MSAwIFIgMTUz
IDAgUiAxNTQgMCBSIDE1NSAwIFIgMTU3IDAgUiAxNTggMCBSIDE1OSAwIFIgMTc2IDAgUiAxNzgg
MCBSIDE5NSAwIFIgMTk3IDAgUiAxOTkgMCBSIDIwNCAwIFIgMjA5IDAgUiAyMTQgMCBSIDIxNiAw
IFIgMjE4IDAgUiAyMjAgMCBSIDM1NCAwIFIgMzU2IDAgUiAzNTggMCBSXT4+CmVuZG9iagozNjAg
MCBvYmoKWzQzIDAgUiA0NyAwIFIgNDkgMCBSIDUxIDAgUiA1NCAwIFIgODUgMCBSIDEwOSAwIFIg
NDUgMCBSIDIyIDAgUiAyNCAwIFIgMjYgMCBSIDI5IDAgUiAzMCAwIFIgMzEgMCBSIDMzIDAgUiAz
NCAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MSAwIFIgNDIgMCBSIDQ0
IDAgUiA0OCAwIFIgNTAgMCBSIDUyIDAgUiA1NSAwIFIgNTggMCBSIDYwIDAgUiA2MiAwIFIgNjUg
MCBSIDY3IDAgUiA2OSAwIFIgNzIgMCBSIDc0IDAgUiA3NiAwIFIgNzkgMCBSIDgxIDAgUiA4MyAw
IFIgODYgMCBSIDg5IDAgUiA5MSAwIFIgOTMgMCBSIDk2IDAgUiA5OCAwIFIgMTAwIDAgUiAxMDMg
MCBSIDEwNSAwIFIgMTA3IDAgUiAxMTAgMCBSIDExMyAwIFIgMTE1IDAgUiAxMTcgMCBSIDExOCAw
IFIgMTE5IDAgUiAxMjAgMCBSIDEyMyAwIFIgMTI1IDAgUiAxMjcgMCBSIDEzMCAwIFIgMTMyIDAg
UiAxMzQgMCBSXQplbmRvYmoKMzYxIDAgb2JqClsxMzUgMCBSIDE3NiAwIFIgMTk1IDAgUiAxMzYg
MCBSIDEzOCAwIFIgMTQwIDAgUiAxNDEgMCBSIDE0MiAwIFIgMTQ0IDAgUiAxNDUgMCBSIDE0NiAw
IFIgMTQ4IDAgUiAxNDkgMCBSIDE1MCAwIFIgMTUyIDAgUiAxNTMgMCBSIDE1NCAwIFIgMTU2IDAg
UiAxNTcgMCBSIDE1OCAwIFIgMTYxIDAgUiAxNjIgMCBSIDE2MyAwIFIgMTY1IDAgUiAxNjYgMCBS
IDE2NyAwIFIgMTY5IDAgUiAxNzAgMCBSIDE3MSAwIFIgMTczIDAgUiAxNzQgMCBSIDE3NSAwIFIg
MTc3IDAgUiAxODAgMCBSIDE4MSAwIFIgMTgyIDAgUiAxODQgMCBSIDE4NSAwIFIgMTg2IDAgUiAx
ODggMCBSIDE4OSAwIFIgMTkwIDAgUiAxOTIgMCBSIDE5MyAwIFIgMTk0IDAgUiAxOTYgMCBSIDE5
OCAwIFIgMjAwIDAgUiAyMDIgMCBSIDIwMyAwIFIgMjA1IDAgUiAyMDcgMCBSIDIwOCAwIFIgMjEw
IDAgUiAyMTIgMCBSIDIxMyAwIFIgMjE1IDAgUl0KZW5kb2JqCjM2MiAwIG9iagpbMjE2IDAgUiAy
MjIgMCBSIDIyNCAwIFIgMjI2IDAgUiAyMjggMCBSIDIzMCAwIFIgMjMyIDAgUiAyMzQgMCBSIDIz
NiAwIFIgMjM4IDAgUiAyMjAgMCBSIDM1NCAwIFIgMjE3IDAgUiAyMTkgMCBSIDIyMyAwIFIgMjI1
IDAgUiAyMjcgMCBSIDIyOSAwIFIgMjMxIDAgUiAyMzMgMCBSIDIzNSAwIFIgMjM3IDAgUiAyMzkg
MCBSIDI0MiAwIFIgMjQ0IDAgUiAyNDYgMCBSIDI0OCAwIFIgMjUwIDAgUiAyNTIgMCBSIDI1NCAw
IFIgMjU2IDAgUiAyNTggMCBSIDI2MSAwIFIgMjYzIDAgUiAyNjUgMCBSIDI2NyAwIFIgMjY5IDAg
UiAyNzEgMCBSIDI3MyAwIFIgMjc1IDAgUiAyNzcgMCBSIDI4MCAwIFIgMjgyIDAgUiAyODQgMCBS
IDI4NiAwIFIgMjg4IDAgUiAyOTAgMCBSIDI5MiAwIFIgMjk0IDAgUiAyOTYgMCBSIDI5OSAwIFIg
MzAxIDAgUiAzMDMgMCBSIDMwNSAwIFIgMzA3IDAgUiAzMDkgMCBSIDMxMSAwIFIgMzEzIDAgUiAz
MTUgMCBSIDMxOCAwIFIgMzIwIDAgUiAzMjIgMCBSIDMyNCAwIFIgMzI2IDAgUiAzMjggMCBSIDMz
MCAwIFIgMzMyIDAgUiAzMzQgMCBSIDMzNyAwIFIgMzM5IDAgUiAzNDEgMCBSIDM0MyAwIFIgMzQ1
IDAgUiAzNDcgMCBSIDM0OSAwIFIgMzUxIDAgUiAzNTMgMCBSIDM1NSAwIFIgMzU3IDAgUiAzNTkg
MCBSXQplbmRvYmoKMzYzIDAgb2JqCjw8L1R5cGUgL1BhcmVudFRyZWUKL051bXMgWzAgMzYwIDAg
UiAxIDM2MSAwIFIgMiAzNjIgMCBSXT4+CmVuZG9iagozNjQgMCBvYmoKPDwvTGltaXRzIFsobm9k
ZTAwMDAwMDM4KSAobm9kZTAwMDAwMjgyKV0KL05hbWVzIFsobm9kZTAwMDAwMDM4KSA0NyAwIFIg
KG5vZGUwMDAwMDA0MCkgNDkgMCBSIChub2RlMDAwMDAwNDIpIDUxIDAgUiAobm9kZTAwMDAwMjY2
KSAyMjIgMCBSIChub2RlMDAwMDAyNjgpIDIyNCAwIFIgKG5vZGUwMDAwMDI3MCkgMjI2IDAgUiAo
bm9kZTAwMDAwMjcyKSAyMjggMCBSIChub2RlMDAwMDAyNzQpIDIzMCAwIFIgKG5vZGUwMDAwMDI3
NikgMjMyIDAgUiAobm9kZTAwMDAwMjc4KSAyMzQgMCBSIChub2RlMDAwMDAyODApIDIzNiAwIFIg
KG5vZGUwMDAwMDI4MikgMjM4IDAgUl0+PgplbmRvYmoKMzY1IDAgb2JqCjw8L0tpZHMgWzM2NCAw
IFJdPj4KZW5kb2JqCjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdFRyZWVSb290Ci9LIDIwIDAgUgov
UGFyZW50VHJlZU5leHRLZXkgMwovUGFyZW50VHJlZSAzNjMgMCBSCi9JRFRyZWUgMzY1IDAgUj4+
CmVuZG9iagozNjYgMCBvYmoKPDwvVHlwZSAvQ2F0YWxvZwovUGFnZXMgMTggMCBSCi9NYXJrSW5m
byA8PC9UeXBlIC9NYXJrSW5mbwovTWFya2VkIHRydWU+PgovU3RydWN0VHJlZVJvb3QgMTkgMCBS
Ci9WaWV3ZXJQcmVmZXJlbmNlcyA8PC9UeXBlIC9WaWV3ZXJQcmVmZXJlbmNlcwovRGlzcGxheURv
Y1RpdGxlIHRydWU+PgovTGFuZyAoZW4pPj4KZW5kb2JqCjM2NyAwIG9iago8PC9MZW5ndGgxIDQ0
NjIwCi9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMTA4OTY+PiBzdHJlYW0KeJztfAl0VFXW
7j5nn3Onmm4lVZVUhhoSihADJCQkEAYpkTmIiIhMgTAVgwyRgIgBCW07SwuNjKKMjaiIEWgVDIoY
u5WhgZZoI9JoA+qvJdI+RAzJyfvvrQTR7l79v7X+t/633qpvV9176o7n7H32dE7dCwQA7FAFCGW3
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
GiYvpGyEXbiRK4YOgKT9p3n3Sw6JltYezndem1f9+T/Fwr1G0GHyVBqR59N75F/Ly2UF0KHoRKc6
6kznuqU1Ziu5lmKlh2WAMtbyG+VZ5RXcp+zHo8oxPKOcxajiNRviNlLeQhKci8cbd9JBDR46qPEQ
K6tvXNsE9TRi/L+KWvkpegUQEl6jz8FWRoDpxnSofsmYUHMHT3JaL+iVaCxDl4wMPQv6hBMhVbV5
7NnJrkVpki3Y2585tI2RvkXzL3U7fPhwQ7fDHSDsTE4LbAzqdL0ta7NbDu5K8eV2O5efb8QBejQ/
P89Iy2UjLy/s2KmoINjy69q0rpmpd4ql6j4fWRuJfEgSzKKZtouIkbpHIkbunprWa9Cg1+4cbhZi
WXxLJn/ncKCQA8B7mhmWF8aEEyWvymxgs5BFDtWW2NvtHJrSUvuGbodNyYQTPSpNsG+kpzW+nsFm
l7ZLtxr1b+gW1b+JDTCEnRdT96dWp1alVqWWp5alhlMVYv6lCK8fcPhpyOGkMRw34A8lXagQq8Rd
YlV1tTHyID4hrYzRh6vX1fplAGBHINLyLnT6/j++H11h0LOljNugGrfBFqMs7YaTqIH5vmjU4DiN
AvBlMJ4vgy/4MtjEl8Gjxj6+DJ79d+9gN8C2GP+6AZA6gCZ5oYafgYi0BWr4vNhXWvZTPc3jCqCG
e6FGvgw10k6okY5AhJ+OraVsqOHvwHI+FzRpkTEXBKB8YIyY/3vwCAzne2E7e9Ncj+YzYDhWQpZZ
3gnb6ZtGFgLAh8TKyjB4wdjOF8XOM/nxHWxn78A0/ABS+U7YwDuBX54I/Xg2+Hkn8LJthi7HEUcc
ccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHH8
vwvj2ZH/6TrEEUccccQRRxxxxBFHHHHEEUccccQRRxxxxBFHHHHEEUcc/29AMt7HdgFy/je0wHUw
CmVuZHN0cmVhbQplbmRvYmoKMzY4IDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9yCi9Gb250
TmFtZSAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2Ngov
RGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA5MS43OTY4NzUKL0NhcEhlaWdodCAzNTguMzk4NDQK
L0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTA2OS4zMzU5NCAtNDE1LjAzOTA2IDE5NzUuMDk3
NyAxMTc1LjI5Mjk3XQovRm9udEZpbGUyIDM2NyAwIFI+PgplbmRvYmoKMzY5IDAgb2JqCjw8L1R5
cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDM2OCAwIFIKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1
U2Fucy1Cb2xkCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQov
Q0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9T
dXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzNDguMTQ0NTNdIDggWzEwMDEuOTUz
MTMgMCAwIDQ1Ny4wMzEyNSA0NTcuMDMxMjUgMCA4MzcuODkwNjMgMzc5Ljg4MjgxIDAgMzc5Ljg4
MjgxIDM2NS4yMzQzOF0gMTkgMjQgNjk1LjgwMDc4IDM0IFs1ODAuMDc4MTMgMCA3NzMuOTI1Nzgg
NzYyLjIwNzAzIDczMy44ODY3MiA4MzAuMDc4MTMgNjgzLjEwNTQ3IDY4My4xMDU0NyA4MjAuODAw
NzggMCAwIDAgNzc0LjkwMjM0IDYzNy4yMDcwMyA5OTUuMTE3MTkgODM2LjkxNDA2IDg1MC4wOTc2
NiA3MzIuOTEwMTYgODUwLjA5NzY2IDc3MC4wMTk1MyA3MjAuMjE0ODQgNjgyLjEyODkxIDgxMi4w
MTE3MiAwIDExMDMuMDI3MzRdIDY4IFs2NzQuODA0NjkgNzE1LjgyMDMxIDU5Mi43NzM0NCA3MTUu
ODIwMzEgNjc4LjIyMjY2IDQzNS4wNTg1OSA3MTUuODIwMzEgNzExLjkxNDA2IDM0Mi43NzM0NCAw
IDY2NS4wMzkwNiAzNDIuNzczNDQgMTA0MS45OTIxOSA3MTEuOTE0MDYgNjg3LjAxMTcyIDcxNS44
MjAzMSAwIDQ5My4xNjQwNiA1OTUuMjE0ODQgNDc4LjAyNzM0IDcxMS45MTQwNiA2NTEuODU1NDcg
OTIzLjgyODEzIDY0NS4wMTk1MyA2NTEuODU1NDcgNTgyLjAzMTI1XSAzMjI5IFs4MzcuODkwNjNd
IDUwMzcgWzgxMC4wNTg1OSA3NDEuMjEwOTRdXQovRFcgMD4+CmVuZG9iagozNzAgMCBvYmoKPDwv
RmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDM0Mj4+IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5NF
5AeQh4QsEQgSiz5Umg8gZqBIxVjGWfD3FZ40lboAdIZ7uTOMWV4VlRk8Ze9u0jV42g2mdTBPd6eB
3qAfDBGStoP2Dwp3PTaWsLwq6mX2MFamm0iaUso+oB9m7xa6ydrpBlvC3lwLbjA93VzzektYfbf2
G0YwnnKiFG2hIyx/aexrMwJlwbarWjB+8Mvumtd/is/FApWBBXajpxZm22hwjemBpJxzrmhalmWp
CJj23/s9um6d/mpcUEeKppxLrgIdkZJAAilCkhKpDBRlgZLDSvmpUDSVUsiQ+fj66Tfrr7VzMPEc
U46YecFiicUzRotAYo/FC3YQI2F0LLCI9gh7jdEeozLGoD0qY1QmOPEelUmCxSI8DlKRVETZSiLK
VkN55vwxFc6x/tR1+c+N6btzYHw4IWFL634GA89DZCe7utbrB7/dq90KZW5kc3RyZWFtCmVuZG9i
ago0IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNlRm9udCAvQUFBQUFB
K0RlamFWdVNhbnMtQm9sZAovRW5jb2RpbmcgL0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBb
MzY5IDAgUl0KL1RvVW5pY29kZSAzNzAgMCBSPj4KZW5kb2JqCjM3MSAwIG9iago8PC9MZW5ndGgx
IDQ3MTMyCi9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMTI4Mzg+PiBzdHJlYW0KeJztfQl0
VFW67r+nM9V4asg8VFIZCFNCQoAAShkBmdSogAQNBghhUASNgBDpMEhCBJoxATFCVECMihERE8A5
ihBwaIg2DX1tJYpDRNqmHUJl5619KoFAd797+7631l3vrfr+1Dkn51Tt859/73/cuxJAAGCFJUAg
/9Y7UtPvG/SdGQBtAoDxU2dPnvtV6OSxAKgFAKqmzn/IAzOjswCYAoB44dzpsx/oO38WAF4JAM9P
n1w0F2SQAUC83zz9voWFQ0J+zQLIOAOQOXfGtMkFybljbgVAdwNAvxkzpk22bI/0AKABAJAwY/ZD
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
q3cdqBaMOLEDLcRW3tb2MY/xz/wOEF5jfK4cKIDI3NNIjsGKuuYaXjLcdoKJVzSK17xbve7j6saN
JYKZ422nuYMfRE+gFvQcuaujpslqJBckwAifM8koYZrjwiwxim6Os7vGJIrcIF1kB3axaF0sCfLp
qkV/zoEjyiBssxTrOGSypQ7+Oj2dDz6fbj+fnp52VQnzShnTSCBkcUFoKKvprGly2Shr7qmdmpyE
fruqvtlZ43y8W7cZUwO1zlSxjlpygRvC4XafHjkcQpUQm4sqCgnRpDERV/jlYq29z6GQ58BeZg17
I+Rl62YVDjEkuD3PjfWe6Wk+U3tkdeS6yCWRdqM0/48sS9EIZbi9dFSA0xdfqRec/1ZfLyp+nTy+
9pJgGu39tkOmHTz299lChyOFamZFsVOHdUyI4C/AnuDOYjM9p9Iy2KyrhyxYMMYNrowFEHHXFoLx
KAz1/LUrtWBRymLFXavB9LjxP0MC/2hn1T/+jxt5KzwgXQdLcQa8R2KhlsTCDnFe2gen8CrYhs9C
AV4Fp/FeABYKZSwUvmChUMlCoYqFQgELhW0sFNayUNjNQsG4A94rVlP+c7CFYGeL4QirhCIpBY4w
KxyhW+GIlAFFEoUj+G7xaq9kQ+AInQdHpHNiFQOANAaK6InAMVsLR5gLyujZ9lZ2GvaKNuVvxWzo
fw56DoqZCw7QQniAueAB2gIP4E8gVRwzBxzAWfA2zmo/TZ8OHMuNcECcp18Z7z8g3kdGwQHaA+YQ
L/RnDthDD8F10ioYTw/BIHFMM4RX//ehgPCg/xqiT/7ZedE//537/d+CtA+F/0/eP4gggggiiCCC
CCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIL49/GvvqcQ
RBBBBPHfBQWovfqF14j9/zRfQQQRRBBBBBFEEEEEEUQQQQQRRBBBBBFEEEEEEcS/D7YcUpkGqeLv
6P0vzpf9WQplbmRzdHJlYW0KZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRv
cgovRm9udE5hbWUgL0JBQUFBQStEZWphVnVTYW5zCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2
Ci9EZXNjZW50IC0yMzUuODM5ODQKL1N0ZW1WIDQ1Ljg5ODQzOAovQ2FwSGVpZ2h0IDM1OC4zOTg0
NAovSXRhbGljQW5nbGUgMAovRm9udEJCb3ggWy0xMDIwLjUwNzgxIC00NjIuODkwNjMgMTc5My40
NTcgMTIzMi40MjE4OF0KL0ZvbnRGaWxlMiAzNzEgMCBSPj4KZW5kb2JqCjM3MyAwIG9iago8PC9U
eXBlIC9Gb250Ci9Gb250RGVzY3JpcHRvciAzNzIgMCBSCi9CYXNlRm9udCAvQkFBQUFBK0RlamFW
dVNhbnMKL1N1YnR5cGUgL0NJREZvbnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURT
eXN0ZW1JbmZvIDw8L1JlZ2lzdHJ5IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBs
ZW1lbnQgMD4+Ci9XIFswIFs2MDAuMDk3NjYgMCAwIDMxNy44NzEwOV0gOCBbOTUwLjE5NTMxIDc3
OS43ODUxNiAyNzQuOTAyMzQgMzkwLjEzNjcyIDM5MC4xMzY3MiAwIDgzNy44OTA2MyAzMTcuODcx
MDkgMzYwLjgzOTg0IDMxNy44NzEwOSAzMzYuOTE0MDZdIDE5IDI3IDYzNi4yMzA0NyAyOSBbMzM2
LjkxNDA2XSAzNiBbNjg0LjA4MjAzIDY4Ni4wMzUxNiA2OTguMjQyMTkgNzcwLjAxOTUzIDYzMS44
MzU5NCA1NzUuMTk1MzEgNzc0LjkwMjM0IDc1MS45NTMxMyAyOTQuOTIxODggMjk0LjkyMTg4IDY1
NS43NjE3MiA1NTcuMTI4OTEgODYyLjc5Mjk3IDAgNzg3LjEwOTM4IDYwMy4wMjczNCAwIDY5NC44
MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45MzM1OSA2ODQuMDgyMDMgOTg4Ljc2OTUzXSA2
OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYzIDYxNS4yMzQzOCAzNTIu
MDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcuODMyMDMgMjc3LjgzMjAzIDU3OS4xMDE1NiAy
NzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0Ljc2NTYzIDYzNC43NjU2
MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYgNTkxLjc5Njg4IDgxNy44
NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45MDIzNF0gMTE1IFs4MzcuODkwNjNdIDEyMSBb
MzE3Ljg3MTA5XSAxNTMgMzIyOSA4MzcuODkwNjMgNTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSA2
MjkuODgyODFdXQovRFcgMTAwMD4+CmVuZG9iagozNzQgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURl
Y29kZQovTGVuZ3RoIDMzNT4+IHN0cmVhbQp4nF2Sz26DMAzG73mKHNdDRRKgHRJCKjAkDvujsT4A
BcMijYBCeuDtp9hdK+1ArJ/xF3+JExR1WRvtePBh564BxwdtegvrfLUd8AuM2jCpeK87dyNcu6ld
WFDUZbOtDqbaDDNLU86DTxj16uzGn079fIEdC95tD1abkT+di2bHgua6LD8wgXFcsCzjPQwsKF7b
5a2dgAco29c9GKfdtj8XzaPia1uAK2RJbrq5h3VpO7CtGYGlQgiR8bSqqipjYPp//4+kugzdd2ux
Osx4KoQSmSdZIoUnpEOOdEqQjlSZS6KE6IiUEJVIReJ3UUoqdHDrde/8MPqMIlGQgxh3Ei9Iklqr
HJMqIlsCQ0QOQkVJshVVlIz/DuBDrDAZkTymwx28XIa5zLgPXl7lQty8kjt/cX7A96l0V2vBOHwF
OAk/A23g/lCWefEq//0ChyqmRQplbmRzdHJlYW0KZW5kb2JqCjUgMCBvYmoKPDwvVHlwZSAvRm9u
dAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovRW5jb2Rpbmcg
L0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbMzczIDAgUl0KL1RvVW5pY29kZSAzNzQgMCBS
Pj4KZW5kb2JqCnhyZWYKMCAzNzUKMDAwMDAwMDAwMCA2NTUzNSBmIAowMDAwMDAwMDE1IDAwMDAw
IG4gCjAwMDAxMTc4MjAgMDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAwMCBuIAowMDAwMTcwMDkwIDAw
MDAwIG4gCjAwMDAxODQ3NzQgMDAwMDAgbiAKMDAwMDAwMDY5MiAwMDAwMCBuIAowMDAwMDAwMzI0
IDAwMDAwIG4gCjAwMDAwMTI1NjcgMDAwMDAgbiAKMDAwMDExODA4MyAwMDAwMCBuIAowMDAwMDE5
OTE3IDAwMDAwIG4gCjAwMDAwMTk5OTQgMDAwMDAgbiAKMDAwMDAyMDA3MyAwMDAwMCBuIAowMDAw
MDQ4NDUwIDAwMDAwIG4gCjAwMDAwNzM1NTMgMDAwMDAgbiAKMDAwMDA5OTQ5MCAwMDAwMCBuIAow
MDAwMTE4Mzk3IDAwMDAwIG4gCjAwMDAxMTM5ODUgMDAwMDAgbiAKMDAwMDExODYzOSAwMDAwMCBu
IAowMDAwMTU3Mjc2IDAwMDAwIG4gCjAwMDAxNTQ4MTggMDAwMDAgbiAKMDAwMDExODc4NSAwMDAw
MCBuIAowMDAwMTE4NzA4IDAwMDAwIG4gCjAwMDAxMTg5MjcgMDAwMDAgbiAKMDAwMDExODg1MCAw
MDAwMCBuIAowMDAwMTE5MDc3IDAwMDAwIG4gCjAwMDAxMTg5OTkgMDAwMDAgbiAKMDAwMDEyMDA5
OSAwMDAwMCBuIAowMDAwMTE5MzY5IDAwMDAwIG4gCjAwMDAxMTkxNDEgMDAwMDAgbiAKMDAwMDEx
OTIxMyAwMDAwMCBuIAowMDAwMTE5MjkxIDAwMDAwIG4gCjAwMDAxMTk5OTAgMDAwMDAgbiAKMDAw
MDExOTQ1MCAwMDAwMCBuIAowMDAwMTE5NTIyIDAwMDAwIG4gCjAwMDAxMTk2MDAgMDAwMDAgbiAK
MDAwMDExOTY3OCAwMDAwMCBuIAowMDAwMTE5NzU2IDAwMDAwIG4gCjAwMDAxMTk4MzQgMDAwMDAg
biAKMDAwMDExOTkxMiAwMDAwMCBuIAowMDAwMTIwMjg5IDAwMDAwIG4gCjAwMDAxMjAyMTEgMDAw
MDAgbiAKMDAwMDEyMDM1MyAwMDAwMCBuIAowMDAwMTIwNTMwIDAwMDAwIG4gCjAwMDAxMjA0NTIg
MDAwMDAgbiAKMDAwMDEzMDcyMiAwMDAwMCBuIAowMDAwMTIxMzg5IDAwMDAwIG4gCjAwMDAxMjA2
ODcgMDAwMDAgbiAKMDAwMDEyMDYwOSAwMDAwMCBuIAowMDAwMTIwOTQ3IDAwMDAwIG4gCjAwMDAx
MjA4NjkgMDAwMDAgbiAKMDAwMDEyMTIwNyAwMDAwMCBuIAowMDAwMTIxMTI5IDAwMDAwIG4gCjAw
MDAxMjE3MjIgMDAwMDAgbiAKMDAwMDEyMTU0OCAwMDAwMCBuIAowMDAwMTIxNDcwIDAwMDAwIG4g
CjAwMDAxMjI1MDEgMDAwMDAgbiAKMDAwMDEyMTg2NSAwMDAwMCBuIAowMDAwMTIxNzg3IDAwMDAw
IG4gCjAwMDAxMjIxMDMgMDAwMDAgbiAKMDAwMDEyMjAyNSAwMDAwMCBuIAowMDAwMTIyMzQxIDAw
MDAwIG4gCjAwMDAxMjIyNjMgMDAwMDAgbiAKMDAwMDEyMzI5NiAwMDAwMCBuIAowMDAwMTIyNjYw
IDAwMDAwIG4gCjAwMDAxMjI1ODIgMDAwMDAgbiAKMDAwMDEyMjg5OCAwMDAwMCBuIAowMDAwMTIy
ODIwIDAwMDAwIG4gCjAwMDAxMjMxMzYgMDAwMDAgbiAKMDAwMDEyMzA1OCAwMDAwMCBuIAowMDAw
MTI0MDkxIDAwMDAwIG4gCjAwMDAxMjM0NTUgMDAwMDAgbiAKMDAwMDEyMzM3NyAwMDAwMCBuIAow
MDAwMTIzNjkzIDAwMDAwIG4gCjAwMDAxMjM2MTUgMDAwMDAgbiAKMDAwMDEyMzkzMSAwMDAwMCBu
IAowMDAwMTIzODUzIDAwMDAwIG4gCjAwMDAxMjQ4ODYgMDAwMDAgbiAKMDAwMDEyNDI1MCAwMDAw
MCBuIAowMDAwMTI0MTcyIDAwMDAwIG4gCjAwMDAxMjQ0ODggMDAwMDAgbiAKMDAwMDEyNDQxMCAw
MDAwMCBuIAowMDAwMTI0NzI2IDAwMDAwIG4gCjAwMDAxMjQ2NDggMDAwMDAgbiAKMDAwMDEyNTIx
OSAwMDAwMCBuIAowMDAwMTI1MDQ1IDAwMDAwIG4gCjAwMDAxMjQ5NjcgMDAwMDAgbiAKMDAwMDEy
NTk5OCAwMDAwMCBuIAowMDAwMTI1MzYyIDAwMDAwIG4gCjAwMDAxMjUyODQgMDAwMDAgbiAKMDAw
MDEyNTYwMCAwMDAwMCBuIAowMDAwMTI1NTIyIDAwMDAwIG4gCjAwMDAxMjU4MzggMDAwMDAgbiAK
MDAwMDEyNTc2MCAwMDAwMCBuIAowMDAwMTI2Nzk1IDAwMDAwIG4gCjAwMDAxMjYxNTcgMDAwMDAg
biAKMDAwMDEyNjA3OSAwMDAwMCBuIAowMDAwMTI2Mzk1IDAwMDAwIG4gCjAwMDAxMjYzMTcgMDAw
MDAgbiAKMDAwMDEyNjYzNCAwMDAwMCBuIAowMDAwMTI2NTU1IDAwMDAwIG4gCjAwMDAxMjc2MDUg
MDAwMDAgbiAKMDAwMDEyNjk1NiAwMDAwMCBuIAowMDAwMTI2ODc2IDAwMDAwIG4gCjAwMDAxMjcx
OTkgMDAwMDAgbiAKMDAwMDEyNzExOSAwMDAwMCBuIAowMDAwMTI3NDQyIDAwMDAwIG4gCjAwMDAx
MjczNjIgMDAwMDAgbiAKMDAwMDEyNzk0NyAwMDAwMCBuIAowMDAwMTI3NzcwIDAwMDAwIG4gCjAw
MDAxMjc2OTAgMDAwMDAgbiAKMDAwMDEyOTAwOSAwMDAwMCBuIAowMDAwMTI4MDk0IDAwMDAwIG4g
CjAwMDAxMjgwMTQgMDAwMDAgbiAKMDAwMDEyODMzNyAwMDAwMCBuIAowMDAwMTI4MjU3IDAwMDAw
IG4gCjAwMDAxMjg4MjAgMDAwMDAgbiAKMDAwMDEyODUwMCAwMDAwMCBuIAowMDAwMTI4NTgwIDAw
MDAwIG4gCjAwMDAxMjg2NjAgMDAwMDAgbiAKMDAwMDEyODc0MCAwMDAwMCBuIAowMDAwMTI5ODIz
IDAwMDAwIG4gCjAwMDAxMjkxNzQgMDAwMDAgbiAKMDAwMDEyOTA5NCAwMDAwMCBuIAowMDAwMTI5
NDE3IDAwMDAwIG4gCjAwMDAxMjkzMzcgMDAwMDAgbiAKMDAwMDEyOTY2MCAwMDAwMCBuIAowMDAw
MTI5NTgwIDAwMDAwIG4gCjAwMDAxMzA2MzcgMDAwMDAgbiAKMDAwMDEyOTk4OCAwMDAwMCBuIAow
MDAwMTI5OTA4IDAwMDAwIG4gCjAwMDAxMzAyMzEgMDAwMDAgbiAKMDAwMDEzMDE1MSAwMDAwMCBu
IAowMDAwMTMwNDc0IDAwMDAwIG4gCjAwMDAxMzAzOTQgMDAwMDAgbiAKMDAwMDEzMDk3OSAwMDAw
MCBuIAowMDAwMTMwOTAwIDAwMDAwIG4gCjAwMDAxMzExMzkgMDAwMDAgbiAKMDAwMDEzMTA2MCAw
MDAwMCBuIAowMDAwMTMxMjg0IDAwMDAwIG4gCjAwMDAxMzEyMDUgMDAwMDAgbiAKMDAwMDEzMTM1
OCAwMDAwMCBuIAowMDAwMTMxNDM2IDAwMDAwIG4gCjAwMDAxMzE1OTMgMDAwMDAgbiAKMDAwMDEz
MTUxNCAwMDAwMCBuIAowMDAwMTMxNjY3IDAwMDAwIG4gCjAwMDAxMzE3NDUgMDAwMDAgbiAKMDAw
MDEzMTkwNCAwMDAwMCBuIAowMDAwMTMxODI0IDAwMDAwIG4gCjAwMDAxMzE5NzggMDAwMDAgbiAK
MDAwMDEzMjA1NyAwMDAwMCBuIAowMDAwMTMyMjE2IDAwMDAwIG4gCjAwMDAxMzIxMzYgMDAwMDAg
biAKMDAwMDEzMjI5MCAwMDAwMCBuIAowMDAwMTMyMzY5IDAwMDAwIG4gCjAwMDAxMzI1MjggMDAw
MDAgbiAKMDAwMDEzMjQ0OCAwMDAwMCBuIAowMDAwMTMyNjAyIDAwMDAwIG4gCjAwMDAxMzI2ODEg
MDAwMDAgbiAKMDAwMDEzNDA0MCAwMDAwMCBuIAowMDAwMTMyOTk0IDAwMDAwIG4gCjAwMDAxMzI3
NjAgMDAwMDAgbiAKMDAwMDEzMjgzNCAwMDAwMCBuIAowMDAwMTMyOTE0IDAwMDAwIG4gCjAwMDAx
MzMzMTQgMDAwMDAgbiAKMDAwMDEzMzA4MCAwMDAwMCBuIAowMDAwMTMzMTU0IDAwMDAwIG4gCjAw
MDAxMzMyMzQgMDAwMDAgbiAKMDAwMDEzMzYzNCAwMDAwMCBuIAowMDAwMTMzNDAwIDAwMDAwIG4g
CjAwMDAxMzM0NzQgMDAwMDAgbiAKMDAwMDEzMzU1NCAwMDAwMCBuIAowMDAwMTMzOTU0IDAwMDAw
IG4gCjAwMDAxMzM3MjAgMDAwMDAgbiAKMDAwMDEzMzc5NCAwMDAwMCBuIAowMDAwMTMzODc0IDAw
MDAwIG4gCjAwMDAxMzQyNTEgMDAwMDAgbiAKMDAwMDEzNDE3MSAwMDAwMCBuIAowMDAwMTM1NjEy
IDAwMDAwIG4gCjAwMDAxMzQ1NjYgMDAwMDAgbiAKMDAwMDEzNDMzMiAwMDAwMCBuIAowMDAwMTM0
NDA2IDAwMDAwIG4gCjAwMDAxMzQ0ODYgMDAwMDAgbiAKMDAwMDEzNDg4NiAwMDAwMCBuIAowMDAw
MTM0NjUyIDAwMDAwIG4gCjAwMDAxMzQ3MjYgMDAwMDAgbiAKMDAwMDEzNDgwNiAwMDAwMCBuIAow
MDAwMTM1MjA2IDAwMDAwIG4gCjAwMDAxMzQ5NzIgMDAwMDAgbiAKMDAwMDEzNTA0NiAwMDAwMCBu
IAowMDAwMTM1MTI2IDAwMDAwIG4gCjAwMDAxMzU1MjYgMDAwMDAgbiAKMDAwMDEzNTI5MiAwMDAw
MCBuIAowMDAwMTM1MzY2IDAwMDAwIG4gCjAwMDAxMzU0NDYgMDAwMDAgbiAKMDAwMDEzNTgyMyAw
MDAwMCBuIAowMDAwMTM1NzQzIDAwMDAwIG4gCjAwMDAxMzU5ODQgMDAwMDAgbiAKMDAwMDEzNTkw
NCAwMDAwMCBuIAowMDAwMTM2MzcwIDAwMDAwIG4gCjAwMDAxMzYwNTAgMDAwMDAgbiAKMDAwMDEz
NjI4NyAwMDAwMCBuIAowMDAwMTM2MTI3IDAwMDAwIG4gCjAwMDAxMzYyMDcgMDAwMDAgbiAKMDAw
MDEzNjc3MSAwMDAwMCBuIAowMDAwMTM2NDUxIDAwMDAwIG4gCjAwMDAxMzY2ODggMDAwMDAgbiAK
MDAwMDEzNjUyOCAwMDAwMCBuIAowMDAwMTM2NjA4IDAwMDAwIG4gCjAwMDAxMzcxNzIgMDAwMDAg
biAKMDAwMDEzNjg1MiAwMDAwMCBuIAowMDAwMTM3MDg5IDAwMDAwIG4gCjAwMDAxMzY5MjkgMDAw
MDAgbiAKMDAwMDEzNzAwOSAwMDAwMCBuIAowMDAwMTM3MzMzIDAwMDAwIG4gCjAwMDAxMzcyNTMg
MDAwMDAgbiAKMDAwMDEzNzQ4MCAwMDAwMCBuIAowMDAwMTM3Mzk5IDAwMDAwIG4gCjAwMDAxMzc2
NDMgMDAwMDAgbiAKMDAwMDEzNzU2MiAwMDAwMCBuIAowMDAwMTU0MjI2IDAwMDAwIG4gCjAwMDAx
NDAxMTIgMDAwMDAgbiAKMDAwMDEzNzc5MCAwMDAwMCBuIAowMDAwMTM3NzA5IDAwMDAwIG4gCjAw
MDAxMzgwNTcgMDAwMDAgbiAKMDAwMDEzNzk3NiAwMDAwMCBuIAowMDAwMTM4MzI0IDAwMDAwIG4g
CjAwMDAxMzgyNDMgMDAwMDAgbiAKMDAwMDEzODU5MSAwMDAwMCBuIAowMDAwMTM4NTEwIDAwMDAw
IG4gCjAwMDAxMzg4NTggMDAwMDAgbiAKMDAwMDEzODc3NyAwMDAwMCBuIAowMDAwMTM5MTI1IDAw
MDAwIG4gCjAwMDAxMzkwNDQgMDAwMDAgbiAKMDAwMDEzOTM5MiAwMDAwMCBuIAowMDAwMTM5MzEx
IDAwMDAwIG4gCjAwMDAxMzk2NTkgMDAwMDAgbiAKMDAwMDEzOTU3OCAwMDAwMCBuIAowMDAwMTM5
OTI2IDAwMDAwIG4gCjAwMDAxMzk4NDUgMDAwMDAgbiAKMDAwMDE0MjQ0MiAwMDAwMCBuIAowMDAw
MTQwMzI3IDAwMDAwIG4gCjAwMDAxNDAyNDYgMDAwMDAgbiAKMDAwMDE0MDU3MSAwMDAwMCBuIAow
MDAwMTQwNDkwIDAwMDAwIG4gCjAwMDAxNDA4MTUgMDAwMDAgbiAKMDAwMDE0MDczNCAwMDAwMCBu
IAowMDAwMTQxMDU5IDAwMDAwIG4gCjAwMDAxNDA5NzggMDAwMDAgbiAKMDAwMDE0MTMwMyAwMDAw
MCBuIAowMDAwMTQxMjIyIDAwMDAwIG4gCjAwMDAxNDE1NDcgMDAwMDAgbiAKMDAwMDE0MTQ2NiAw
MDAwMCBuIAowMDAwMTQxNzkxIDAwMDAwIG4gCjAwMDAxNDE3MTAgMDAwMDAgbiAKMDAwMDE0MjAz
NSAwMDAwMCBuIAowMDAwMTQxOTU0IDAwMDAwIG4gCjAwMDAxNDIyNzkgMDAwMDAgbiAKMDAwMDE0
MjE5OCAwMDAwMCBuIAowMDAwMTQ0NzcyIDAwMDAwIG4gCjAwMDAxNDI2NTcgMDAwMDAgbiAKMDAw
MDE0MjU3NiAwMDAwMCBuIAowMDAwMTQyOTAxIDAwMDAwIG4gCjAwMDAxNDI4MjAgMDAwMDAgbiAK
MDAwMDE0MzE0NSAwMDAwMCBuIAowMDAwMTQzMDY0IDAwMDAwIG4gCjAwMDAxNDMzODkgMDAwMDAg
biAKMDAwMDE0MzMwOCAwMDAwMCBuIAowMDAwMTQzNjMzIDAwMDAwIG4gCjAwMDAxNDM1NTIgMDAw
MDAgbiAKMDAwMDE0Mzg3NyAwMDAwMCBuIAowMDAwMTQzNzk2IDAwMDAwIG4gCjAwMDAxNDQxMjEg
MDAwMDAgbiAKMDAwMDE0NDA0MCAwMDAwMCBuIAowMDAwMTQ0MzY1IDAwMDAwIG4gCjAwMDAxNDQy
ODQgMDAwMDAgbiAKMDAwMDE0NDYwOSAwMDAwMCBuIAowMDAwMTQ0NTI4IDAwMDAwIG4gCjAwMDAx
NDcxMDIgMDAwMDAgbiAKMDAwMDE0NDk4NyAwMDAwMCBuIAowMDAwMTQ0OTA2IDAwMDAwIG4gCjAw
MDAxNDUyMzEgMDAwMDAgbiAKMDAwMDE0NTE1MCAwMDAwMCBuIAowMDAwMTQ1NDc1IDAwMDAwIG4g
CjAwMDAxNDUzOTQgMDAwMDAgbiAKMDAwMDE0NTcxOSAwMDAwMCBuIAowMDAwMTQ1NjM4IDAwMDAw
IG4gCjAwMDAxNDU5NjMgMDAwMDAgbiAKMDAwMDE0NTg4MiAwMDAwMCBuIAowMDAwMTQ2MjA3IDAw
MDAwIG4gCjAwMDAxNDYxMjYgMDAwMDAgbiAKMDAwMDE0NjQ1MSAwMDAwMCBuIAowMDAwMTQ2Mzcw
IDAwMDAwIG4gCjAwMDAxNDY2OTUgMDAwMDAgbiAKMDAwMDE0NjYxNCAwMDAwMCBuIAowMDAwMTQ2
OTM5IDAwMDAwIG4gCjAwMDAxNDY4NTggMDAwMDAgbiAKMDAwMDE0OTQzMiAwMDAwMCBuIAowMDAw
MTQ3MzE3IDAwMDAwIG4gCjAwMDAxNDcyMzYgMDAwMDAgbiAKMDAwMDE0NzU2MSAwMDAwMCBuIAow
MDAwMTQ3NDgwIDAwMDAwIG4gCjAwMDAxNDc4MDUgMDAwMDAgbiAKMDAwMDE0NzcyNCAwMDAwMCBu
IAowMDAwMTQ4MDQ5IDAwMDAwIG4gCjAwMDAxNDc5NjggMDAwMDAgbiAKMDAwMDE0ODI5MyAwMDAw
MCBuIAowMDAwMTQ4MjEyIDAwMDAwIG4gCjAwMDAxNDg1MzcgMDAwMDAgbiAKMDAwMDE0ODQ1NiAw
MDAwMCBuIAowMDAwMTQ4NzgxIDAwMDAwIG4gCjAwMDAxNDg3MDAgMDAwMDAgbiAKMDAwMDE0OTAy
NSAwMDAwMCBuIAowMDAwMTQ4OTQ0IDAwMDAwIG4gCjAwMDAxNDkyNjkgMDAwMDAgbiAKMDAwMDE0
OTE4OCAwMDAwMCBuIAowMDAwMTUxNzYyIDAwMDAwIG4gCjAwMDAxNDk2NDcgMDAwMDAgbiAKMDAw
MDE0OTU2NiAwMDAwMCBuIAowMDAwMTQ5ODkxIDAwMDAwIG4gCjAwMDAxNDk4MTAgMDAwMDAgbiAK
MDAwMDE1MDEzNSAwMDAwMCBuIAowMDAwMTUwMDU0IDAwMDAwIG4gCjAwMDAxNTAzNzkgMDAwMDAg
biAKMDAwMDE1MDI5OCAwMDAwMCBuIAowMDAwMTUwNjIzIDAwMDAwIG4gCjAwMDAxNTA1NDIgMDAw
MDAgbiAKMDAwMDE1MDg2NyAwMDAwMCBuIAowMDAwMTUwNzg2IDAwMDAwIG4gCjAwMDAxNTExMTEg
MDAwMDAgbiAKMDAwMDE1MTAzMCAwMDAwMCBuIAowMDAwMTUxMzU1IDAwMDAwIG4gCjAwMDAxNTEy
NzQgMDAwMDAgbiAKMDAwMDE1MTU5OSAwMDAwMCBuIAowMDAwMTUxNTE4IDAwMDAwIG4gCjAwMDAx
NTQwOTIgMDAwMDAgbiAKMDAwMDE1MTk3NyAwMDAwMCBuIAowMDAwMTUxODk2IDAwMDAwIG4gCjAw
MDAxNTIyMjEgMDAwMDAgbiAKMDAwMDE1MjE0MCAwMDAwMCBuIAowMDAwMTUyNDY1IDAwMDAwIG4g
CjAwMDAxNTIzODQgMDAwMDAgbiAKMDAwMDE1MjcwOSAwMDAwMCBuIAowMDAwMTUyNjI4IDAwMDAw
IG4gCjAwMDAxNTI5NTMgMDAwMDAgbiAKMDAwMDE1Mjg3MiAwMDAwMCBuIAowMDAwMTUzMTk3IDAw
MDAwIG4gCjAwMDAxNTMxMTYgMDAwMDAgbiAKMDAwMDE1MzQ0MSAwMDAwMCBuIAowMDAwMTUzMzYw
IDAwMDAwIG4gCjAwMDAxNTM2ODUgMDAwMDAgbiAKMDAwMDE1MzYwNCAwMDAwMCBuIAowMDAwMTUz
OTI5IDAwMDAwIG4gCjAwMDAxNTM4NDggMDAwMDAgbiAKMDAwMDE1NDQ0MSAwMDAwMCBuIAowMDAw
MTU0MzYwIDAwMDAwIG4gCjAwMDAxNTQ2MDUgMDAwMDAgbiAKMDAwMDE1NDUyNCAwMDAwMCBuIAow
MDAwMTU0NzUyIDAwMDAwIG4gCjAwMDAxNTQ2NzEgMDAwMDAgbiAKMDAwMDE1NTIwNyAwMDAwMCBu
IAowMDAwMTU1Njg1IDAwMDAwIG4gCjAwMDAxNTYxNjAgMDAwMDAgbiAKMDAwMDE1NjgxOSAwMDAw
MCBuIAowMDAwMTU2ODk2IDAwMDAwIG4gCjAwMDAxNTcyMzkgMDAwMDAgbiAKMDAwMDE1NzM4NSAw
MDAwMCBuIAowMDAwMTU3NTgyIDAwMDAwIG4gCjAwMDAxNjg1NjcgMDAwMDAgbiAKMDAwMDE2ODgx
OSAwMDAwMCBuIAowMDAwMTY5Njc2IDAwMDAwIG4gCjAwMDAxNzAyMzkgMDAwMDAgbiAKMDAwMDE4
MzE2NiAwMDAwMCBuIAowMDAwMTgzNDEyIDAwMDAwIG4gCjAwMDAxODQzNjcgMDAwMDAgbiAKdHJh
aWxlcgo8PC9TaXplIDM3NQovUm9vdCAzNjYgMCBSCi9JbmZvIDEgMCBSPj4Kc3RhcnR4cmVmCjE4
NDkxOAolJUVPRgo=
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
