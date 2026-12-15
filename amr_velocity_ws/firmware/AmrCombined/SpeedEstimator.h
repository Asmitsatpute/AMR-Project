#pragma once
#include <stdint.h>

// A-edge timestamps only. Direction comes from B; this does not change x1 decoding.
struct EncoderTiming {
  uint32_t lastUs,periodUs;
  int8_t direction;
  bool seen,periodValid;
};

inline void resetEncoderTiming(volatile EncoderTiming &t) {
  t.lastUs=0;t.periodUs=0;t.direction=0;t.seen=false;t.periodValid=false;
}

// Called from ISR. No filtering, serial I/O or floating point in the ISR.
inline void recordEncoderEdge(volatile EncoderTiming &t,uint32_t nowUs,int8_t direction) {
  const uint32_t period=nowUs-t.lastUs;
  t.periodValid=t.seen&&t.direction==direction&&period>0;
  t.periodUs=t.periodValid?period:0;
  t.direction=direction;t.lastUs=nowUs;t.seen=true;
}

// Caller must disable interrupts while obtaining a coherent snapshot.
inline EncoderTiming snapshotEncoderTiming(const volatile EncoderTiming &t) {
  return {t.lastUs,t.periodUs,t.direction,t.seen,t.periodValid};
}

struct SpeedEstimatorConfig {
  uint32_t filterMs=100,zeroMinMs=500;
  uint16_t windowEnter=20,windowExit=12; // Edges per equivalent 200 ms.
};

class HybridSpeedEstimator {
 public:
  void reset() { filtered_=0.0;raw_=0.0;window_=false;expired_=true;initialized_=false; }

  double update(const EncoderTiming &edge,uint32_t newEdges,int64_t signedTicks,
                double elapsedSeconds,uint32_t nowUs,
                const SpeedEstimatorConfig &config=SpeedEstimatorConfig{}) {
    constexpr double radiansPerTick=6.283185307179586/96.0;
    if(elapsedSeconds<=0.0||!edge.seen) { expire();return 0.0; }
    if(newEdges>0)expired_=false;
    // Stay expired until a NEW edge: prevents stale timestamps becoming fresh
    // again when micros() wraps after roughly 71 minutes.
    if(expired_) { expire();return 0.0; }

    // Adaptive zero timeout: at least 0.5 s, at most 1 s. Extremely slow motion
    // with longer pulse gaps cannot be resolved continuously under this rule.
    uint32_t zeroAfter=config.zeroMinMs*1000;
    if(edge.periodValid) {
      uint64_t adaptive=(uint64_t)edge.periodUs*3;
      if(adaptive>1000000)adaptive=1000000;
      if(adaptive>zeroAfter)zeroAfter=(uint32_t)adaptive;
    }
    const uint32_t age=nowUs-edge.lastUs;
    if(age>=zeroAfter) { expire();return 0.0; }

    // Normalize threshold to a 200 ms window so changing the sample interval
    // does not silently change the speed at which the estimator switches.
    const double equivalentEdges=newEdges*0.2/elapsedSeconds;
    if(window_) { if(equivalentEdges<config.windowExit)window_=false; }
    else if(equivalentEdges>=config.windowEnter)window_=true;
    const double counted=signedTicks*radiansPerTick/elapsedSeconds;
    if(window_||!edge.periodValid)raw_=counted;
    else {
      // If an expected edge is late, bound the estimate by elapsed edge age
      // instead of holding the previous high speed until the zero timeout.
      const uint32_t interval=age>edge.periodUs?age:edge.periodUs;
      raw_=edge.direction*radiansPerTick*1000000.0/interval;
    }

    // 100 ms first-order filter. Zero timeout and direction reversals bypass
    // stale filter state; no long positive tail after a detected reverse.
    const bool reversed=(raw_>0.0&&filtered_<0.0)||(raw_<0.0&&filtered_>0.0);
    if(!initialized_||reversed)filtered_=raw_;
    else {
      const double alpha=elapsedSeconds/(config.filterMs/1000.0+elapsedSeconds);
      filtered_+=alpha*(raw_-filtered_);
    }
    initialized_=true;
    return filtered_;
  }

  double raw() const { return raw_; }
  bool usingWindow() const { return window_; }
 private:
  void expire() { filtered_=0.0;raw_=0.0;window_=false;expired_=true;initialized_=false; }
  double filtered_=0.0,raw_=0.0;
  bool window_=false,expired_=true,initialized_=false;
};
