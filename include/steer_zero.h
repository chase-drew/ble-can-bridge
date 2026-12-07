#ifndef STEER_ZERO_H
#define STEER_ZERO_H

#include <stdint.h>

// =============================================================================
// Steering-angle auto-zero
// =============================================================================
// The ND2 steering angle sensor is RELATIVE: it reads 0 wherever the wheel sat
// when the car started. When both front wheels turn at the same speed the car
// is going straight, so the angle read then is the offset to subtract.
//
// A steering sample QUALIFIES as "straight" when ALL hold:
//   * mean front wheel speed >= MIN_SPEED_MS
//   * |left - right| / mean  <= MAX_DIFF_FRAC
//   * steering has moved <= MAX_STEER_MOVE deg over the last >= STEADY_MS
//   * steering, left and right were all updated < FRESH_MS ago
// offset = running mean of qualifying steering samples, turning into a slow EMA
// (1/EMA_N per sample) once EMA_N samples are in, so it keeps refining over a
// session. learned() after LEARN_MS of cumulative qualifying time; before that
// the caller must leave the angle untouched. Forgotten on reset() and when
// steering goes silent for > SILENCE_MS (car restarted with the bridge powered
// -> the sensor re-zeroed). Never persisted: the zero changes every ignition.
//
// ponytail: assumes FL and FR tires have equal rolling diameter. A 0.3 %
// mismatch reads as a gentle turn and biases the zero by a few degrees of
// steering wheel; road crown / camber pulls the "straight" angle the same way.
// Upgrade path: learn the FL/FR ratio from long straight runs and compare
// against that instead of 1.0.
//
// Pure C++, no Arduino: unit-tests natively, safe on the CAN hot path.
// =============================================================================

// Profile config: which channels (by name) feed the estimator.
//   off            -> disabled by the owner ("steerZero": false)
//   steer[0]=='\0' -> the default binding: channels named Steering, WheelFL and
//                     WheelFR, if the profile has them ("steerZero" absent)
//   names set      -> that binding ("steerZero": {"steer","left","right"})
struct SteerZeroConfig {
    char steer[24];
    char left[24];
    char right[24];
    bool off;
};
#define STEER_ZERO_DEF_STEER "Steering"
#define STEER_ZERO_DEF_LEFT  "WheelFL"
#define STEER_ZERO_DEF_RIGHT "WheelFR"

class SteerZero {
public:
    static constexpr float MIN_SPEED_MS   = 10.0f;    // m/s, mean of FL/FR
    static constexpr float MAX_DIFF_FRAC  = 0.003f;   // |FL-FR| / mean
    static constexpr float MAX_STEER_MOVE = 2.0f;     // deg spread over STEADY_MS
    static const uint32_t  STEADY_MS      = 1000;
    static const uint32_t  FRESH_MS       = 200;
    static const uint32_t  LEARN_MS       = 3000;
    static const uint32_t  SILENCE_MS     = 2000;
    static const uint32_t  EMA_N          = 3000;     // samples; ~30 s at 100 Hz

    void reset();
    void onLeft(uint32_t ms, float v);
    void onRight(uint32_t ms, float v);
    // Raw (uncorrected) steering angle in deg. Updates the estimate.
    void onSteer(uint32_t ms, float deg);
    // Forget everything if steering has been silent > SILENCE_MS.
    void poll(uint32_t ms);

    bool     qualifies(uint32_t ms) const;
    bool     learned()     const { return _qualMs >= LEARN_MS; }
    float    offsetDeg()   const { return _offset; }
    uint32_t qualifiedMs() const { return _qualMs; }

private:
    bool     _hasS = false, _hasL = false, _hasR = false;
    uint32_t _sMs = 0, _lMs = 0, _rMs = 0;
    float    _l = 0, _r = 0;
    float    _lo = 0, _hi = 0;        // steering spread since _steadySince
    uint32_t _steadySince = 0;
    uint32_t _qualMs = 0;
    uint32_t _n = 0;
    float    _offset = 0;
};

#endif // STEER_ZERO_H
