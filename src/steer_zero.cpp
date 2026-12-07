#include "steer_zero.h"
#include <math.h>

void SteerZero::reset() {
    *this = SteerZero();
}

void SteerZero::onLeft(uint32_t ms, float v)  { _l = v; _lMs = ms; _hasL = true; }
void SteerZero::onRight(uint32_t ms, float v) { _r = v; _rMs = ms; _hasR = true; }

void SteerZero::poll(uint32_t ms) {
    if (_hasS && ms - _sMs > SILENCE_MS) reset();
}

bool SteerZero::qualifies(uint32_t ms) const {
    if (!_hasS || !_hasL || !_hasR) return false;
    if (ms - _sMs >= FRESH_MS || ms - _lMs >= FRESH_MS || ms - _rMs >= FRESH_MS) return false;
    float mean = 0.5f * (_l + _r);
    if (!(mean >= MIN_SPEED_MS)) return false;
    if (!(fabsf(_l - _r) <= MAX_DIFF_FRAC * mean)) return false;
    return ms - _steadySince >= STEADY_MS;    // spread is <= MAX_STEER_MOVE by construction
}

void SteerZero::onSteer(uint32_t ms, float deg) {
    poll(ms);
    uint32_t prev = _sMs;
    bool     had  = _hasS;

    if (!_hasS) { _lo = _hi = deg; _steadySince = ms; }
    if (deg < _lo) _lo = deg;
    if (deg > _hi) _hi = deg;
    if (_hi - _lo > MAX_STEER_MOVE) { _lo = _hi = deg; _steadySince = ms; }
    _sMs  = ms;
    _hasS = true;

    if (!qualifies(ms)) return;
    if (had) {
        uint32_t dt = ms - prev;
        _qualMs += dt < FRESH_MS ? dt : FRESH_MS;   // a gap never counts as straight time
    }
    if (_n < EMA_N) _n++;
    _offset += (deg - _offset) / (float)_n;          // mean, then slow EMA
}
