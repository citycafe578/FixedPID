#include <stdint.h>
#include "FixedPID.h"

// Range protection
// ----------------
// Any int32 target/input/gain, any uint32 dt and any valid frequency are
// accepted. Every intermediate product that could leave the int64 range goes
// through satAdd()/satMul(), which saturate instead of overflowing, so there is
// no undefined behavior. Valid updates stay inside the output limits.
// Results are exact whenever the intermediate values fit in int64.

namespace {

const int64_t INTEGRAL_DIV = TIME_SCALE * PID_SCALE;
const int64_t TIME_PER_SCALE = TIME_SCALE / PID_SCALE;   // 1000, exact
const int     FRACTION_BITS = 20;
const int64_t FRACTION_ONE  = 1LL << FRACTION_BITS;
const int64_t FILTER_LIMIT  = INT64_MAX / PID_SCALE;
const int64_t CARRY_LIMIT   = 1LL << 40;
const int64_t MUL1000_LIMIT = INT64_MAX / TIME_PER_SCALE; // |num| below this: num * 1000 fits

// True when v is inside the int32 range. Two such values always multiply inside int64.
inline bool fitsInt32(int64_t v){
    return (uint64_t)v + 0x80000000ULL <= 0xFFFFFFFFULL;
}

inline int64_t satAdd(int64_t a, int64_t b){
    int64_t r;
    if(__builtin_add_overflow(a, b, &r)){
        return b > 0 ? INT64_MAX : INT64_MIN;
    }
    return r;
}

inline int64_t satMul(int64_t a, int64_t b){
    if(fitsInt32(a) && fitsInt32(b)){
        return a * b;                            // common case: no overflow check needed
    }
    int64_t r;
    if(__builtin_mul_overflow(a, b, &r)){
        return ((a < 0) != (b < 0)) ? INT64_MIN : INT64_MAX;
    }
    return r;
}

inline int64_t clamp64(int64_t v, int64_t lo, int64_t hi){
    if(v > hi){
        return hi;
    }
    if(v < lo){
        return lo;
    }
    return v;
}

// num / den with an exact remainder carried to the next call (constant denominator).
// When the quotient is far beyond any int32 output the remainder is meaningless
// and is dropped (the variable-dt helper below does the same, so both stay identical).
inline int64_t divCarry(int64_t num, int64_t den, int64_t& rem){
    int64_t q = num / den;
    if(q > CARRY_LIMIT || q < -CARRY_LIMIT){
        rem = 0;
        return q;
    }
    if(rem == 0){
        rem = num - q * den;                     // no carried remainder: one division is enough
        return q;
    }
    num = satAdd(num, rem);                      // num may already be saturated
    q = num / den;
    rem = num - q * den;
    return q;
}

// num * 1000 / den for den > 0, exact (no overflow of the multiplication).
// 64-bit division is a libgcc software routine on the ESP32 (no hardware divider
// for it), but 32-bit division is a single instruction. These helpers divide
// |x| by a constant below 2^21 using only 32-bit divides, then restore the sign,
// which is exactly C's truncation toward zero.
inline uint64_t udivSmall(uint64_t u, uint32_t d){
    if((u >> 32) == 0){
        return (uint32_t)u / d;                       // whole value fits: one divide
    }
    uint32_t hi = (uint32_t)(u >> 32);
    uint32_t lo = (uint32_t)u;
    uint32_t q  = hi / d;
    uint32_t r  = hi - q * d;                         // r < d < 2^21
    uint64_t result = (uint64_t)q << 32;

    uint32_t t, c;
    t = (r << 11) | (lo >> 21);  c = t / d; r = t - c * d; result += (uint64_t)c << 21;
    t = (r << 11) | ((lo >> 10) & 0x7FFu); c = t / d; r = t - c * d; result += (uint64_t)c << 10;
    t = (r << 10) | (lo & 0x3FFu); c = t / d; result += c;
    return result;
}

// x / 1000
inline int64_t div1000(int64_t x){
    if(x >= 0){
        return (int64_t)udivSmall((uint64_t)x, 1000u);
    }
    return -(int64_t)udivSmall(0 - (uint64_t)x, 1000u);
}

// x / 1e9  (= x >> 9, then / 5^9; the shift of |x| keeps truncation exact)
inline int64_t div1e9(int64_t x){
    if(x >= 0){
        return (int64_t)udivSmall(((uint64_t)x) >> 9, 1953125u);
    }
    return -(int64_t)udivSmall((0 - (uint64_t)x) >> 9, 1953125u);
}

inline int64_t mulDiv1000(int64_t num, int64_t den){
    if(num < MUL1000_LIMIT && num > -MUL1000_LIMIT){
        int64_t scaled = num * TIME_PER_SCALE;
        if(den > 0 && fitsInt32(scaled)){               // small values: hardware divide
            if(scaled >= 0){
                return (uint32_t)scaled / (uint32_t)den;
            }
            return -(int64_t)((uint32_t)(-scaled) / (uint32_t)den);
        }
        return scaled / den;
    }
    int64_t q = num / den;
    int64_t r = num % den;                       // |r| < den <= 2^32
    return satAdd(satMul(q, TIME_PER_SCALE), (r * TIME_PER_SCALE) / den);
}

// Split the scaled slope into whole units and a signed Q20 fraction.
inline int64_t splitSlope(int64_t num, int64_t den, int64_t& fraction){
    int64_t whole;
    int64_t remainder;
    if(num < MUL1000_LIMIT && num > -MUL1000_LIMIT){
        const int64_t scaled = num * TIME_PER_SCALE;
        whole = scaled / den;
        remainder = scaled - whole * den;
    }else{
        const int64_t q = num / den;
        const int64_t scaledRemainder = (num % den) * TIME_PER_SCALE;
        whole = satAdd(satMul(q, TIME_PER_SCALE), scaledRemainder / den);
        remainder = scaledRemainder % den;
    }
    fraction = (remainder * FRACTION_ONE) / den;
    return whole;
}

inline int64_t carrySlope(int64_t whole, int64_t fraction, int64_t& carry){
    if(whole > CARRY_LIMIT || whole < -CARRY_LIMIT){
        carry = 0;
        return whole;
    }
    if(fraction == 0 && carry == 0){
        return whole;
    }
    const int64_t total = whole * FRACTION_ONE + fraction + carry;
    carry = total % FRACTION_ONE;
    return total / FRACTION_ONE;
}

inline int64_t mulDiv1000Carry(int64_t num, int64_t den, int64_t& carry){
    int64_t fraction;
    const int64_t whole = splitSlope(num, den, fraction);
    return carrySlope(whole, fraction, carry);
}

}

FixedPID::FixedPID(){
    kp = 0;
    ki = 0;
    kd = 0;

    outputMin = INT32_MIN;
    outputMax = INT32_MAX;

    integralMin = INT32_MIN;
    integralMax = INT32_MAX;

    errorDeadband = 0;
    errIntegralThreshold = INT32_MAX;

    dt_us = 0;
    hz = 0;
    dtRemainder = 0;
    integralMulLimit = INT64_MAX;
    derivativeScale = 0;
    alpha = PID_SCALE;

    previousError = 0;
    derivativeOnMeasurement = false;
    hasInput = false;
    previousInput = 0;
    previousPreviousInput = 0;
    integral = 0;
    previousVelocityDt = 0;
    previousPreviousError = 0;
    velocityOutput = 0;
    previousFilteredD = 0;
    integralFracRemainder = 0;
    velocityIntegralRemainder = 0;
    fixedVelocityIntegralRemainder = 0;
    velocityPRemainder = 0;
    velocityDRemainder = 0;
    velocityDFraction = 0;
}

void FixedPID::setTunings(int32_t kp, int32_t ki, int32_t kd){
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    integralMulLimit = (ki == 0) ? INT64_MAX
                                 : INT64_MAX / (ki < 0 ? -(int64_t)ki : (int64_t)ki);
    if(hz != 0){
        derivativeScale = (int64_t)kd * (int64_t)hz;
    }
}

namespace {

int32_t gainFromFloat(float g, bool& ok){
    if(g != g){
        ok = false;
        return 0;
    }
    double x = (double)g * (double)PID_SCALE;
    if(x >= 2147483647.0){
        ok = (x == 2147483647.0);
        return INT32_MAX;
    }
    if(x <= -2147483648.0){
        ok = (x == -2147483648.0);
        return INT32_MIN;
    }
    return (int32_t)(x >= 0.0 ? x + 0.5 : x - 0.5);
}

}

bool FixedPID::setTuningsFloat(float kp, float ki, float kd){
    bool ok = true;
    int32_t ikp = gainFromFloat(kp, ok);
    int32_t iki = gainFromFloat(ki, ok);
    int32_t ikd = gainFromFloat(kd, ok);
    setTunings(ikp, iki, ikd);
    return ok;
}

void FixedPID::setDerivativeOnMeasurement(bool enable){
    derivativeOnMeasurement = enable;
    hasInput = false;
    previousVelocityDt = 0;
}

void FixedPID::measurementChange(int64_t input, int64_t& change, int64_t& secondChange){
    if(!hasInput){
        previousInput = input;
        previousPreviousInput = input;
        hasInput = true;
    }
    change = previousInput - input;                                  // 33-bit, fits
    secondChange = change + (previousInput - previousPreviousInput);
    previousPreviousInput = previousInput;
    previousInput = input;
}

void FixedPID::setExternalSaturation(bool positive, bool negative){
    this->positive = positive;
    this->negative = negative;
}

void FixedPID::setOutputLimits(int32_t min, int32_t max){
    if(min > max){
        int32_t t = min;
        min = max;
        max = t;
    }
    outputMin = min;
    outputMax = max;
}

void FixedPID::setIntegralLimits(int32_t min, int32_t max){
    if(min > max){
        int32_t t = min;
        min = max;
        max = t;
    }
    integralMin = min;
    integralMax = max;
}

bool FixedPID::setFrequency(uint32_t hz){
    integralFracRemainder = 0;
    if(hz != this->hz){
        fixedVelocityIntegralRemainder = 0;
    }

    if(hz == 0 || hz > 1000000UL){
        dt_us = 0;
        this->hz = 0;
        derivativeScale = 0;
        dtRemainder = 0;
        return false;
    }

    this->hz = hz;
    dt_us = 1000000UL / hz;
    dtRemainder = (int64_t)(1000000UL % hz);
    derivativeScale = (int64_t)kd * (int64_t)hz;
    return true;
}

void FixedPID::setErrorDeadband(uint32_t edb){
    errorDeadband = edb;
}

void FixedPID::setErrorIntegralThreshold(int32_t eit){
    errIntegralThreshold = eit;
}

void FixedPID::setDerivativeFilter(uint32_t alpha){
    this->alpha = alpha > PID_SCALE ? PID_SCALE : alpha;
}

int64_t FixedPID::filterDerivative(int64_t rawD){
    if(alpha == PID_SCALE){
        return rawD;
    }

    // Keep alpha * rawD inside int64 (alpha <= PID_SCALE).
    rawD = clamp64(rawD, -FILTER_LIMIT, FILTER_LIMIT);

    int64_t filteredD = div1000(
        (int64_t)alpha * rawD +
        (PID_SCALE - (int64_t)alpha) * previousFilteredD);

    previousFilteredD = filteredD;
    return filteredD;
}

int64_t FixedPID::applyDeadband(int64_t error) const{
    if(error <= (int64_t)errorDeadband && error >= -(int64_t)errorDeadband){
        return 0;
    }
    return error;
}

bool FixedPID::withinIntegralThreshold(int64_t error) const{
    return error <= (int64_t)errIntegralThreshold && error >= -(int64_t)errIntegralThreshold;
}

void FixedPID::reset(){
    hasInput = false;
    previousInput = 0;
    previousPreviousInput = 0;
    integral = 0;
    previousError = 0;
    previousVelocityDt = 0;
    previousPreviousError = 0;
    velocityOutput = 0;
    previousFilteredD = 0;
    integralFracRemainder = 0;
    velocityIntegralRemainder = 0;
    fixedVelocityIntegralRemainder = 0;
    velocityPRemainder = 0;
    velocityDRemainder = 0;
    velocityDFraction = 0;
}

int32_t FixedPID::finishPosition(int64_t error, int64_t newIntegral, int64_t newIntegralFrac, int64_t D){
    // |kp| <= 2^31 and |error| < 2^32, so this product always fits in int64.
    int64_t P = div1000((int64_t)kp * error);

    const auto integralContribution = [this](int64_t state) -> int64_t{
        int64_t prod = (state < integralMulLimit && state > -integralMulLimit)
                           ? (int64_t)ki * state
                           : satMul((int64_t)ki, state);
        return div1e9(prod);
    };

    int64_t I = 0;

    if(ki != 0){
        I = integralContribution(newIntegral);

        if(I > (int64_t)integralMax){
            I = integralMax;
            newIntegralFrac = 0;
            newIntegral = (int64_t)integralMax * INTEGRAL_DIV / (int64_t)ki;
        }else if(I < (int64_t)integralMin){
            I = integralMin;
            newIntegralFrac = 0;
            newIntegral = (int64_t)integralMin * INTEGRAL_DIV / (int64_t)ki;
        }
    }

    const bool integralIncreased = newIntegral > integral ||
                                   (newIntegral == integral && newIntegralFrac > integralFracRemainder);
    const bool integralDecreased = newIntegral < integral ||
                                   (newIntegral == integral && newIntegralFrac < integralFracRemainder);
    const bool pushesHigh = ki > 0 ? integralIncreased : integralDecreased;
    const bool pushesLow = ki > 0 ? integralDecreased : integralIncreased;

    const bool externalSaturationBlocksIntegral =
        (positive && pushesHigh) || (negative && pushesLow);
    if(externalSaturationBlocksIntegral && ki != 0){
        I = integralContribution(integral);

        if(I > (int64_t)integralMax){
            I = integralMax;
        }else if(I < (int64_t)integralMin){
            I = integralMin;
        }
    }

    // |P| < 2^54 and |I| <= 2^31 (clamped above), so P + I cannot overflow; only D can be huge.
    int64_t candidateOutput = satAdd(P + I, D);

    if(!externalSaturationBlocksIntegral &&
       !((candidateOutput > outputMax && pushesHigh) ||
         (candidateOutput < outputMin && pushesLow))){
        integral = newIntegral;
        integralFracRemainder = newIntegralFrac;
    }

    previousError = error;

    return (int32_t)clamp64(candidateOutput, outputMin, outputMax);
}

int32_t FixedPID::finishVelocity(int64_t error, int64_t deltaP, int64_t deltaI, int64_t deltaD){
    velocityOutput = clamp64(satAdd(satAdd(satAdd(velocityOutput, deltaP), deltaI), deltaD),
                             outputMin, outputMax);
    previousPreviousError = previousError;
    previousError = error;

    return (int32_t)velocityOutput;
}

int32_t FixedPID::update(int32_t target, int32_t input, uint32_t dt_us){
    if(dt_us == 0){
        return 0;
    }

    int64_t error = applyDeadband((int64_t)target - (int64_t)input);

    int64_t newIntegral = integral;
    if(ki != 0 && withinIntegralThreshold(error)){
        newIntegral = satAdd(newIntegral, satMul(error, (int64_t)dt_us));
    }

    int64_t errorChange = error - previousError;
    if(derivativeOnMeasurement){
        int64_t unused;
        measurementChange((int64_t)input, errorChange, unused);
    }

    int64_t D = 0;
    if(kd != 0){
        D = mulDiv1000(satMul((int64_t)kd, errorChange), (int64_t)dt_us);
        D = filterDerivative(D);
    }

    return finishPosition(error, newIntegral, integralFracRemainder, D);
}

int32_t FixedPID::updateFixedRate(int32_t target, int32_t input){
    if(dt_us == 0){
        return 0;
    }

    int64_t error = applyDeadband((int64_t)target - (int64_t)input);

    int64_t newIntegral = integral;
    int64_t newFrac = integralFracRemainder;
    if(ki != 0 && withinIntegralThreshold(error)){
        // error < 2^32 and dt_us <= 1e6, so this product fits.
        int64_t inc = error * (int64_t)dt_us;

        // 1e6/hz is not an integer for most frequencies; carry the fraction
        // instead of dropping it, so the integral time base stays exact.
        if(dtRemainder != 0){
            int64_t n = error * dtRemainder + newFrac;
            inc += n / (int64_t)hz;
            newFrac = n % (int64_t)hz;
        }
        newIntegral = satAdd(newIntegral, inc);
    }

    int64_t errorChange = error - previousError;
    if(derivativeOnMeasurement){
        int64_t unused;
        measurementChange((int64_t)input, errorChange, unused);
    }

    int64_t D = 0;
    if(kd != 0){
        D = div1000(satMul(errorChange, derivativeScale));
        D = filterDerivative(D);
    }

    return finishPosition(error, newIntegral, newFrac, D);
}

int32_t FixedPID::updateVelocity(int32_t target, int32_t input, uint32_t dt_us){
    if(dt_us == 0){
        return 0;
    }

    int64_t error = applyDeadband((int64_t)target - (int64_t)input);
    int64_t errorChange = error - previousError;
    int64_t secondErrorChange = error - 2 * previousError + previousPreviousError;
    int64_t measurementDelta = 0;
    if(derivativeOnMeasurement){
        measurementChange((int64_t)input, measurementDelta, secondErrorChange);
    }

    int64_t deltaP = divCarry(satMul((int64_t)kp, errorChange), PID_SCALE, velocityPRemainder);

    int64_t deltaI = 0;
    if(withinIntegralThreshold(error)){
        deltaI = divCarry(satMul(satMul((int64_t)ki, error), (int64_t)dt_us),
                          INTEGRAL_DIV, velocityIntegralRemainder);
    }

    int64_t deltaD = 0;
    if(kd != 0){
        if(previousVelocityDt != 0 && previousVelocityDt != dt_us){
            // Take the difference of two slopes, each with its own sample interval.
            const int64_t change = derivativeOnMeasurement ? measurementDelta : errorChange;
            const int64_t previousChange = change - secondErrorChange;
            int64_t currentFraction, previousFraction;
            const int64_t current = splitSlope(satMul((int64_t)kd, change), dt_us, currentFraction);
            const int64_t negativePrevious = splitSlope(satMul((int64_t)kd, -previousChange),
                                                         previousVelocityDt, previousFraction);
            deltaD = carrySlope(satAdd(current, negativePrevious),
                                currentFraction + previousFraction, velocityDFraction);
        }else{
            deltaD = mulDiv1000Carry(satMul((int64_t)kd, secondErrorChange),
                                     dt_us, velocityDFraction);
        }
        deltaD = filterDerivative(deltaD);
    }
    previousVelocityDt = dt_us;

    return finishVelocity(error, deltaP, deltaI, deltaD);
}

int32_t FixedPID::updateVelocityFixedRate(int32_t target, int32_t input){
    if(dt_us == 0){
        return 0;
    }

    int64_t error = applyDeadband((int64_t)target - (int64_t)input);
    int64_t errorChange = error - previousError;
    int64_t secondErrorChange = error - 2 * previousError + previousPreviousError;
    int64_t measurementDelta = 0;
    if(derivativeOnMeasurement){
        measurementChange((int64_t)input, measurementDelta, secondErrorChange);
    }

    int64_t deltaP = divCarry(satMul((int64_t)kp, errorChange), PID_SCALE, velocityPRemainder);

    int64_t deltaI = 0;
    if(withinIntegralThreshold(error)){
        // Ki * error / (1000 * Hz) keeps the exact rate without a rounded
        // microsecond interval or an intermediate multiplication by it.
        deltaI = divCarry((int64_t)ki * error, (int64_t)hz * PID_SCALE,
                          fixedVelocityIntegralRemainder);
    }

    int64_t deltaD = 0;
    if(kd != 0){
        deltaD = divCarry(satMul(secondErrorChange, derivativeScale), PID_SCALE, velocityDRemainder);
        deltaD = filterDerivative(deltaD);
    }

    return finishVelocity(error, deltaP, deltaI, deltaD);
}
