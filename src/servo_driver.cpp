#include "servo_driver.h"

#include <math.h>


static float to_servo_deg_float(const float rad, const int zero, const int direction) {
    return static_cast<float>(zero) + static_cast<float>(direction) * (rad * 180.0f / Kinematics::K_PI);
}

static bool deg_in_range(const float deg, const int lo, const int hi) {
    return deg >= static_cast<float>(lo) - 0.5f && deg <= static_cast<float>(hi) + 0.5f;
}

static int16_t deg_to_pulse_us(float deg, const int lo, const int hi) {
    if (deg < static_cast<float>(lo)) deg = static_cast<float>(lo);
    if (deg > static_cast<float>(hi)) deg = static_cast<float>(hi);
    constexpr auto spanUs = static_cast<float>(Servos::DEFAULT_MAX_PULSE_US - Servos::DEFAULT_MIN_PULSE_US);
    const float us = static_cast<float>(Servos::DEFAULT_MIN_PULSE_US) + (deg / 180.0f) * spanUs;
    return static_cast<int16_t>(lroundf(us));
}


void ServoDriver::LegServos::invalidateCache() {
    lastPhiUs   = -1;
    lastAlphaUs = -1;
    lastBetaUs  = -1;
}

bool ServoDriver::LegServos::writeAngles(const float phiRad, const float alphaRad, const float betaRad) {
    lastPhiRad   = phiRad;
    lastAlphaRad = alphaRad;
    lastBetaRad  = betaRad;

    const float phiDeg   = to_servo_deg_float(phiRad,   calibPhi.zero,   calibPhi.dir);
    const float alphaDeg = to_servo_deg_float(alphaRad, calibAlpha.zero, calibAlpha.dir);
    const float betaDeg  = to_servo_deg_float(betaRad,  calibBeta.zero,  calibBeta.dir);

    const bool inRange = deg_in_range(phiDeg,   calibPhi.minAngle,   calibPhi.maxAngle)   &&
                         deg_in_range(alphaDeg, calibAlpha.minAngle, calibAlpha.maxAngle) &&
                         deg_in_range(betaDeg,  calibBeta.minAngle,  calibBeta.maxAngle);

    const int16_t phiUs   = deg_to_pulse_us(phiDeg,   calibPhi.minAngle,   calibPhi.maxAngle);
    const int16_t alphaUs = deg_to_pulse_us(alphaDeg, calibAlpha.minAngle, calibAlpha.maxAngle);
    const int16_t betaUs  = deg_to_pulse_us(betaDeg,  calibBeta.minAngle,  calibBeta.maxAngle);

    if (phiUs != lastPhiUs) {
        phi.writeMicroseconds(phiUs);
        lastPhiUs = phiUs;
    }
    if (alphaUs != lastAlphaUs) {
        alpha.writeMicroseconds(alphaUs);
        lastAlphaUs = alphaUs;
    }
    if (betaUs != lastBetaUs) {
        beta.writeMicroseconds(betaUs);
        lastBetaUs = betaUs;
    }
    return inRange;
}

void ServoDriver::LegServos::relax() {
    invalidateCache();
    phi.relax();
    alpha.relax();
    beta.relax();
}

void ServoDriver::LegServos::wake() {
    invalidateCache();
    phi.wake();
    alpha.wake();
    beta.wake();
}


ServoDriver::Driver::Driver()
    : RF_alpha(RF.alpha), RF_beta(RF.beta), RF_phi(RF.phi),
      LF_alpha(LF.alpha), LF_beta(LF.beta), LF_phi(LF.phi),
      RB_alpha(RB.alpha), RB_beta(RB.beta), RB_phi(RB.phi),
      LB_alpha(LB.alpha), LB_beta(LB.beta), LB_phi(LB.phi)
{
    RF.calibAlpha = Servos::CALIB_RF_ALPHA;
    RF.calibBeta  = Servos::CALIB_RF_BETA;
    RF.calibPhi   = Servos::CALIB_RF_PHI;
    LF.calibAlpha = Servos::CALIB_LF_ALPHA;
    LF.calibBeta  = Servos::CALIB_LF_BETA;
    LF.calibPhi   = Servos::CALIB_LF_PHI;
    RB.calibAlpha = Servos::CALIB_RB_ALPHA;
    RB.calibBeta  = Servos::CALIB_RB_BETA;
    RB.calibPhi   = Servos::CALIB_RB_PHI;
    LB.calibAlpha = Servos::CALIB_LB_ALPHA;
    LB.calibBeta  = Servos::CALIB_LB_BETA;
    LB.calibPhi   = Servos::CALIB_LB_PHI;
}

void ServoDriver::Driver::begin() const {
    RF_alpha.attach(Pin::SERVO_RF_ALPHA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LF_alpha.attach(Pin::SERVO_LF_ALPHA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    RB_alpha.attach(Pin::SERVO_RB_ALPHA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LB_alpha.attach(Pin::SERVO_LB_ALPHA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);

    RF_phi.attach(Pin::SERVO_RF_PHI, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LF_phi.attach(Pin::SERVO_LF_PHI, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    RB_phi.attach(Pin::SERVO_RB_PHI, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LB_phi.attach(Pin::SERVO_LB_PHI, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);

    RF_beta.attach(Pin::SERVO_RF_BETA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LF_beta.attach(Pin::SERVO_LF_BETA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    RB_beta.attach(Pin::SERVO_RB_BETA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
    LB_beta.attach(Pin::SERVO_LB_BETA, Servos::DEFAULT_MIN_PULSE_US, Servos::DEFAULT_MAX_PULSE_US);
}

ServoDriver::LegServos* ServoDriver::Driver::getLeg(const uint8_t legIndex) {
    switch (legIndex) {
        case Servos::LEG_RF: return &RF;
        case Servos::LEG_LF: return &LF;
        case Servos::LEG_RB: return &RB;
        case Servos::LEG_LB: return &LB;
        default: return nullptr;
    }
}

const ServoDriver::LegServos* ServoDriver::Driver::getLeg(const uint8_t legIndex) const {
    switch (legIndex) {
        case Servos::LEG_RF: return &RF;
        case Servos::LEG_LF: return &LF;
        case Servos::LEG_RB: return &RB;
        case Servos::LEG_LB: return &LB;
        default: return nullptr;
    }
}

bool ServoDriver::Driver::setLegAngles(const uint8_t legIndex, const LegAngles &angles) {
    LegServos* leg = getLeg(legIndex);
    if (!leg) return false;
    return leg->writeAngles(angles.phi, angles.alpha, angles.beta);
}

bool ServoDriver::Driver::setLegPosition(const uint8_t legIndex, const float x, const float y, const float z) {
    const FootPosition pos = {
        .x = x,
        .y = y,
        .z = z
    };
    LegAngles angles{};
    if (inverseKinematics(pos, angles) != IkStatus::OK) return false;
    return setLegAngles(legIndex, angles);
}

bool ServoDriver::Driver::setLegPlanar(const uint8_t legIndex, const float R_total, const float y) {
    float alpha, beta;
    if (solvePlanar(R_total - Kinematics::L0, y, alpha, beta) != IkStatus::OK) return false;
    return setLegAngles(legIndex, {
        .phi   = 0.0f,
        .alpha = alpha,
        .beta  = beta
    });
}

void ServoDriver::Driver::setAllAngles(const float anglesDeg[Servos::COUNT]) {
    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        setLegAngles(leg, {
            .phi   = anglesDeg[leg * 3 + 0] * Kinematics::K_PI / 180.0f,
            .alpha = anglesDeg[leg * 3 + 1] * Kinematics::K_PI / 180.0f,
            .beta  = anglesDeg[leg * 3 + 2] * Kinematics::K_PI / 180.0f
        });
    }
}

void ServoDriver::Driver::getAllAnglesDeg(float anglesDeg[Servos::COUNT]) const {
    constexpr float RAD_TO_DEG_F = 180.0f / Kinematics::K_PI;
    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        const LegServos* legServos = getLeg(leg);
        if (!legServos) continue;
        anglesDeg[leg * 3 + 0] = legServos->lastPhiRad   * RAD_TO_DEG_F;
        anglesDeg[leg * 3 + 1] = legServos->lastAlphaRad * RAD_TO_DEG_F;
        anglesDeg[leg * 3 + 2] = legServos->lastBetaRad  * RAD_TO_DEG_F;
    }
}

void ServoDriver::Driver::relax(const uint8_t legIndex) {
    LegServos* leg = getLeg(legIndex);
    if (leg) leg->relax();
}

void ServoDriver::Driver::relaxAll() {
    RF.relax(); LF.relax(); RB.relax(); LB.relax();
}

void ServoDriver::Driver::wake(const uint8_t legIndex) {
    LegServos* leg = getLeg(legIndex);
    if (leg) leg->wake();
}

void ServoDriver::Driver::wakeAll() {
    RF.wake(); LF.wake(); RB.wake(); LB.wake();
}

void ServoDriver::Driver::home() {
    for (uint8_t leg = 0; leg < Servos::LEGS; leg++)
        setLegPlanar(leg, Kinematics::HOME_R, Kinematics::HOME_Y);
}
