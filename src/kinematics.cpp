#include "kinematics.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>


const char* ikStatusText(const IkStatus st) {
    switch (st) {
        case IkStatus::OK:           return "OK";
        case IkStatus::OUT_OF_REACH: return "|C| out of limits";
        case IkStatus::BETA_LIMIT:   return "beta out of limits";
        case IkStatus::ALPHA_LIMIT:  return "alpha out of limits";
        case IkStatus::PHI_LIMIT:    return "phi out of limits";
    }
    return "?";
}

bool forwardKinematics(const LegAngles &angles, FootPosition &pos) {
    const float r_total = Kinematics::L0 +
                          Kinematics::L1 * cosf(angles.alpha) +
                          Kinematics::L2 * cosf(angles.alpha - angles.beta);

    pos.y = Kinematics::L1 * sinf(angles.alpha) +
            Kinematics::L2 * sinf(angles.alpha - angles.beta);
    pos.x = r_total * sinf(angles.phi);
    pos.z = r_total * cosf(angles.phi);

    return true;
}

IkStatus solvePlanar(const float R_alpha, const float y, float &alpha, float &beta) {
    float C = (R_alpha * R_alpha + y * y -
               Kinematics::L1 * Kinematics::L1 -
               Kinematics::L2 * Kinematics::L2) /
              (2.0f * Kinematics::L1 * Kinematics::L2);

    if (C > 1.0f + Kinematics::EPS || C < -1.0f - Kinematics::EPS)
        return IkStatus::OUT_OF_REACH;
    C = constrain(C, -1.0f, 1.0f);

    if (C < Kinematics::C_MIN - Kinematics::EPS)
        return IkStatus::BETA_LIMIT;

    beta  = acosf(C);
    alpha = atan2f(y, R_alpha) +
            atan2f(Kinematics::L2 * sinf(beta), Kinematics::L1 + Kinematics::L2 * cosf(beta));

    if (alpha < Kinematics::ALPHA_MIN - Kinematics::EPS || alpha > Kinematics::ALPHA_MAX + Kinematics::EPS)
        return IkStatus::ALPHA_LIMIT;

    return IkStatus::OK;
}

void solvePlanarClamped(const float R_alpha, const float y, float &alpha, float &beta) {
    float C = (R_alpha * R_alpha + y * y -
               Kinematics::L1 * Kinematics::L1 -
               Kinematics::L2 * Kinematics::L2) /
              (2.0f * Kinematics::L1 * Kinematics::L2);
    C     = constrain(C, Kinematics::C_MIN, 1.0f);
    beta  = acosf(C);
    alpha = atan2f(y, R_alpha) +
            atan2f(Kinematics::L2 * sinf(beta), Kinematics::L1 + Kinematics::L2 * cosf(beta));
    alpha = constrain(alpha, Kinematics::ALPHA_MIN, Kinematics::ALPHA_MAX);
}

IkStatus inverseKinematics(const FootPosition &pos, LegAngles &angles) {
    constexpr float EPS = 1e-6f;
    const float rho = sqrtf(pos.x * pos.x + pos.z * pos.z);

    float R_total, phi;
    if (rho < EPS) {
        R_total = 0.0f;
        phi     = 0.0f;
    }
    else {
        R_total = rho;
        phi     = atan2f(pos.x, pos.z);
    }

    if (phi < Kinematics::PHI_MIN - Kinematics::EPS || phi > Kinematics::PHI_MAX + Kinematics::EPS)
        return IkStatus::PHI_LIMIT;

    const float R_alpha = R_total - Kinematics::L0;
    float alpha, beta;
    const IkStatus st = solvePlanar(R_alpha, pos.y, alpha, beta);
    if (st != IkStatus::OK) return st;

    angles.phi   = phi;
    angles.alpha = alpha;
    angles.beta  = beta;
    return IkStatus::OK;
}

void kinematicsGetHomePosition(FootPosition &pos) {
    pos.x = 0.0f;
    pos.y = Kinematics::HOME_Y;
    pos.z = Kinematics::HOME_R;
}

static float wrap_pi(float a) {
    while (a >  Kinematics::K_PI) a -= 2.0f * Kinematics::K_PI;
    while (a < -Kinematics::K_PI) a += 2.0f * Kinematics::K_PI;
    return a;
}

void kinematicsGetNeutralFootBody(const uint8_t legIndex, const float phi0, float &outBx, float &outBz) {
    const auto &cfg   = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float gamma = cfg.gamma0Rad + phi0;
    outBx = cfg.hipX + (cfg.isRight ? 1.0f : -1.0f) * Kinematics::HOME_R * cosf(gamma);
    outBz = cfg.hipZ + Kinematics::HOME_R * sinf(gamma);
}

void bodyXZToLegXZ(const uint8_t legIndex, const float bx, const float bz, float &outXLeg, float &outZLeg) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float dx  = bx - cfg.hipX;
    const float dz  = bz - cfg.hipZ;
    const float sx  = cfg.isRight ? dx : -dx;
    outXLeg = dz * cfg.cosGamma0 - sx * cfg.sinGamma0;
    outZLeg = dz * cfg.sinGamma0 + sx * cfg.cosGamma0;
}

void bodyOffsetToLegPosition(const uint8_t legIndex, const FootPosition &bodyFoot, FootPosition &legPos) {
    bodyXZToLegXZ(legIndex, bodyFoot.x, bodyFoot.z, legPos.x, legPos.z);
    legPos.y = bodyFoot.y;
}

void solveLegSteerAndSweep(const uint8_t legIndex, const float wx, const float wz, const float currPhi0, const float stanceTimeS, float &outTargetPhi0, float &outSignedDeltaPhi) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float speedNorm = sqrtf(wx * wx + wz * wz);

    if (speedNorm < 1e-3f) {
        outTargetPhi0     = currPhi0;
        outSignedDeltaPhi = 0.0f;
        return;
    }

    const float ux    = wx / speedNorm;
    const float uz    = wz / speedNorm;
    const float sSign = cfg.isRight ? 1.0f : -1.0f;

    const float align0 = fabsf(ux * (-sSign * cfg.sinGamma0) + uz * cfg.cosGamma0);
    if (align0 >= Gait::MIN_TANG_SHARE)
        outTargetPhi0 = 0.0f;
    else {
        constexpr float MAX_DEV_RAD  = 0.82303f; // acos(0.68)
        constexpr float SWEEP_MARGIN = 0.24f;
        const float lo = constrain(cfg.phiMinRad + SWEEP_MARGIN, -Kinematics::MAX_STEER_PHI, Kinematics::MAX_STEER_PHI);
        const float hi = constrain(cfg.phiMaxRad - SWEEP_MARGIN, -Kinematics::MAX_STEER_PHI, Kinematics::MAX_STEER_PHI);

        const float gammaTarget = atan2f(-sSign * ux, uz);
        const float psi1        = wrap_pi(gammaTarget - cfg.gamma0Rad);
        const float psi2        = wrap_pi(psi1 + Kinematics::K_PI);

        auto minShift = [&](const float psi) -> float {
            float raw = 0.0f;
            if (psi >  MAX_DEV_RAD) raw = psi - MAX_DEV_RAD;
            if (psi < -MAX_DEV_RAD) raw = psi + MAX_DEV_RAD;
            return constrain(raw, lo, hi);
        };

        const float c1 = minShift(psi1);
        const float c2 = minShift(psi2);

        const float g1  = cfg.gamma0Rad + c1;
        const float g2  = cfg.gamma0Rad + c2;
        const float a1  = fabsf(ux * (-sSign * sinf(g1)) + uz * cosf(g1));
        const float a2  = fabsf(ux * (-sSign * sinf(g2)) + uz * cosf(g2));

        const float score1 = a1 - 0.15f * fabsf(c1) - 0.05f * fabsf(c1 - currPhi0);
        const float score2 = a2 - 0.15f * fabsf(c2) - 0.05f * fabsf(c2 - currPhi0);
        outTargetPhi0 = score1 >= score2 ? c1 : c2;
    }

    const float gOut  = cfg.gamma0Rad + outTargetPhi0;
    const float tauX  = -sSign * sinf(gOut);
    const float tauZ  = cosf(gOut);
    const float vTang = wx * tauX + wz * tauZ;

    outSignedDeltaPhi = vTang * stanceTimeS / (2.0f * Kinematics::HOME_R);
}
