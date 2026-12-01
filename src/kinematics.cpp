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

void kinematicsGetNeutralFootBody(const uint8_t legIndex, const float phi0, float &outBx, float &outBz) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float c = cosf(phi0);
    const float s = sinf(phi0);
    // right: x_B = hipX + R*cos(phi0), z_B = hipZ + R*sin(phi0)
    // left:  x_B = hipX - R*cos(phi0), z_B = hipZ + R*sin(phi0)
    outBx = cfg.hipX + (cfg.isRight ? 1.0f : -1.0f) * Kinematics::HOME_R * c;
    outBz = cfg.hipZ + Kinematics::HOME_R * s;
}

void bodyOffsetToLegPosition(const uint8_t legIndex, const FootPosition &bodyFoot, FootPosition &legPos) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float dx = bodyFoot.x - cfg.hipX;
    const float dz = bodyFoot.z - cfg.hipZ;
    legPos.x = dz;
    legPos.y = bodyFoot.y;
    legPos.z = cfg.isRight ? dx : -dx;
}

void solveLegSteerAndSweep(const uint8_t legIndex, const float wx, const float wz, const float currPhi0, const float stanceTimeS, float &outTargetPhi0, float &outSignedDeltaPhi) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    const float speedNorm = sqrtf(wx * wx + wz * wz);

    if (speedNorm < 1e-3f) {
        outTargetPhi0     = currPhi0;
        outSignedDeltaPhi = 0.0f;
        return;
    }

    const float ux = wx / speedNorm;
    const float uz = wz / speedNorm;

    const float dirSign = uz >= 0.0f ? 1.0f : -1.0f;
    const float psi1    = cfg.isRight
        ? atan2f(-ux * dirSign, uz * dirSign)
        : atan2f( ux * dirSign, uz * dirSign);
    const float psi2 = psi1 >= 0.0f ? psi1 - Kinematics::K_PI : (psi1 + Kinematics::K_PI);

    constexpr float SWEEP_MARGIN = 0.35f;
    const float lo = constrain(cfg.phiMinRad + SWEEP_MARGIN, -Kinematics::MAX_STEER_PHI, Kinematics::MAX_STEER_PHI);
    const float hi = constrain(cfg.phiMaxRad - SWEEP_MARGIN, -Kinematics::MAX_STEER_PHI, Kinematics::MAX_STEER_PHI);

    const float c1 = constrain(psi1, lo, hi);
    const float c2 = constrain(psi2, lo, hi);

    const float t1x = (cfg.isRight ? -1.0f : 1.0f) * sinf(c1);
    const float t1z = cosf(c1);
    const float t2x = (cfg.isRight ? -1.0f : 1.0f) * sinf(c2);
    const float t2z = cosf(c2);

    const float score1 = fabsf(ux * t1x + uz * t1z) - 0.08f * fabsf(c1 - currPhi0);
    const float score2 = fabsf(ux * t2x + uz * t2z) - 0.08f * fabsf(c2 - currPhi0);

    outTargetPhi0 = (score1 >= score2) ? c1 : c2;

    const float tauX = (cfg.isRight ? -1.0f : 1.0f) * sinf(currPhi0);
    const float tauZ = cosf(currPhi0);
    const float vTang = wx * tauX + wz * tauZ;

    outSignedDeltaPhi = vTang * stanceTimeS / (2.0f * Kinematics::HOME_R);
}
