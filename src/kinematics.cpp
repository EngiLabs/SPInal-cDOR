#include "kinematics.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>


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

void kinematicsGetNeutralFootBody(const uint8_t legIndex, float &outBx, float &outBz) {
    const auto &cfg = Chassis::LEGS[legIndex < Servos::LEGS ? legIndex : 0];
    outBx = cfg.hipX + (cfg.isRight ? 1.0f : -1.0f) * Kinematics::HOME_R * cfg.cosGamma0;
    outBz = cfg.hipZ + Kinematics::HOME_R * cfg.sinGamma0;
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

// Exact SE(2) foot target around fixed neutral home stance:
//   tau = +0.5 -> anterior touchdown point P+_i before stance push
//   tau =  0.0 -> neutral home point P0_i at mid-stance
//   tau = -0.5 -> posterior liftoff point P-_i after stance push
void kinematicsSe2FootFromNeutral(
    const uint8_t legIndex,
    const float tau,
    const float dX,
    const float dZ,
    const float dPsi,
    float &outBx,
    float &outBz
) {
    float x0 = 0.0f, z0 = 0.0f;
    kinematicsGetNeutralFootBody(legIndex, x0, z0);

    const float ang = tau * dPsi;
    const float c   = cosf(ang);
    const float s   = sinf(ang);

    float k1 = tau;
    float k2 = 0.0f;
    if (fabsf(dPsi) > 1e-4f) {
        k1 = s / dPsi;
        k2 = (1.0f - c) / dPsi;
    }

    outBx = (x0 * c - z0 * s) + (k1 * dX - k2 * dZ);
    outBz = (x0 * s + z0 * c) + (k1 * dZ + k2 * dX);
}
