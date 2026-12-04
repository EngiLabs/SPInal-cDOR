#include "gait_controller.h"

#include "config.h"
#include "kinematics.h"

#include <Arduino.h>
#include <math.h>


static float move_towards(const float current, const float target, const float maxDelta) {
    if (target > current + maxDelta) return current + maxDelta;
    if (target < current - maxDelta) return current - maxDelta;
    return target;
}

static float smoothstep01(const float u) {
    if (u <= 0.0f) return 0.0f;
    if (u >= 1.0f) return 1.0f;
    return u * u * (3.0f - 2.0f * u);
}

static float swing_lift_trapezoid(const float u) {
    if (u <= 0.0f || u >= 1.0f) return 0.0f;
    if (u < 0.16f) return smoothstep01(u / 0.16f);
    if (u < 0.82f) return 1.0f;
    return 1.0f - smoothstep01((u - 0.82f) / 0.18f);
}

static float swing_phi_sweep(const float u) {
    const float s = (u - 0.08f) / 0.66f;
    if (s <= 0.0f) return 0.0f;
    if (s >= 1.0f) return 1.0f;
    constexpr float B     = 0.15f;
    constexpr float DENOM = 2.0f * B * (1.0f - B);
    if (s < B) return s * s / DENOM;
    if (s > 1.0f - B) {
        const float d = 1.0f - s;
        return 1.0f - d * d / DENOM;
    }
    return (s - 0.5f * B) / (1.0f - B);
}

static bool eval_foot_leg_polar(const uint8_t leg, const float fx, const float fz, const float centerPhi0, const float comMargin, float &outPhi, float &outR) {
    const auto &cfg = Chassis::LEGS[leg];
    float xLeg = 0.0f, zLeg = 0.0f;
    bodyXZToLegXZ(leg, fx, fz, xLeg, zLeg);
    outR = sqrtf(xLeg * xLeg + zLeg * zLeg);
    if (outR < 52.0f + comMargin || outR > 128.0f - comMargin)
        return false;
    outPhi = atan2f(xLeg, zLeg);
    if (outPhi < cfg.phiMinRad || outPhi > cfg.phiMaxRad)
        return false;
    if (fabsf(outPhi - centerPhi0) > Gait::MAX_DELTA_PHI_RAD)
        return false;
    return true;
}

static inline float clampf(const float v, const float lo, const float hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

static void command_leg_body_xz_y(ServoDriver::Driver &driver, const uint8_t leg, const float bx, const float bz, const float yCmd, const float rExtra) {
    const auto &cfg = Chassis::LEGS[leg];
    float xLeg = 0.0f, zLeg = 0.0f;
    bodyXZToLegXZ(leg, bx, bz, xLeg, zLeg);
    const float phiCmd = clampf(atan2f(xLeg, zLeg), cfg.phiMinRad, cfg.phiMaxRad);
    const float rCmd   = clampf(sqrtf(xLeg * xLeg + zLeg * zLeg) + rExtra, Kinematics::R_MIN, Kinematics::R_MAX);
    const float ySafe  = clampf(yCmd, Kinematics::Y_MIN, Kinematics::Y_MAX);

    float alpha, beta;
    solvePlanarClamped(rCmd - Kinematics::L0, ySafe, alpha, beta);
    driver.setLegAngles(leg, {.phi = phiCmd, .alpha = alpha, .beta = beta});
}


GaitController::GaitController::GaitController(ServoDriver::Driver &driver) : servoDriver(driver) {
    setType(Gait::WALK);
    resetToHome();
}

void GaitController::GaitController::setType(const uint8_t type) {
    gaitType = type <= Gait::CREEP ? type : static_cast<uint8_t>(Gait::WALK);
    switch (static_cast<Gait::Type>(gaitType)) {
        case Gait::TROT:
            swingRatio = 0.50f;
            legPhaseOffsets[Servos::LEG_LF] = 0.0f;
            legPhaseOffsets[Servos::LEG_RB] = 0.0f;
            legPhaseOffsets[Servos::LEG_RF] = 0.5f;
            legPhaseOffsets[Servos::LEG_LB] = 0.5f;
            break;

        case Gait::CREEP:
            swingRatio = 0.25f;
            legPhaseOffsets[Servos::LEG_LF] = 0.0f;
            legPhaseOffsets[Servos::LEG_RF] = 0.25f;
            legPhaseOffsets[Servos::LEG_LB] = 0.5f;
            legPhaseOffsets[Servos::LEG_RB] = 0.75f;
            break;

        case Gait::WALK:
        default:
            swingRatio = 0.25f;
            legPhaseOffsets[Servos::LEG_RB] = 0.0f;
            legPhaseOffsets[Servos::LEG_RF] = 0.25f;
            legPhaseOffsets[Servos::LEG_LB] = 0.5f;
            legPhaseOffsets[Servos::LEG_LF] = 0.75f;
            break;
    }
    const uint16_t minCycle = (swingRatio < 0.35f) ? Gait::MIN_WALK_CYCLE_MS : Gait::MIN_TROT_CYCLE_MS;
    if (cycleMs < minCycle)
        cycleMs = minCycle;
}

void GaitController::GaitController::setGaitParams(const uint8_t type, const uint16_t newCycleMs, const float liftMm, const float shiftMm) {
    setType(type);
    const uint16_t minCycle = (swingRatio < 0.35f) ? Gait::MIN_WALK_CYCLE_MS : Gait::MIN_TROT_CYCLE_MS;
    if (newCycleMs >= 300 && newCycleMs <= 5000)
        cycleMs = newCycleMs < minCycle ? minCycle : newCycleMs;
    liftHeightMm = constrain(liftMm, 5.0f, 35.0f);
    comShiftMm   = constrain(shiftMm, 0.0f, 6.0f);
}

void GaitController::GaitController::setTwist(const float vxMms, const float vzMms, const float omegaRadS) {
    targetTwist.vx    = constrain(vxMms,     -Gait::MAX_VX_MMS,     Gait::MAX_VX_MMS);
    targetTwist.vz    = constrain(vzMms,     -Gait::MAX_VZ_MMS,     Gait::MAX_VZ_MMS);
    targetTwist.omega = constrain(omegaRadS, -Gait::MAX_OMEGA_RADS, Gait::MAX_OMEGA_RADS);

    const bool nonZero = fabsf(targetTwist.vx) > 0.5f ||
                         fabsf(targetTwist.vz) > 0.5f ||
                         fabsf(targetTwist.omega) > 1e-3f;
    if (nonZero)
        mode = MotionMode::TWIST;
    else if (mode == MotionMode::TWIST || mode == MotionMode::GOTO_DELTA)
        mode = MotionMode::STOPPING;
}

void GaitController::GaitController::setGotoDelta(const float dxMm, const float dzMm, const float dpsiRad, const float maxVMms) {
    remDxMm     = dxMm;
    remDzMm     = dzMm;
    remDpsiRad  = dpsiRad;
    gotoMaxVMms = constrain(maxVMms, 15.0f, Gait::MAX_VZ_MMS);
    mode        = MotionMode::GOTO_DELTA;
}

void GaitController::GaitController::setBodyPose(const BodyPose &pose) {
    bodyPose.dx    = constrain(pose.dx,    -25.0f, 25.0f);
    bodyPose.dy    = constrain(pose.dy,    -30.0f, 30.0f);
    bodyPose.dz    = constrain(pose.dz,    -25.0f, 25.0f);
    bodyPose.roll  = constrain(pose.roll,  -0.35f, 0.35f);
    bodyPose.pitch = constrain(pose.pitch, -0.35f, 0.35f);
    bodyPose.yaw   = constrain(pose.yaw,   -0.35f, 0.35f);

    if (mode == MotionMode::IDLE)
        applyBodyPoseStatic();
}

void GaitController::GaitController::setLegVectors(const uint8_t legMask, const DirectLegMode mode, const FootPosition vecs[Servos::LEGS]) {
    directLegMask = legMask & 0x0F;
    directMode    = mode;
    for (uint8_t i = 0; i < Servos::LEGS; i++)
        directVectors[i] = vecs[i];
    this->mode = MotionMode::DIRECT_LEGS;
}

void GaitController::GaitController::stop(const bool immediate) {
    targetTwist = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    remDxMm = remDzMm = remDpsiRad = 0.0f;

    if (immediate || mode == MotionMode::DIRECT_LEGS || mode == MotionMode::IDLE) {
        currentTwist     = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
        mode             = MotionMode::IDLE;
        workspaceClamped = false;
        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            auto &s = steerState[leg];
            s.inSwing = false;
            kinematicsGetNeutralFootBody(leg, s.currPhi0, s.lastFootX, s.lastFootZ);
            s.swingStartX = s.lastFootX;
            s.swingStartZ = s.lastFootZ;
        }
        applyBodyPoseStatic();
    }
    else
        mode = MotionMode::STOPPING;
}

void GaitController::GaitController::resetToHome() {
    targetTwist      = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    currentTwist     = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    bodyPose         = {.dx = 0.0f, .dy = 0.0f, .dz = 0.0f, .roll = 0.0f, .pitch = 0.0f, .yaw = 0.0f};
    remDxMm          = remDzMm = remDpsiRad = 0.0f;
    phase            = 0.0f;
    workspaceClamped = false;
    mode             = MotionMode::IDLE;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float nx = 0.0f, nz = 0.0f;
        kinematicsGetNeutralFootBody(leg, 0.0f, nx, nz);
        steerState[leg] = {
            .prevPhi0    = 0.0f,
            .currPhi0    = 0.0f,
            .targetPhi0  = 0.0f,
            .swingStartX = nx,
            .swingStartZ = nz,
            .lastFootX   = nx,
            .lastFootZ   = nz,
            .inSwing     = false
        };
    }
}

void GaitController::GaitController::popOdometryDelta(OdometryDelta &out) {
    out       = odomAccum;
    odomAccum = {.dx = 0.0f, .dz = 0.0f, .dpsi = 0.0f};
}

void GaitController::GaitController::resetOdometry() {
    odomAccum = {
        .dx   = 0.0f,
        .dz   = 0.0f,
        .dpsi = 0.0f
    };
}

bool GaitController::GaitController::isActive() const {
    return mode != MotionMode::IDLE;
}

uint8_t GaitController::GaitController::getStatusFlags() const {
    uint8_t flags = 0;
    if (mode != MotionMode::IDLE)        flags |= 1 << 0;
    if (mode == MotionMode::GOTO_DELTA)  flags |= 1 << 1;
    if (workspaceClamped)                flags |= 1 << 2;
    flags |= (gaitType & 0x03) << 3;
    return flags;
}

void GaitController::GaitController::stepVelocityRamp(const float dt) {
    const float maxLinStep = Gait::ACCEL_MMS2 * dt;
    const float maxAngStep = Gait::ANG_ACCEL_RADS2 * dt;
    currentTwist.vx    = move_towards(currentTwist.vx,    targetTwist.vx,    maxLinStep);
    currentTwist.vz    = move_towards(currentTwist.vz,    targetTwist.vz,    maxLinStep);
    currentTwist.omega = move_towards(currentTwist.omega, targetTwist.omega, maxAngStep);
}

void GaitController::GaitController::updateGotoController() {
    const float distErr = sqrtf(remDxMm * remDxMm + remDzMm * remDzMm);
    const float angErr  = fabsf(remDpsiRad);

    if (distErr < 5.0f && angErr < 0.03f) {
        remDxMm     = remDzMm = remDpsiRad = 0.0f;
        targetTwist = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
        mode        = MotionMode::STOPPING;
        return;
    }

    constexpr float KP_LIN = 1.8f;
    constexpr float KP_ANG = 2.0f;

    float vx = KP_LIN * remDxMm;
    float vz = KP_LIN * remDzMm;
    const float vNorm = sqrtf(vx * vx + vz * vz);
    if (vNorm > gotoMaxVMms && vNorm > 1e-3f) {
        const float scale = gotoMaxVMms / vNorm;
        vx *= scale;
        vz *= scale;
    }
    const float omega = constrain(KP_ANG * remDpsiRad, -Gait::MAX_OMEGA_RADS, Gait::MAX_OMEGA_RADS);

    targetTwist = {
        .vx    = vx,
        .vz    = vz,
        .omega = omega
    };
}

void GaitController::GaitController::applyBodyPoseStatic() const {
    const float cr = cosf(bodyPose.roll);
    const float sr = sinf(bodyPose.roll);
    const float cp = cosf(bodyPose.pitch);
    const float sp = sinf(bodyPose.pitch);
    const float cy = cosf(bodyPose.yaw);
    const float sy = sinf(bodyPose.yaw);

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float bx, bz;
        kinematicsGetNeutralFootBody(leg, steerState[leg].currPhi0, bx, bz);
        const float tx = bx - bodyPose.dx;
        const float tz = bz - bodyPose.dz;
        const float px =  tx * cy + tz * sy;
        const float py = Kinematics::HOME_Y - bodyPose.dy;
        const float pz = -tx * sy + tz * cy;

        const float yRot = py * cr * cp - px * sr + pz * sp;
        command_leg_body_xz_y(servoDriver, leg, px, pz, yRot, 0.0f);
    }
}

void GaitController::GaitController::executePhiDominantStep(const float dt) {
    const float cycleSec   = static_cast<float>(cycleMs) * 0.001f;
    const float stanceSec  = (1.0f - swingRatio) * cycleSec;

    phase = fmodf(phase + dt / cycleSec, 1.0f);

    float targetPhi0[Servos::LEGS]{};
    float ntx[Servos::LEGS]{};
    float ntz[Servos::LEGS]{};
    float halfDx[Servos::LEGS]{};
    float halfDz[Servos::LEGS]{};

    const bool stoppingZero = (mode == MotionMode::STOPPING &&
                               fabsf(currentTwist.vx) < 1.0f &&
                               fabsf(currentTwist.vz) < 1.0f &&
                               fabsf(currentTwist.omega) < 0.01f);

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float bx, bz;
        kinematicsGetNeutralFootBody(leg, steerState[leg].currPhi0, bx, bz);

        const float wx = currentTwist.vx - currentTwist.omega * bz;
        const float wz = currentTwist.vz + currentTwist.omega * bx;

        if (stoppingZero) {
            targetPhi0[leg] = 0.0f;
            kinematicsGetNeutralFootBody(leg, 0.0f, ntx[leg], ntz[leg]);
            halfDx[leg] = 0.0f;
            halfDz[leg] = 0.0f;
        }
        else {
            float dummyDeltaPhi = 0.0f;
            solveLegSteerAndSweep(
                leg, wx, wz, steerState[leg].currPhi0, stanceSec,
                targetPhi0[leg], dummyDeltaPhi
            );
            kinematicsGetNeutralFootBody(leg, targetPhi0[leg], ntx[leg], ntz[leg]);
            const float wxT = currentTwist.vx - currentTwist.omega * ntz[leg];
            const float wzT = currentTwist.vz + currentTwist.omega * ntx[leg];
            halfDx[leg] = 0.5f * wxT * stanceSec;
            halfDz[leg] = 0.5f * wzT * stanceSec;
        }
        steerState[leg].targetPhi0 = targetPhi0[leg];
    }

    const float comMargin       = swingRatio < 0.40f ? comShiftMm : 0.0f;
    const float sweepSec        = 0.66f * swingRatio * cycleSec;
    const float maxSwingDPhi    = sweepSec * Gait::MAX_PHI_SWING_RADS / 1.18f;
    const float maxSwingDRadial = sweepSec * Gait::MAX_RADIAL_SWING_MMS / 1.18f;

    auto allLegsFit = [&](const float cand) -> bool {
        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            const float dx = cand * halfDx[leg];
            const float dz = cand * halfDz[leg];
            float phiF = 0.0f, rF = 0.0f, phiB = 0.0f, rB = 0.0f;
            if (!eval_foot_leg_polar(leg, ntx[leg] + dx, ntz[leg] + dz, targetPhi0[leg], comMargin, phiF, rF))
                return false;
            if (!eval_foot_leg_polar(leg, ntx[leg] - dx, ntz[leg] - dz, targetPhi0[leg], comMargin, phiB, rB))
                return false;
            if (fabsf(phiF - phiB) > maxSwingDPhi || fabsf(rF - rB) > maxSwingDRadial)
                return false;
        }
        return true;
    };

    float lambda = 1.0f;
    if (!stoppingZero && !allLegsFit(1.0f)) {
        float lo = 0.0f, hi = 1.0f;
        for (uint8_t iter = 0; iter < 7; iter++) {
            const float mid = 0.5f * (lo + hi);
            if (allLegsFit(mid)) lo = mid;
            else                 hi = mid;
        }
        lambda = lo;
    }

    workspaceClamped = lambda < 0.99f;

    float comShiftX = 0.0f;
    if (swingRatio < 0.40f && comShiftMm > 0.1f)
        for (uint8_t sLeg = 0; sLeg < Servos::LEGS; sLeg++) {
            const float lp = fmodf(phase + legPhaseOffsets[sLeg], 1.0f);
            if (lp < swingRatio) {
                const float u = lp / swingRatio;
                const float shift = comShiftMm * sinf(u * Kinematics::K_PI);
                comShiftX = Chassis::LEGS[sLeg].isRight ? shift : -shift;
                break;
            }
        }

    const float effVx    = currentTwist.vx    * lambda;
    const float effVz    = currentTwist.vz    * lambda;
    const float effOmega = currentTwist.omega * lambda;
    const float dPsiStep = effOmega * dt;
    const float cosStep  = cosf(dPsiStep);
    const float sinStep  = sinf(dPsiStep);

    const float cr = cosf(bodyPose.roll);
    const float sr = sinf(bodyPose.roll);
    const float cp = cosf(bodyPose.pitch);
    const float sp = sinf(bodyPose.pitch);
    const float cy = cosf(bodyPose.yaw);
    const float sy = sinf(bodyPose.yaw);

    bool anyReorienting = false;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);

        float footX  = steerState[leg].lastFootX;
        float footZ  = steerState[leg].lastFootZ;
        float rExtra = 0.0f;
        float yCmd   = Kinematics::HOME_Y - bodyPose.dy;

        if (legPhase < swingRatio) {
            // SWING PHASE
            if (!steerState[leg].inSwing) {
                steerState[leg].inSwing     = true;
                steerState[leg].prevPhi0    = steerState[leg].currPhi0;
                steerState[leg].swingStartX = steerState[leg].lastFootX;
                steerState[leg].swingStartZ = steerState[leg].lastFootZ;
            }
            const float u          = legPhase / swingRatio;
            const float liftFactor = swing_lift_trapezoid(u);
            const float hPhi       = swing_phi_sweep(u);

            steerState[leg].currPhi0 = steerState[leg].prevPhi0 +
                                       hPhi * (steerState[leg].targetPhi0 - steerState[leg].prevPhi0);

            const float endX = ntx[leg] + lambda * halfDx[leg];
            const float endZ = ntz[leg] + lambda * halfDz[leg];
            footX = steerState[leg].swingStartX + hPhi * (endX - steerState[leg].swingStartX);
            footZ = steerState[leg].swingStartZ + hPhi * (endZ - steerState[leg].swingStartZ);

            yCmd  += liftHeightMm * liftFactor;
            rExtra = 8.0f * liftFactor;
        }
        else {
            // STANCE PHASE
            if (steerState[leg].inSwing) {
                steerState[leg].inSwing  = false;
                steerState[leg].currPhi0 = steerState[leg].targetPhi0;
            }
            const float rx = steerState[leg].lastFootX - effVx * dt;
            const float rz = steerState[leg].lastFootZ - effVz * dt;
            footX =  rx * cosStep + rz * sinStep;
            footZ = -rx * sinStep + rz * cosStep;
        }

        steerState[leg].lastFootX = footX;
        steerState[leg].lastFootZ = footZ;

        if (fabsf(steerState[leg].currPhi0 - steerState[leg].targetPhi0) > 0.02f)
            anyReorienting = true;

        const float tx   = (footX + comShiftX) - bodyPose.dx;
        const float tz   = footZ - bodyPose.dz;
        const float cmdX =  tx * cy + tz * sy;
        const float cmdZ = -tx * sy + tz * cy;
        yCmd = yCmd * cr * cp - cmdX * sr + cmdZ * sp;
        command_leg_body_xz_y(servoDriver, leg, cmdX, cmdZ, yCmd, rExtra);
    }

    const float stepDx   = effVx    * dt;
    const float stepDz   = effVz    * dt;
    const float stepDpsi = effOmega * dt;

    odomAccum.dx   += stepDx;
    odomAccum.dz   += stepDz;
    odomAccum.dpsi += stepDpsi;

    if (mode == MotionMode::GOTO_DELTA) {
        const float nx = remDxMm - stepDx;
        const float nz = remDzMm - stepDz;
        const float c  = cosf(stepDpsi);
        const float s  = sinf(stepDpsi);
        remDxMm        =  nx * c + nz * s;
        remDzMm        = -nx * s + nz * c;
        remDpsiRad    -= stepDpsi;
    }

    if (mode == MotionMode::STOPPING &&
        !anyReorienting &&
        fabsf(currentTwist.vx) < 0.5f &&
        fabsf(currentTwist.vz) < 0.5f &&
        fabsf(currentTwist.omega) < 0.005f) {
        bool allZero = true;
        for (const auto &i : steerState)
            if (fabsf(i.currPhi0) > 0.02f)
                allZero = false;
        if (allZero) {
            currentTwist = {0.0f, 0.0f, 0.0f};
            mode = MotionMode::IDLE;
            workspaceClamped = false;
            for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
                auto &s = steerState[leg];
                s.currPhi0 = 0.0f;
                s.inSwing  = false;
                kinematicsGetNeutralFootBody(leg, 0.0f, s.lastFootX, s.lastFootZ);
                s.swingStartX = s.lastFootX;
                s.swingStartZ = s.lastFootZ;
            }
            applyBodyPoseStatic();
        }
    }
}

void GaitController::GaitController::executeDirectLegs(const float dt) {
    if (directMode == DirectLegMode::POS_OFFSET) {
        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            if (!(directLegMask & (1 << leg))) continue;
            FootPosition neutralBody{};
            kinematicsGetNeutralFootBody(leg, 0.0f, neutralBody.x, neutralBody.z);
            neutralBody.y = Kinematics::HOME_Y;

            const FootPosition targetBody = {
                .x = neutralBody.x + directVectors[leg].x,
                .y = neutralBody.y + directVectors[leg].y,
                .z = neutralBody.z + directVectors[leg].z
            };
            FootPosition legPos{};
            bodyOffsetToLegPosition(leg, targetBody, legPos);
            servoDriver.setLegPosition(leg, legPos.x, legPos.y, legPos.z);
        }
    }
    else {
        const float cycleSec  = static_cast<float>(cycleMs) * 0.001f;
        const float stanceSec = (1.0f - swingRatio) * cycleSec;
        phase = fmodf(phase + dt / cycleSec, 1.0f);

        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            if (!(directLegMask & (1 << leg))) continue;
            float tgtPhi0 = 0.0f, dPhi = 0.0f;
            solveLegSteerAndSweep(
                leg, directVectors[leg].x, directVectors[leg].z,
                steerState[leg].currPhi0, stanceSec, tgtPhi0, dPhi
            );
            steerState[leg].targetPhi0 = tgtPhi0;

            float ntx = 0.0f, ntz = 0.0f;
            kinematicsGetNeutralFootBody(leg, tgtPhi0, ntx, ntz);
            const float hdx = 0.5f * directVectors[leg].x * stanceSec;
            const float hdz = 0.5f * directVectors[leg].z * stanceSec;

            const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);
            float footX = steerState[leg].lastFootX;
            float footZ = steerState[leg].lastFootZ;
            float yCmd  = Kinematics::HOME_Y + directVectors[leg].y;

            if (legPhase < swingRatio) {
                if (!steerState[leg].inSwing) {
                    steerState[leg].inSwing     = true;
                    steerState[leg].prevPhi0    = steerState[leg].currPhi0;
                    steerState[leg].swingStartX = steerState[leg].lastFootX;
                    steerState[leg].swingStartZ = steerState[leg].lastFootZ;
                }
                const float u          = legPhase / swingRatio;
                const float liftFactor = swing_lift_trapezoid(u);
                const float hPhi       = swing_phi_sweep(u);
                steerState[leg].currPhi0 = steerState[leg].prevPhi0 +
                                           hPhi * (steerState[leg].targetPhi0 - steerState[leg].prevPhi0);
                footX = steerState[leg].swingStartX + hPhi * ((ntx + hdx) - steerState[leg].swingStartX);
                footZ = steerState[leg].swingStartZ + hPhi * ((ntz + hdz) - steerState[leg].swingStartZ);
                yCmd += liftHeightMm * liftFactor;
            }
            else {
                if (steerState[leg].inSwing) {
                    steerState[leg].inSwing  = false;
                    steerState[leg].currPhi0 = steerState[leg].targetPhi0;
                }
                footX = steerState[leg].lastFootX - directVectors[leg].x * dt;
                footZ = steerState[leg].lastFootZ - directVectors[leg].z * dt;
            }
            steerState[leg].lastFootX = footX;
            steerState[leg].lastFootZ = footZ;
            command_leg_body_xz_y(servoDriver, leg, footX, footZ, yCmd, 0.0f);
        }
    }
}

void GaitController::GaitController::tick() {
    if (mode == MotionMode::IDLE) return;

    constexpr float dt = static_cast<float>(Timing::SUBOPERATION_TICK) * 0.001f;

    if (mode == MotionMode::DIRECT_LEGS) {
        executeDirectLegs(dt);
        return;
    }

    if (mode == MotionMode::GOTO_DELTA)
        updateGotoController();

    stepVelocityRamp(dt);
    executePhiDominantStep(dt);
}
