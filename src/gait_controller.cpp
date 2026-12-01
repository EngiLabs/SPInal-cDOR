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
}

void GaitController::GaitController::setGaitParams(const uint8_t type, const uint16_t newCycleMs, const float liftMm, const float shiftMm) {
    setType(type);
    if (newCycleMs >= 300 && newCycleMs <= 5000)
        cycleMs = newCycleMs;
    liftHeightMm = constrain(liftMm, 5.0f, 65.0f);
    comShiftMm   = constrain(shiftMm, 0.0f, 30.0f);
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

    for (auto &i : steerState)
        i = {
            .prevPhi0   = 0.0f,
            .currPhi0   = 0.0f,
            .targetPhi0 = 0.0f,
            .inSwing    = false
        };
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

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float bx, bz;
        kinematicsGetNeutralFootBody(leg, steerState[leg].currPhi0, bx, bz);
        const float px = bx - bodyPose.dx;
        const float py = Kinematics::HOME_Y - bodyPose.dy;
        const float pz = bz - bodyPose.dz;

        const float yRot = py * cr * cp - px * sr + pz * sp;
        const float rHoriz = constrain(sqrtf(px * px + pz * pz), Kinematics::R_MIN, Kinematics::R_MAX);

        float alpha, beta;
        if (solvePlanar(rHoriz - Kinematics::L0, constrain(yRot, Kinematics::Y_MIN, Kinematics::Y_MAX), alpha, beta) == IkStatus::OK) {
            servoDriver.setLegAngles(leg, {
                .phi   = steerState[leg].currPhi0 - bodyPose.yaw,
                .alpha = alpha,
                .beta  = beta
            });
        }
    }
}

void GaitController::GaitController::executePhiDominantStep(const float dt) {
    const float cycleSec   = static_cast<float>(cycleMs) * 0.001f;
    const float stanceSec  = (1.0f - swingRatio) * cycleSec;

    phase = fmodf(phase + dt / cycleSec, 1.0f);

    float signedDeltaPhi[Servos::LEGS]{};
    float targetPhi0[Servos::LEGS]{};
    float lambda = 1.0f;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float bx, bz;
        kinematicsGetNeutralFootBody(leg, steerState[leg].currPhi0, bx, bz);

        const float wx = currentTwist.vx - currentTwist.omega * bz;
        const float wz = currentTwist.vz + currentTwist.omega * bx;

        if (mode == MotionMode::STOPPING &&
            fabsf(currentTwist.vx) < 1.0f &&
            fabsf(currentTwist.vz) < 1.0f &&
            fabsf(currentTwist.omega) < 0.01f) {
            targetPhi0[leg]     = 0.0f;
            signedDeltaPhi[leg] = 0.0f;
        }
        else
            solveLegSteerAndSweep(
                leg, wx, wz, steerState[leg].currPhi0, stanceSec,
                targetPhi0[leg], signedDeltaPhi[leg]
            );
        steerState[leg].targetPhi0 = targetPhi0[leg];

        const float amp = fabsf(signedDeltaPhi[leg]);
        if (amp > 1e-4f) {
            if (amp * lambda > Gait::MAX_DELTA_PHI_RAD)
                lambda = Gait::MAX_DELTA_PHI_RAD / amp;
            const auto &cfg = Chassis::LEGS[leg];
            const float center = steerState[leg].currPhi0;
            const float roomHi = cfg.phiMaxRad - center;
            const float roomLo = center - cfg.phiMinRad;
            const float room   = max(0.0f, min(roomHi, roomLo));
            if (amp * lambda > room)
                lambda = room / amp;
        }
    }

    workspaceClamped = lambda < 0.99f;

    float comShiftR[Servos::LEGS] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (swingRatio < 0.40f && comShiftMm > 0.1f) {
        for (uint8_t sLeg = 0; sLeg < Servos::LEGS; sLeg++) {
            const float lp = fmodf(phase + legPhaseOffsets[sLeg], 1.0f);
            if (lp < swingRatio) {
                const float u = lp / swingRatio;
                const float shift = comShiftMm * sinf(u * Kinematics::K_PI);
                const bool swingIsRight = Chassis::LEGS[sLeg].isRight;
                for (uint8_t k = 0; k < Servos::LEGS; k++)
                    comShiftR[k] += Chassis::LEGS[k].isRight == swingIsRight ? shift : -shift;
                break;
            }
        }
    }

    const float cr = cosf(bodyPose.roll);
    const float sr = sinf(bodyPose.roll);
    const float cp = cosf(bodyPose.pitch);
    const float sp = sinf(bodyPose.pitch);

    bool anyReorienting = false;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);
        const float effDelta = signedDeltaPhi[leg] * lambda;

        float phiCmd = 0.0f;
        float rCmd   = Kinematics::HOME_R + comShiftR[leg];
        float yCmd   = Kinematics::HOME_Y - bodyPose.dy;

        if (legPhase < swingRatio) {
            // SWING PHASE
            if (!steerState[leg].inSwing) {
                steerState[leg].inSwing  = true;
                steerState[leg].prevPhi0 = steerState[leg].currPhi0;
            }
            const float u = legPhase / swingRatio;
            const float h = smoothstep01(u);

            steerState[leg].currPhi0 = steerState[leg].prevPhi0 + h * (steerState[leg].targetPhi0 - steerState[leg].prevPhi0);

            phiCmd = steerState[leg].currPhi0 + (2.0f * h - 1.0f) * effDelta;
            const float sinHalf = sinf(u * Kinematics::K_PI);
            const float liftFactor = sinHalf * sinHalf;
            yCmd  += liftHeightMm * liftFactor;
            rCmd  += 8.0f * liftFactor;
        }
        else {
            // STANCE PHASE
            if (steerState[leg].inSwing) {
                steerState[leg].inSwing  = false;
                steerState[leg].currPhi0 = steerState[leg].targetPhi0;
            }
            const float u = (legPhase - swingRatio) / (1.0f - swingRatio);
            const float sweepOffset = (1.0f - 2.0f * u) * effDelta;
            phiCmd = steerState[leg].currPhi0 + sweepOffset;

            const float cosSweep = cosf(sweepOffset);
            if (cosSweep > 0.7f)
                rCmd = rCmd / cosSweep;
        }

        if (fabsf(steerState[leg].currPhi0 - steerState[leg].targetPhi0) > 0.02f)
            anyReorienting = true;

        float bx, bz;
        kinematicsGetNeutralFootBody(leg, phiCmd, bx, bz);
        yCmd = yCmd * cr * cp - (bx - bodyPose.dx) * sr + (bz - bodyPose.dz) * sp;

        rCmd = constrain(rCmd, Kinematics::R_MIN, Kinematics::R_MAX);
        yCmd = constrain(yCmd, Kinematics::Y_MIN, Kinematics::Y_MAX);

        float alpha, beta;
        if (solvePlanar(rCmd - Kinematics::L0, yCmd, alpha, beta) == IkStatus::OK)
            servoDriver.setLegAngles(leg, {
                .phi   = phiCmd - bodyPose.yaw,
                .alpha = alpha,
                .beta  = beta
            });
    }

    const float effVx    = currentTwist.vx    * lambda;
    const float effVz    = currentTwist.vz    * lambda;
    const float effOmega = currentTwist.omega * lambda;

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
            dPhi = constrain(dPhi, -Gait::MAX_DELTA_PHI_RAD, Gait::MAX_DELTA_PHI_RAD);
            steerState[leg].targetPhi0 = tgtPhi0;

            const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);
            float phiCmd         = 0.0f;
            float yCmd           = Kinematics::HOME_Y + directVectors[leg].y;

            if (legPhase < swingRatio) {
                if (!steerState[leg].inSwing) {
                    steerState[leg].inSwing  = true;
                    steerState[leg].prevPhi0 = steerState[leg].currPhi0;
                }
                const float u = legPhase / swingRatio;
                const float h = smoothstep01(u);
                steerState[leg].currPhi0 = steerState[leg].prevPhi0 +
                                           h * (steerState[leg].targetPhi0 - steerState[leg].prevPhi0);
                phiCmd = steerState[leg].currPhi0 + (2.0f * h - 1.0f) * dPhi;
                const float s = sinf(u * Kinematics::K_PI);
                yCmd += liftHeightMm * (s * s);
            }
            else {
                if (steerState[leg].inSwing) {
                    steerState[leg].inSwing  = false;
                    steerState[leg].currPhi0 = steerState[leg].targetPhi0;
                }
                const float u = (legPhase - swingRatio) / (1.0f - swingRatio);
                phiCmd = steerState[leg].currPhi0 + (1.0f - 2.0f * u) * dPhi;
            }

            float alpha, beta;
            if (solvePlanar(Kinematics::HOME_R - Kinematics::L0, constrain(yCmd, Kinematics::Y_MIN, Kinematics::Y_MAX), alpha, beta) == IkStatus::OK)
                servoDriver.setLegAngles(leg, {.phi = phiCmd, .alpha = alpha, .beta = beta});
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
