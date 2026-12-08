#include "gait_controller.h"

#include "config.h"
#include "kinematics.h"

#include <Arduino.h>
#include <math.h>


namespace {
    constexpr float P_PUSH_END   = Gait::PUSH_DUTY_RATIO; // 0.28: all 4 feet push body
    constexpr float P_SHIFT1_END = 0.32f;                 // 0.28..0.32: 4-foot CoM shift to side 1
    constexpr float P_LEG0_END   = 0.47f;                 // 0.32..0.47: leg 0 swings (15%)
    constexpr float P_LEG1_END   = 0.62f;                 // 0.47..0.62: leg 1 swings (15%)
    constexpr float P_SHIFT2_END = 0.66f;                 // 0.62..0.66: 4-foot CoM shift to side 2
    constexpr float P_LEG2_END   = 0.81f;                 // 0.66..0.81: leg 2 swings (15%)
    constexpr float P_LEG3_END   = 0.96f;                 // 0.81..0.96: leg 3 swings (15%)
    constexpr float LEG_SWING_W  = 0.15f;                 // 0.96..1.00: 4-foot CoM return to center

    float move_towards(const float current, const float target, const float maxDelta) {
        if (target > current + maxDelta) return current + maxDelta;
        if (target < current - maxDelta) return current - maxDelta;
        return target;
    }

    float clampf(const float v, const float lo, const float hi) {
        return v < lo ? lo : v > hi ? hi : v;
    }

    float smoothstep01(const float u) {
        if (u <= 0.0f) return 0.0f;
        if (u >= 1.0f) return 1.0f;
        return u * u * (3.0f - 2.0f * u);
    }

    // C1 rounded-linear ramp on [0..1]: f(0)=0, f(0.5)=0.5, f(1)=1, peak derivative = 1.18
    float rounded_ramp01(const float u) {
        if (u <= 0.0f) return 0.0f;
        if (u >= 1.0f) return 1.0f;
        constexpr float B     = 0.15f;
        constexpr float DENOM = 2.0f * B * (1.0f - B);
        if (u < B) return (u * u) / DENOM;
        if (u > 1.0f - B) {
            const float d = 1.0f - u;
            return 1.0f - (d * d) / DENOM;
        }
        return (u - 0.5f * B) / (1.0f - B);
    }

    float swing_lift_trapezoid(const float u) {
        if (u <= 0.0f || u >= 1.0f) return 0.0f;
        if (u < 0.18f) return smoothstep01(u / 0.18f);
        if (u < 0.80f) return 1.0f;
        return 1.0f - smoothstep01((u - 0.80f) / 0.20f);
    }

    float swing_sweep_ramp(const float u) {
        return rounded_ramp01((u - 0.08f) / 0.72f);
    }

    // CoM wave in [-1..+1] for CREEP (right in [0..0.5), left in [0.5..1))
    float creep_com_wave(const float p) {
        if (p < 0.04f) return -1.0f + 2.0f * smoothstep01((p + 0.04f) / 0.08f);
        if (p < 0.46f) return  1.0f;
        if (p < 0.54f) return  1.0f - 2.0f * smoothstep01((p - 0.46f) / 0.08f);
        if (p < 0.96f) return -1.0f;
        return -1.0f + 2.0f * smoothstep01((p - 0.96f) / 0.08f);
    }

    uint16_t min_cycle_for_type(const uint8_t type) {
        switch (static_cast<Gait::Type>(type)) {
            case Gait::TROT:  return Gait::MIN_TROT_CYCLE_MS;
            case Gait::CREEP: return Gait::MIN_CREEP_CYCLE_MS;
            case Gait::PUSH:
            default:          return Gait::MIN_PUSH_CYCLE_MS;
        }
    }
}


GaitController::GaitController::GaitController(ServoDriver::Driver &driver) : servoDriver(driver) {
    setType(Gait::PUSH);
    resetToHome();
}

void GaitController::GaitController::setType(const uint8_t type) {
    const uint8_t nextType = type <= Gait::CREEP ? type : static_cast<uint8_t>(Gait::PUSH);
    const bool changed     = (nextType != gaitType);
    gaitType               = nextType;

    switch (static_cast<Gait::Type>(gaitType)) {
        case Gait::TROT:
            swingRatio  = 0.50f;
            cycleMs     = Gait::DEFAULT_TROT_CYCLE_MS;
            comShiftMm  = 0.0f;
            legPhaseOffsets[Servos::LEG_LF] = 0.0f;
            legPhaseOffsets[Servos::LEG_RB] = 0.0f;
            legPhaseOffsets[Servos::LEG_RF] = 0.5f;
            legPhaseOffsets[Servos::LEG_LB] = 0.5f;
            break;

        case Gait::CREEP:
            swingRatio  = 0.25f;
            cycleMs     = Gait::DEFAULT_CREEP_CYCLE_MS;
            comShiftMm  = Gait::DEFAULT_COM_SHIFT_MM;
            // phase 0->1: RB [0..0.25) -> RF [0.25..0.5) -> LB [0.5..0.75) -> LF [0.75..1)
            legPhaseOffsets[Servos::LEG_RB] = 0.00f;
            legPhaseOffsets[Servos::LEG_RF] = 0.75f;
            legPhaseOffsets[Servos::LEG_LB] = 0.50f;
            legPhaseOffsets[Servos::LEG_LF] = 0.25f;
            break;

        case Gait::PUSH:
        default:
            swingRatio  = LEG_SWING_W;
            cycleMs     = Gait::DEFAULT_CYCLE_MS;
            comShiftMm  = Gait::DEFAULT_COM_SHIFT_MM;
            legPhaseOffsets[Servos::LEG_RB] = 0.00f;
            legPhaseOffsets[Servos::LEG_RF] = 0.75f;
            legPhaseOffsets[Servos::LEG_LB] = 0.50f;
            legPhaseOffsets[Servos::LEG_LF] = 0.25f;
            break;
    }

    if (changed) {
        pushTransferLatched = false;
        pushHasLatchedStep  = false;
        for (auto &s : legState) s.inSwing = false;
        if (mode != MotionMode::IDLE && gaitType == Gait::PUSH)
            phase = P_PUSH_END;
    }
}

void GaitController::GaitController::setGaitParams(
    const uint8_t type,
    const uint16_t newCycleMs,
    const float liftMm,
    const float shiftMm
) {
    setType(type);
    const uint16_t minCycle = min_cycle_for_type(gaitType);
    if (newCycleMs >= 300 && newCycleMs <= 5000)
        cycleMs = newCycleMs < minCycle ? minCycle : newCycleMs;
    liftHeightMm = constrain(liftMm, 5.0f, 35.0f);
    comShiftMm   = constrain(shiftMm, 0.0f, Gait::MAX_COM_SHIFT_MM);
}

void GaitController::GaitController::enterActiveMotion() {
    if (mode == MotionMode::IDLE) {
        if (gaitType == Gait::PUSH) {
            phase               = 0.5f * P_PUSH_END;
            lastPushProgress    = 0.5f;
            pushTransferLatched = false;
            pushHasLatchedStep  = false;
        }
        else
            phase = 0.0f;
    }
}

void GaitController::GaitController::setTwist(const float vxMms, const float vzMms, const float omegaRadS) {
    targetTwist.vx    = constrain(vxMms,     -Gait::MAX_VX_MMS,     Gait::MAX_VX_MMS);
    targetTwist.vz    = constrain(vzMms,     -Gait::MAX_VZ_MMS,     Gait::MAX_VZ_MMS);
    targetTwist.omega = constrain(omegaRadS, -Gait::MAX_OMEGA_RADS, Gait::MAX_OMEGA_RADS);

    const bool nonZero = fabsf(targetTwist.vx) > 0.5f ||
                         fabsf(targetTwist.vz) > 0.5f ||
                         fabsf(targetTwist.omega) > 1e-3f;
    if (nonZero) {
        enterActiveMotion();
        mode = MotionMode::TWIST;
    }
    else if (mode == MotionMode::TWIST || mode == MotionMode::GOTO_DELTA)
        mode = MotionMode::STOPPING;
}

void GaitController::GaitController::setGotoDelta(const float dxMm, const float dzMm, const float dpsiRad, const float maxVMms) {
    remDxMm     = dxMm;
    remDzMm     = dzMm;
    remDpsiRad  = dpsiRad;
    gotoMaxVMms = constrain(maxVMms, 15.0f, Gait::MAX_VZ_MMS);
    enterActiveMotion();
    mode = MotionMode::GOTO_DELTA;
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

void GaitController::GaitController::setPoseAngles(const float anglesDeg[Servos::COUNT]) {
    targetTwist         = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    currentTwist        = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    remDxMm             = remDzMm = remDpsiRad = 0.0f;
    workspaceClamped    = false;
    pushTransferLatched = false;
    pushHasLatchedStep  = false;

    if (mode != MotionMode::POSE_ANGLES) {
        servoDriver.getAllAnglesDeg(poseCurrentDeg);
        for (uint8_t i = 0; i < Servos::COUNT; i++)
            poseVelocityDegS[i] = 0.0f;
    }

    for (uint8_t i = 0; i < Servos::COUNT; i++)
        poseTargetDeg[i] = anglesDeg[i];

    mode = MotionMode::POSE_ANGLES;
}

void GaitController::GaitController::stop(const bool immediate) {
    targetTwist = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    remDxMm = remDzMm = remDpsiRad = 0.0f;

    if (immediate || mode == MotionMode::DIRECT_LEGS || mode == MotionMode::POSE_ANGLES || mode == MotionMode::IDLE) {
        currentTwist        = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
        mode                = MotionMode::IDLE;
        workspaceClamped    = false;
        pushTransferLatched = false;
        pushHasLatchedStep  = false;
        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            auto &s = legState[leg];
            s.inSwing = false;
            kinematicsGetNeutralFootBody(leg, s.footX, s.footZ);
            s.swingStartX = s.footX;
            s.swingStartZ = s.footZ;
        }
        applyBodyPoseStatic();
    }
    else
        mode = MotionMode::STOPPING;
}

void GaitController::GaitController::resetToHome() {
    targetTwist         = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    currentTwist        = {.vx = 0.0f, .vz = 0.0f, .omega = 0.0f};
    bodyPose            = {.dx = 0.0f, .dy = 0.0f, .dz = 0.0f, .roll = 0.0f, .pitch = 0.0f, .yaw = 0.0f};
    remDxMm             = remDzMm = remDpsiRad = 0.0f;
    phase               = 0.0f;
    workspaceClamped    = false;
    pushTransferLatched = false;
    pushHasLatchedStep  = false;
    lastPushProgress    = 0.5f;
    mode                = MotionMode::IDLE;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float nx = 0.0f, nz = 0.0f;
        kinematicsGetNeutralFootBody(leg, nx, nz);
        legState[leg] = {
            .swingStartX = nx,
            .swingStartZ = nz,
            .footX       = nx,
            .footZ       = nz,
            .inSwing     = false
        };
    }
}

void GaitController::GaitController::popOdometryDelta(OdometryDelta &out) {
    out       = odomAccum;
    odomAccum = {.dx = 0.0f, .dz = 0.0f, .dpsi = 0.0f};
}

void GaitController::GaitController::resetOdometry() {
    odomAccum = {.dx = 0.0f, .dz = 0.0f, .dpsi = 0.0f};
}

bool GaitController::GaitController::isActive() const {
    return mode != MotionMode::IDLE;
}

uint8_t GaitController::GaitController::getStatusFlags() const {
    uint8_t flags = 0;
    if (mode != MotionMode::IDLE)       flags |= 1 << 0;
    if (mode == MotionMode::GOTO_DELTA) flags |= 1 << 1;
    if (workspaceClamped)               flags |= 1 << 2;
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

    targetTwist = {.vx = vx, .vz = vz, .omega = omega};
}

void GaitController::GaitController::commandLegWithBodyPose(const uint8_t leg, const float footX, const float footZ, const float comShiftX, const float baseY, const float rExtra) const {
    const auto &cfg = Chassis::LEGS[leg];

    const float cr = cosf(bodyPose.roll);
    const float sr = sinf(bodyPose.roll);
    const float cp = cosf(bodyPose.pitch);
    const float sp = sinf(bodyPose.pitch);
    const float cy = cosf(bodyPose.yaw);
    const float sy = sinf(bodyPose.yaw);

    const float tx   = (footX + comShiftX) - bodyPose.dx;
    const float tz   = footZ - bodyPose.dz;
    const float cmdX =  tx * cy + tz * sy;
    const float cmdZ = -tx * sy + tz * cy;
    const float yRot = baseY * cr * cp - cmdX * sr + cmdZ * sp;

    float xLeg = 0.0f, zLeg = 0.0f;
    bodyXZToLegXZ(leg, cmdX, cmdZ, xLeg, zLeg);
    const float phiCmd = clampf(atan2f(xLeg, zLeg), cfg.phiMinRad, cfg.phiMaxRad);
    const float rCmd   = clampf(sqrtf(xLeg * xLeg + zLeg * zLeg) + rExtra, Kinematics::R_MIN, Kinematics::R_MAX);
    const float ySafe  = clampf(yRot, Kinematics::Y_MIN, Kinematics::Y_MAX);

    float alpha, beta;
    solvePlanarClamped(rCmd - Kinematics::L0, ySafe, alpha, beta);
    servoDriver.setLegAngles(leg, {.phi = phiCmd, .alpha = alpha, .beta = beta});
}

void GaitController::GaitController::applyBodyPoseStatic() const {
    const float baseY = Kinematics::HOME_Y - bodyPose.dy;
    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float bx = 0.0f, bz = 0.0f;
        kinematicsGetNeutralFootBody(leg, bx, bz);
        commandLegWithBodyPose(leg, bx, bz, 0.0f, baseY, 0.0f);
    }
}

float GaitController::GaitController::computeStepLambda(
    const float rawDx,
    const float rawDz,
    const float rawDpsi,
    const float swingSec,
    const float comMargin
) {
    const float maxHalfByReach = clampf(Kinematics::MAX_STEP_RADIUS_MM - 0.71f * comMargin, 10.0f, Kinematics::MAX_STEP_RADIUS_MM);
    const float maxHalfBySpeed = 0.36f * swingSec * Gait::MAX_SWING_SPEED_MMS / 1.18f;
    const float limitR         = maxHalfByReach < maxHalfBySpeed ? maxHalfByReach : maxHalfBySpeed;

    float maxDistSq = 0.0f;
    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        float x0 = 0.0f, z0 = 0.0f;
        kinematicsGetNeutralFootBody(leg, x0, z0);
        const float hx = 0.5f * (rawDx - rawDpsi * z0);
        const float hz = 0.5f * (rawDz + rawDpsi * x0);
        const float d2 = hx * hx + hz * hz;
        if (d2 > maxDistSq) maxDistSq = d2;
    }

    if (maxDistSq <= limitR * limitR || maxDistSq < 1e-6f)
        return 1.0f;
    return limitR / sqrtf(maxDistSq);
}

void GaitController::GaitController::applyStepOdometry(
    const float stepDx,
    const float stepDz,
    const float stepDpsi,
    const float cosStep,
    const float sinStep
) {
    odomAccum.dx   += stepDx;
    odomAccum.dz   += stepDz;
    odomAccum.dpsi += stepDpsi;

    if (mode == MotionMode::GOTO_DELTA) {
        const float nx = remDxMm - stepDx;
        const float nz = remDzMm - stepDz;
        remDxMm        =  nx * cosStep + nz * sinStep;
        remDzMm        = -nx * sinStep + nz * cosStep;
        remDpsiRad    -= stepDpsi;
    }
}

void GaitController::GaitController::executePushStep(const float dt) {
    const float cycleSec = static_cast<float>(cycleMs) * 0.001f;
    const float baseY    = Kinematics::HOME_Y - bodyPose.dy;

    phase += dt / cycleSec;
    const bool wrapped = phase >= 1.0f;
    if (wrapped) phase = fmodf(phase, 1.0f);

    const bool stoppingZero = mode == MotionMode::STOPPING &&
            fabsf(currentTwist.vx) < 1.0f &&
            fabsf(currentTwist.vz) < 1.0f &&
            fabsf(currentTwist.omega) < 0.01f;

    if (wrapped && stoppingZero && pushTransferLatched &&
        fabsf(pushLatchedDx) < 0.5f && fabsf(pushLatchedDz) < 0.5f && fabsf(pushLatchedDpsi) < 0.005f) {
        stop(true);
        return;
    }

    if (phase < P_PUSH_END) {
        // ====================================================================
        // STAGE 1: SYNCHRONOUS 4-LEG BODY PROPULSION
        // ====================================================================
        if (wrapped) {
            lastPushProgress    = 0.0f;
            pushTransferLatched = false;
        }

        float pushDx = 0.0f, pushDz = 0.0f, pushDpsi = 0.0f;
        if (pushHasLatchedStep) {
            pushDx   = pushLatchedDx;
            pushDz   = pushLatchedDz;
            pushDpsi = pushLatchedDpsi;
        }
        else if (!stoppingZero) {
            const float rawDx    = currentTwist.vx    * cycleSec;
            const float rawDz    = currentTwist.vz    * cycleSec;
            const float rawDpsi  = currentTwist.omega * cycleSec;
            const float swingSec = LEG_SWING_W * cycleSec;
            const float lambda   = computeStepLambda(rawDx, rawDz, rawDpsi, swingSec, comShiftMm);
            workspaceClamped     = (lambda < 0.99f);
            pushDx               = lambda * rawDx;
            pushDz               = lambda * rawDz;
            pushDpsi             = lambda * rawDpsi;
        }

        const float uPush        = phase / P_PUSH_END;
        const float currProgress = rounded_ramp01(uPush);
        float dS                 = currProgress - lastPushProgress;
        if (dS < 0.0f) dS = 0.0f;
        lastPushProgress = currProgress;

        const float stepDx   = dS * pushDx;
        const float stepDz   = dS * pushDz;
        const float stepDpsi = dS * pushDpsi;
        const float cosStep  = cosf(stepDpsi);
        const float sinStep  = sinf(stepDpsi);

        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            legState[leg].inSwing = false;
            const float rx = legState[leg].footX - stepDx;
            const float rz = legState[leg].footZ - stepDz;
            legState[leg].footX =  rx * cosStep + rz * sinStep;
            legState[leg].footZ = -rx * sinStep + rz * cosStep;
            commandLegWithBodyPose(leg, legState[leg].footX, legState[leg].footZ, 0.0f, baseY, 0.0f);
        }

        applyStepOdometry(stepDx, stepDz, stepDpsi, cosStep, sinStep);
    }
    else {
        if (!pushTransferLatched) {
            lastPushProgress = 1.0f;
            if (stoppingZero)
                pushLatchedDx = pushLatchedDz = pushLatchedDpsi = 0.0f;
            else {
                const float rawDx    = currentTwist.vx    * cycleSec;
                const float rawDz    = currentTwist.vz    * cycleSec;
                const float rawDpsi  = currentTwist.omega * cycleSec;
                const float swingSec = LEG_SWING_W * cycleSec;
                const float lambda   = computeStepLambda(rawDx, rawDz, rawDpsi, swingSec, comShiftMm);
                workspaceClamped     = (lambda < 0.99f);
                pushLatchedDx        = lambda * rawDx;
                pushLatchedDz        = lambda * rawDz;
                pushLatchedDpsi      = lambda * rawDpsi;
            }

            float rightNeutralX = 0.0f, rightNeutralZ = 0.0f;
            kinematicsGetNeutralFootBody(Servos::LEG_RF, rightNeutralX, rightNeutralZ);
            pushFirstRight       = pushLatchedDx <= 0.0f;
            const bool rearRight = pushLatchedDz + pushLatchedDpsi * rightNeutralX >= 0.0f,
                       rearLeft  = pushLatchedDz - pushLatchedDpsi * rightNeutralX >= 0.0f;
            const uint8_t r0     = rearRight ? Servos::LEG_RB : Servos::LEG_RF,
                          r1     = rearRight ? Servos::LEG_RF : Servos::LEG_RB,
                          l0     = rearLeft  ? Servos::LEG_LB : Servos::LEG_LF,
                          l1     = rearLeft  ? Servos::LEG_LF : Servos::LEG_LB;
            if (pushFirstRight) {
                pushOrder[0] = r0;
                pushOrder[1] = r1;
                pushOrder[2] = l0;
                pushOrder[3] = l1;
            }
            else {
                pushOrder[0] = l0;
                pushOrder[1] = l1;
                pushOrder[2] = r0;
                pushOrder[3] = r1;
            }
            pushTransferLatched = true;
            pushHasLatchedStep  = true;
        }
        else if (stoppingZero && phase < P_SHIFT1_END)
            pushLatchedDx = pushLatchedDz = pushLatchedDpsi = 0.0f;

        const float shift1 = pushFirstRight ? comShiftMm : -comShiftMm;
        const float shift2 = -shift1;
        float comShiftX    = 0.0f;
        int8_t activeSlot  = -1;
        float uSwing       = 0.0f;

        if (phase < P_SHIFT1_END)
            comShiftX = smoothstep01((phase - P_PUSH_END) / (P_SHIFT1_END - P_PUSH_END)) * shift1;
        else if (phase < P_LEG0_END) {
            comShiftX  = shift1;
            activeSlot = 0;
            uSwing     = (phase - P_SHIFT1_END) / LEG_SWING_W;
        }
        else if (phase < P_LEG1_END) {
            comShiftX  = shift1;
            activeSlot = 1;
            uSwing     = (phase - P_LEG0_END) / LEG_SWING_W;
        }
        else if (phase < P_SHIFT2_END)
            comShiftX = shift1 + smoothstep01((phase - P_LEG1_END) / (P_SHIFT2_END - P_LEG1_END)) * (shift2 - shift1);
        else if (phase < P_LEG2_END) {
            comShiftX  = shift2;
            activeSlot = 2;
            uSwing     = (phase - P_SHIFT2_END) / LEG_SWING_W;
        }
        else if (phase < P_LEG3_END) {
            comShiftX  = shift2;
            activeSlot = 3;
            uSwing     = (phase - P_LEG2_END) / LEG_SWING_W;
        }
        else
            comShiftX = shift2 * (1.0f - smoothstep01((phase - P_LEG3_END) / (1.0f - P_LEG3_END)));

        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            auto &st = legState[leg];
            if (activeSlot >= 0 && pushOrder[activeSlot] == leg) {
                if (!st.inSwing) {
                    st.inSwing     = true;
                    st.swingStartX = st.footX;
                    st.swingStartZ = st.footZ;
                }
                float targetX = 0.0f, targetZ = 0.0f;
                kinematicsSe2FootFromNeutral(leg, +0.5f, pushLatchedDx, pushLatchedDz, pushLatchedDpsi, targetX, targetZ);

                const float lift = swing_lift_trapezoid(uSwing);
                const float h    = swing_sweep_ramp(uSwing);
                st.footX = st.swingStartX + h * (targetX - st.swingStartX);
                st.footZ = st.swingStartZ + h * (targetZ - st.swingStartZ);

                commandLegWithBodyPose(
                    leg,
                    st.footX,
                    st.footZ,
                    comShiftX,
                    baseY + liftHeightMm * lift,
                    Gait::SWING_RADIAL_EXTRA_MM * lift
                );
            }
            else {
                if (st.inSwing) {
                    st.inSwing = false;
                    kinematicsSe2FootFromNeutral(leg, +0.5f, pushLatchedDx, pushLatchedDz, pushLatchedDpsi, st.footX, st.footZ);
                }
                commandLegWithBodyPose(leg, st.footX, st.footZ, comShiftX, baseY, 0.0f);
            }
        }
    }
}

void GaitController::GaitController::executeContinuousStep(const float dt) {
    const float cycleSec  = static_cast<float>(cycleMs) * 0.001f;
    const float stanceSec = (1.0f - swingRatio) * cycleSec;
    const float swingSec  = swingRatio * cycleSec;
    const float baseY     = Kinematics::HOME_Y - bodyPose.dy;

    phase = fmodf(phase + dt / cycleSec, 1.0f);

    const bool stoppingZero = mode == MotionMode::STOPPING &&
                              fabsf(currentTwist.vx) < 1.0f &&
                              fabsf(currentTwist.vz) < 1.0f &&
                              fabsf(currentTwist.omega) < 0.01f;

    const float rawDx     = currentTwist.vx    * stanceSec;
    const float rawDz     = currentTwist.vz    * stanceSec;
    const float rawDpsi   = currentTwist.omega * stanceSec;
    const float comMargin = swingRatio < 0.40f ? comShiftMm : 0.0f;
    const float lambda    = stoppingZero ? 0.0f : computeStepLambda(rawDx, rawDz, rawDpsi, swingSec, comMargin);
    workspaceClamped      = !stoppingZero && lambda < 0.99f;

    const float effVx    = currentTwist.vx    * lambda;
    const float effVz    = currentTwist.vz    * lambda;
    const float effOmega = currentTwist.omega * lambda;

    const float stepDx   = effVx    * dt;
    const float stepDz   = effVz    * dt;
    const float stepDpsi = effOmega * dt;
    const float cosStep  = cosf(stepDpsi);
    const float sinStep  = sinf(stepDpsi);

    const float stanceDx   = effVx    * stanceSec;
    const float stanceDz   = effVz    * stanceSec;
    const float stanceDpsi = effOmega * stanceSec;

    const float comShiftX = swingRatio < 0.40f && comShiftMm > 0.1f ? comShiftMm * creep_com_wave(phase) : 0.0f;

    bool allNearNeutral = true;

    for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
        auto &st             = legState[leg];
        const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);

        if (legPhase < swingRatio) {
            if (!st.inSwing) {
                st.inSwing     = true;
                st.swingStartX = st.footX;
                st.swingStartZ = st.footZ;
            }
            const float u    = legPhase / swingRatio;
            const float lift = swing_lift_trapezoid(u);
            const float h    = swing_sweep_ramp(u);

            float targetX = 0.0f, targetZ = 0.0f;
            kinematicsSe2FootFromNeutral(leg, +0.5f, stanceDx, stanceDz, stanceDpsi, targetX, targetZ);

            st.footX = st.swingStartX + h * (targetX - st.swingStartX);
            st.footZ = st.swingStartZ + h * (targetZ - st.swingStartZ);

            commandLegWithBodyPose(
                leg,
                st.footX,
                st.footZ,
                comShiftX,
                baseY + liftHeightMm * lift,
                Gait::SWING_RADIAL_EXTRA_MM * lift
            );
            allNearNeutral = false;
        }
        else {
            if (st.inSwing) st.inSwing = false;
            const float rx = st.footX - stepDx;
            const float rz = st.footZ - stepDz;
            st.footX       =  rx * cosStep + rz * sinStep;
            st.footZ       = -rx * sinStep + rz * cosStep;

            commandLegWithBodyPose(leg, st.footX, st.footZ, comShiftX, baseY, 0.0f);

            float nx = 0.0f, nz = 0.0f;
            kinematicsGetNeutralFootBody(leg, nx, nz);
            if (fabsf(st.footX - nx) > 2.5f || fabsf(st.footZ - nz) > 2.5f)
                allNearNeutral = false;
        }
    }

    applyStepOdometry(stepDx, stepDz, stepDpsi, cosStep, sinStep);

    if (stoppingZero && allNearNeutral && fabsf(comShiftX) < 1.5f) {
        stop(true);
    }
}

void GaitController::GaitController::executeDirectLegs(const float dt) {
    if (directMode == DirectLegMode::POS_OFFSET) {
        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            if (!(directLegMask & (1 << leg))) continue;
            FootPosition neutralBody{};
            kinematicsGetNeutralFootBody(leg, neutralBody.x, neutralBody.z);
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
        const float effSwing  = gaitType == Gait::PUSH ? 0.25f : swingRatio;
        const float stanceSec = (1.0f - effSwing) * cycleSec;
        phase                 = fmodf(phase + dt / cycleSec, 1.0f);

        for (uint8_t leg = 0; leg < Servos::LEGS; leg++) {
            if (!(directLegMask & (1 << leg))) continue;
            auto &st = legState[leg];

            float ntx = 0.0f, ntz = 0.0f;
            kinematicsGetNeutralFootBody(leg, ntx, ntz);
            float hdx       = 0.5f * directVectors[leg].x * stanceSec;
            float hdz       = 0.5f * directVectors[leg].z * stanceSec;
            const float mag = sqrtf(hdx * hdx + hdz * hdz);
            if (mag > Kinematics::MAX_STEP_RADIUS_MM) {
                const float s = Kinematics::MAX_STEP_RADIUS_MM / mag;
                hdx *= s;
                hdz *= s;
            }

            const float legPhase = fmodf(phase + legPhaseOffsets[leg], 1.0f);
            const float yBase    = Kinematics::HOME_Y + directVectors[leg].y;

            if (legPhase < effSwing) {
                if (!st.inSwing) {
                    st.inSwing     = true;
                    st.swingStartX = st.footX;
                    st.swingStartZ = st.footZ;
                }
                const float u    = legPhase / effSwing;
                const float lift = swing_lift_trapezoid(u);
                const float h    = swing_sweep_ramp(u);
                st.footX = st.swingStartX + h * ((ntx + hdx) - st.swingStartX);
                st.footZ = st.swingStartZ + h * ((ntz + hdz) - st.swingStartZ);
                commandLegWithBodyPose(leg, st.footX, st.footZ, 0.0f, yBase + liftHeightMm * lift, 0.0f);
            }
            else {
                st.inSwing = false;
                st.footX  -= directVectors[leg].x * dt;
                st.footZ  -= directVectors[leg].z * dt;
                commandLegWithBodyPose(leg, st.footX, st.footZ, 0.0f, yBase, 0.0f);
            }
        }
    }
}

void GaitController::GaitController::executePoseAngles(const float dt) {
    bool allSettled = true;

    for (uint8_t i = 0; i < Servos::COUNT; i++) {
        constexpr float POSE_OMEGA_N     = 20.0f,
                        POSE_DECAY       = 0.67032005f,
                        MAX_SLEW_DEGS[3] = {
            155.0f, // phi
            450.0f, // alpha
            280.0f  // beta
        };
        const float err = poseCurrentDeg[i] - poseTargetDeg[i];
        const float v0  = poseVelocityDegS[i];
        const float c2  = v0 + POSE_OMEGA_N * err;

        float nextDeg = poseTargetDeg[i] + (err + c2 * dt) * POSE_DECAY;
        float nextVel = (v0 - POSE_OMEGA_N * c2 * dt) * POSE_DECAY;

        const float maxSlew = MAX_SLEW_DEGS[i % 3];
        const float maxStep = maxSlew * dt;
        const float delta   = nextDeg - poseCurrentDeg[i];
        if (delta > maxStep) {
            nextDeg = poseCurrentDeg[i] + maxStep;
            nextVel = maxSlew;
        }
        else if (delta < -maxStep) {
            nextDeg = poseCurrentDeg[i] - maxStep;
            nextVel = -maxSlew;
        }

        poseCurrentDeg[i]   = nextDeg;
        poseVelocityDegS[i] = clampf(nextVel, -maxSlew, maxSlew);

        if (fabsf(poseCurrentDeg[i] - poseTargetDeg[i]) > 0.05f || fabsf(poseVelocityDegS[i]) > 0.25f)
            allSettled = false;
    }

    if (allSettled) {
        for (uint8_t i = 0; i < Servos::COUNT; i++) {
            poseCurrentDeg[i]   = poseTargetDeg[i];
            poseVelocityDegS[i] = 0.0f;
        }
        servoDriver.setAllAngles(poseTargetDeg);
        mode = MotionMode::IDLE;
    }
    else
        servoDriver.setAllAngles(poseCurrentDeg);
}

void GaitController::GaitController::tick() {
    if (mode == MotionMode::IDLE) return;

    constexpr float dt = static_cast<float>(Timing::SUBOPERATION_TICK) * 0.001f;

    if (mode == MotionMode::POSE_ANGLES) {
        executePoseAngles(dt);
        return;
    }

    if (mode == MotionMode::DIRECT_LEGS) {
        executeDirectLegs(dt);
        return;
    }

    if (mode == MotionMode::GOTO_DELTA)
        updateGotoController();

    stepVelocityRamp(dt);

    if (gaitType == Gait::PUSH)
        executePushStep(dt);
    else
        executeContinuousStep(dt);
}
