#ifndef GAIT_CONTROLLER_H
#define GAIT_CONTROLLER_H

#include "config.h"
#include "motion_types.h"
#include "servo_driver.h"
#include <stdint.h>

namespace GaitController {
    class GaitController {
    public:
        explicit GaitController(ServoDriver::Driver &driver);

        void setGaitParams(uint8_t type, uint16_t newCycleMs, float liftMm, float shiftMm);
        void setType(uint8_t type);

        void setTwist(float vxMms, float vzMms, float omegaRadS);
        void setGotoDelta(float dxMm, float dzMm, float dpsiRad, float maxVMms);
        void setBodyPose(const BodyPose &pose);
        void setLegVectors(uint8_t legMask, DirectLegMode mode, const FootPosition vecs[Servos::LEGS]);
        void setPoseAngles(const float anglesDeg[Servos::COUNT]);

        void stop(bool immediate = false);
        void resetToHome();
        void tick();

        void popOdometryDelta(OdometryDelta &out);
        void resetOdometry();

        bool isActive() const;
        uint8_t getStatusFlags() const;

    private:
        void enterActiveMotion();
        void stepVelocityRamp(float dt);
        void updateGotoController();
        static float computeStepLambda(float rawDx, float rawDz, float rawDpsi, float swingSec, float comMargin) ;
        void applyStepOdometry(float stepDx, float stepDz, float stepDpsi, float cosStep, float sinStep);
        void executePushStep(float dt);
        void executeContinuousStep(float dt);
        void executeDirectLegs(float dt);
        void executePoseAngles(float dt);
        void applyBodyPoseStatic() const;
        void commandLegWithBodyPose(uint8_t leg, float footX, float footZ, float comShiftX, float baseY, float rExtra) const;

        ServoDriver::Driver &servoDriver;

        MotionMode mode = MotionMode::IDLE;
        uint8_t gaitType = Gait::PUSH;
        uint16_t cycleMs = Gait::DEFAULT_CYCLE_MS;
        float liftHeightMm = Gait::LIFT_HEIGHT;
        float comShiftMm = Gait::DEFAULT_COM_SHIFT_MM;
        float swingRatio = 0.15f;
        float legPhaseOffsets[Servos::LEGS] = {0.75f, 0.25f, 0.0f, 0.5f};

        float phase = 0.0f;
        bool workspaceClamped = false;

        bool pushTransferLatched = false;
        bool pushHasLatchedStep = false;
        bool pushFirstRight = true;
        uint8_t pushOrder[Servos::LEGS] = {
            Servos::LEG_RB, Servos::LEG_RF, Servos::LEG_LB, Servos::LEG_LF
        };
        float pushLatchedDx = 0.0f;
        float pushLatchedDz = 0.0f;
        float pushLatchedDpsi = 0.0f;
        float lastPushProgress = 0.5f;

        BodyTwist targetTwist{
            .vx    = 0.0f,
            .vz    = 0.0f,
            .omega = 0.0f
        };
        BodyTwist currentTwist{
            .vx    = 0.0f,
            .vz    = 0.0f,
            .omega = 0.0f
        };
        BodyPose bodyPose{
            .dx    = 0.0f,
            .dy    = 0.0f,
            .dz    = 0.0f,
            .roll  = 0.0f,
            .pitch = 0.0f,
            .yaw   = 0.0f
        };

        // local GOTO_DELTA remaining error
        float remDxMm = 0.0f;
        float remDzMm = 0.0f;
        float remDpsiRad = 0.0f;
        float gotoMaxVMms = 80.0f;

        LegTrackState legState[Servos::LEGS]{};

        uint8_t directLegMask = 0;
        DirectLegMode directMode = DirectLegMode::POS_OFFSET;
        FootPosition directVectors[Servos::LEGS]{};

        float poseCurrentDeg[Servos::COUNT]{};
        float poseVelocityDegS[Servos::COUNT]{};
        float poseTargetDeg[Servos::COUNT]{};

        OdometryDelta odomAccum{
            .dx   = 0.0f,
            .dz   = 0.0f,
            .dpsi = 0.0f
        };
    };
}

#endif
