#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include <stdint.h>
#include "config.h"
#include "kinematics.h"
#include "relaxable_servo.h"

namespace ServoDriver {
    struct LegServos {
        RelaxableShieldServo phi, beta;
        RelaxableStandardServo alpha;

        Servos::Calibration calibPhi{},
                            calibAlpha{},
                            calibBeta{};

        int16_t lastPhiUs   = -1;
        int16_t lastAlphaUs = -1;
        int16_t lastBetaUs  = -1;

        float lastPhiRad   = 0.0f;
        float lastAlphaRad = 0.0f;
        float lastBetaRad  = 0.0f;

        bool writeAngles(float phiRad, float alphaRad, float betaRad);
        void invalidateCache();
        void relax();
        void wake();
    };

    class Driver {
    public:
        Driver();
        void begin() const;

        bool setLegAngles(uint8_t legIndex, const LegAngles &angles);
        bool setLegPosition(uint8_t legIndex, float x, float y, float z);
        bool setLegPlanar(uint8_t legIndex, float R_total, float y);

        void setAllAngles(const float anglesDeg[Servos::COUNT]);
        void getAllAnglesDeg(float anglesDeg[Servos::COUNT]) const;

        void relax(uint8_t legIndex);
        void relaxAll();

        void wake(uint8_t legIndex);
        void wakeAll();

        void home();

        LegServos* getLeg(uint8_t legIndex);
        const LegServos* getLeg(uint8_t legIndex) const;

        LegServos RF;
        LegServos LF;
        LegServos RB;
        LegServos LB;

        RelaxableStandardServo &RF_alpha;
        RelaxableShieldServo   &RF_beta;
        RelaxableShieldServo   &RF_phi;
        RelaxableStandardServo &LF_alpha;
        RelaxableShieldServo   &LF_beta;
        RelaxableShieldServo   &LF_phi;
        RelaxableStandardServo &RB_alpha;
        RelaxableShieldServo   &RB_beta;
        RelaxableShieldServo   &RB_phi;
        RelaxableStandardServo &LB_alpha;
        RelaxableShieldServo   &LB_beta;
        RelaxableShieldServo   &LB_phi;
    };
}

#endif
