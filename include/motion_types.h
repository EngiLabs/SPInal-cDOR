#ifndef MOTION_TYPES_H
#define MOTION_TYPES_H

#include <stdint.h>

struct BodyTwist {
    float vx;     // mm/s (+right)
    float vz;     // mm/s (+forward)
    float omega;  // rad/s (+CCW / turn left)
};

struct BodyPose {
    float dx;     // mm
    float dy;     // mm
    float dz;     // mm
    float roll;   // rad
    float pitch;  // rad
    float yaw;    // rad
};

struct OdometryDelta {
    float dx;     // mm (body frame)
    float dz;     // mm (body frame)
    float dpsi;   // rad (+CCW)
};

struct LegSteerState {
    float prevPhi0;
    float currPhi0;
    float targetPhi0;
    float swingStartX;
    float swingStartZ;
    float lastFootX;
    float lastFootZ;
    bool  inSwing;
};

enum class MotionMode : uint8_t {
    IDLE        = 0,
    TWIST       = 1,
    GOTO_DELTA  = 2,
    DIRECT_LEGS = 3,
    STOPPING    = 4
};

enum class DirectLegMode : uint8_t {
    POS_OFFSET = 0,
    VEL_VECTOR = 1
};

#endif
