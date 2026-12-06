#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdint.h>

struct LegAngles { // radians
    float phi, alpha, beta;
};

struct FootPosition { // mm
    float x, y, z;
};

enum class IkStatus : uint8_t {
    OK = 0,
    OUT_OF_REACH,
    BETA_LIMIT,
    ALPHA_LIMIT,
    PHI_LIMIT
};

bool forwardKinematics(const LegAngles &angles, FootPosition &pos);
IkStatus inverseKinematics(const FootPosition &pos, LegAngles &angles);
IkStatus solvePlanar(float R_alpha, float y, float &alpha, float &beta);
void solvePlanarClamped(float R_alpha, float y, float &alpha, float &beta);
void kinematicsGetHomePosition(FootPosition &pos);

void kinematicsGetNeutralFootBody(uint8_t legIndex, float &outBx, float &outBz);
void bodyXZToLegXZ(uint8_t legIndex, float bx, float bz, float &outXLeg, float &outZLeg);
void bodyOffsetToLegPosition(uint8_t legIndex, const FootPosition &bodyFoot, FootPosition &legPos);
void kinematicsSe2FootFromNeutral(uint8_t legIndex, float tau, float dX, float dZ, float dPsi, float &outBx, float &outBz);

#endif
