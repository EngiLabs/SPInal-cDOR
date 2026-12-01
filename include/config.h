#ifndef CONFIG_H
#define CONFIG_H

#include <pins_arduino.h>
#include <stdint.h>


#define ENABLE_IMU 0

namespace Pin {
    constexpr uint8_t IR_LF = A0,
                      IR_RF = A1,
                      IR_LB = A2,
                      IR_RB = A3;

    constexpr uint8_t MAX7219_DATA = 11,
                      MAX7219_CLK  = 13,
                      MAX7219_CS   = 10;

    constexpr uint8_t SERVO_RF_ALPHA = 7,
                      SERVO_RF_PHI   = 9,
                      SERVO_RF_BETA  = 11;
    constexpr uint8_t SERVO_LF_ALPHA = 6,
                      SERVO_LF_PHI   = 8,
                      SERVO_LF_BETA  = 10;
    constexpr uint8_t SERVO_RB_ALPHA = 17,
                      SERVO_RB_PHI   = 15,
                      SERVO_RB_BETA  = 13;
    constexpr uint8_t SERVO_LB_ALPHA = 0,
                      SERVO_LB_PHI   = 2,
                      SERVO_LB_BETA  = 4;
}

namespace Kinematics {
    constexpr float L0 = 25.0f,  // phi   (mm)
                    L1 = 70.0f,  // alpha (mm)
                    L2 = 70.0f;  // beta  (mm)

    // angle & workspace limits
    constexpr float C_MIN         = -0.70710678f,  // -1/sqrt2 (cos 135 deg)
                    K_PI          =  3.14159265f,
                    ALPHA_MIN     = -0.40f * K_PI, // -72 deg
                    ALPHA_MAX     =  0.40f * K_PI, // +72 deg
                    BETA_MIN      =  0.0f,
                    BETA_MAX      =  0.75f * K_PI, // +135 deg
                    PHI_MIN       = -0.50f * K_PI, // -90 deg
                    PHI_MAX       =  0.50f * K_PI, // +90 deg
                    MAX_STEER_PHI =  0.36f * K_PI, // ~64.8 deg max base steering (~20 deg sweep)
                    R_MIN         =  50.0f,        // mm (from phi axis)
                    R_MAX         = 132.0f,        // mm (from phi axis) (safe margin below sqrt(140^2 - 85^2) + 25)
                    Y_MIN         = -120.0f,       // mm
                    Y_MAX         =  -35.0f,       // mm
                    EPS           =  1e-4f;

    constexpr float HOME_R = 110.0f;  // mь
    constexpr float HOME_Y = -85.0f;  // mm
}

namespace Servos {
    constexpr uint8_t COUNT       = 12,
                      LEGS        = 4,
                      DOF_PER_LEG = 3;

    enum Joint : uint8_t {
        JOINT_PHI   = 0,
        JOINT_ALPHA = 1,
        JOINT_BETA  = 2
    };

    enum Leg : uint8_t {
        LEG_RF = 0,
        LEG_LF = 1,
        LEG_RB = 2,
        LEG_LB = 3
    };

    constexpr int DEFAULT_MIN_PULSE_US = 490,
                  DEFAULT_MAX_PULSE_US = 2400;

    constexpr int ALPHA_SERVO_MIN = 36,
                  ALPHA_SERVO_MAX = 156,
                  BETA_SERVO_MIN  = 18,
                  BETA_SERVO_MAX  = 168,
                  PHI_SERVO_MIN   = 0,
                  PHI_SERVO_MAX   = 180;

    struct Calibration {
        int zero;       // servo's initial position (deg)
        int dir;        // direction of rotating (+-1)
        int minAngle;   // lower limit (deg)
        int maxAngle;   // upper limit (deg)
    };

    constexpr Calibration CALIB_RB_ALPHA = {
                              .zero     = 96,
                              .dir      = 1,
                              .minAngle = ALPHA_SERVO_MIN,
                              .maxAngle = ALPHA_SERVO_MAX
                          },
                          CALIB_RB_BETA  = {
                              .zero     = 25,
                              .dir      = 1,
                              .minAngle = BETA_SERVO_MIN,
                              .maxAngle = BETA_SERVO_MAX
                          },
                          CALIB_RB_PHI   = {
                              .zero     = 90,
                              .dir      = -1,
                              .minAngle = PHI_SERVO_MIN,
                              .maxAngle = PHI_SERVO_MAX
                          };
    constexpr Calibration CALIB_LB_ALPHA = {
                              .zero     = 96,
                              .dir      = 1,
                              .minAngle = ALPHA_SERVO_MIN,
                              .maxAngle = ALPHA_SERVO_MAX
                          },
                          CALIB_LB_BETA  = {
                              .zero     = 160,
                              .dir      = -1,
                              .minAngle = BETA_SERVO_MIN,
                              .maxAngle = BETA_SERVO_MAX
                          },
                          CALIB_LB_PHI   = {
                              .zero     = 90,
                              .dir      = 1,
                              .minAngle = PHI_SERVO_MIN,
                              .maxAngle = PHI_SERVO_MAX
                          };
    constexpr Calibration CALIB_LF_ALPHA = {
                              .zero     = 96,
                              .dir      = 1,
                              .minAngle = ALPHA_SERVO_MIN,
                              .maxAngle = ALPHA_SERVO_MAX
                          },
                          CALIB_LF_BETA  = {
                              .zero     = 160,
                              .dir      = -1,
                              .minAngle = BETA_SERVO_MIN,
                              .maxAngle = BETA_SERVO_MAX
                          },
                          CALIB_LF_PHI   = {
                              .zero     = 90,
                              .dir      = 1,
                              .minAngle = PHI_SERVO_MIN,
                              .maxAngle = PHI_SERVO_MAX
                          };
    constexpr Calibration CALIB_RF_ALPHA = {
                              .zero     = 96,
                              .dir      = 1,
                              .minAngle = ALPHA_SERVO_MIN,
                              .maxAngle = ALPHA_SERVO_MAX
                          },
                          CALIB_RF_BETA  = {
                              .zero     = 25,
                              .dir      = 1,
                              .minAngle = BETA_SERVO_MIN,
                              .maxAngle = BETA_SERVO_MAX
                          },
                          CALIB_RF_PHI   = {
                              .zero     = 90,
                              .dir      = -1,
                              .minAngle = PHI_SERVO_MIN,
                              .maxAngle = PHI_SERVO_MAX
                          };
}

namespace Chassis {
    constexpr float HIP_OFFSET_X = 0.0f;  // mm
    constexpr float HIP_OFFSET_Z = 0.0f;  // mm

    struct LegPlacement {
        float hipX;
        float hipZ;
        bool  isRight;
        bool  isFront;
        float phiMinRad;
        float phiMaxRad;
    };

    constexpr float DEG2RAD = Kinematics::K_PI / 180.0f;

    constexpr LegPlacement LEGS[Servos::LEGS] = {
        {
            .hipX      = HIP_OFFSET_X,
            .hipZ      = HIP_OFFSET_Z,
            .isRight   = true,
            .isFront   = true,
            .phiMinRad = -85.0f * DEG2RAD,
            .phiMaxRad = 85.0f * DEG2RAD
        }, // RF
        {
            .hipX      = -HIP_OFFSET_X,
            .hipZ      = HIP_OFFSET_Z,
            .isRight   = false,
            .isFront   = true,
            .phiMinRad = -85.0f * DEG2RAD,
            .phiMaxRad = 85.0f * DEG2RAD
        }, // LF
        {
            .hipX      = HIP_OFFSET_X,
            .hipZ      = -HIP_OFFSET_Z,
            .isRight   = true,
            .isFront   = false,
            .phiMinRad = -85.0f * DEG2RAD,
            .phiMaxRad = 85.0f * DEG2RAD
        }, // RB
        {
            .hipX      = -HIP_OFFSET_X,
            .hipZ      = -HIP_OFFSET_Z,
            .isRight   = false,
            .isFront   = false,
            .phiMinRad = -85.0f * DEG2RAD,
            .phiMaxRad = 85.0f * DEG2RAD
        }  // LB
    };
}

namespace Protocol {
    constexpr uint8_t  HEADER_0    = 0xAA;
    constexpr uint8_t  HEADER_1    = 0x55;
    constexpr uint32_t BAUD_RATE   = 115200;
    constexpr uint8_t  MAX_PAYLOAD = 64;

    enum CommandID : uint8_t {
        SET_TWIST         = 0x01,
        STOP              = 0x02,
        SET_GAIT_PARAMS   = 0x03,
        SET_BODY_POSE     = 0x04,
        GOTO_DELTA        = 0x05,
        SET_LEG_VECTORS   = 0x06,
        SET_POSE_ANGLES   = 0x07,
        REQUEST_TELEMETRY = 0x08,
        SYSTEM_CTRL       = 0x09,
        SET_LED           = 0x0A
    };

    enum SystemSubCmd : uint8_t {
        SYS_HOME       = 0x00,
        SYS_RELAX      = 0x01,
        SYS_WAKE       = 0x02,
        SYS_RESET_ODOM = 0x03
    };
}

namespace Gait {
    enum Type : uint8_t {
        WALK  = 0,
        TROT  = 1,
        CREEP = 2
    };

    constexpr uint16_t DEFAULT_CYCLE_MS     = 1000;   // ms
    constexpr float    LIFT_HEIGHT          = 25.0f,  // mm
                       DEFAULT_COM_SHIFT_MM = 8.0f,   // mm
                       MAX_VX_MMS           = 120.0f, // mm/s
                       MAX_VZ_MMS           = 120.0f, // mm/s
                       MAX_OMEGA_RADS       = 1.2f,   // rad/s
                       MAX_DELTA_PHI_RAD    = 0.35f,  // ~20 deg half-sweep amplitude
                       ACCEL_MMS2           = 300.0f, // velocity smoothing, mm/s^2
                       ANG_ACCEL_RADS2      = 3.0f;   // angular velocity smoothing, rad/s^2
}

namespace Imu {
    constexpr uint8_t MPU6050_ADDR = 0x68;
}

namespace Timing {
    constexpr uint16_t TELEMETRY_INTERVAL = 100,  // ms
                       SUBOPERATION_TICK  = 20;   // ms
}

#endif
