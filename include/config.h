#ifndef CONFIG_H
#define CONFIG_H

#include <pins_arduino.h>
#include <stdint.h>


namespace Pin {
    constexpr uint8_t IR_LF = A0,
                      IR_RF = A1,
                      IR_LB = A2,
                      IR_RB = A3;

    constexpr uint8_t MAX7219_DATA = 11,
                      MAX7219_CLK  = 13,
                      MAX7219_CS   = 10;

    constexpr uint8_t SERVO_RF_ALPHA = 2,
                      SERVO_RF_PHI   = 8,
                      SERVO_RF_BETA  = 11;
    constexpr uint8_t SERVO_LF_ALPHA = 3,
                      SERVO_LF_PHI   = 9,
                      SERVO_LF_BETA  = 10;
    constexpr uint8_t SERVO_RB_ALPHA = 4,
                      SERVO_RB_PHI   = 2,
                      SERVO_RB_BETA  = 13;
    constexpr uint8_t SERVO_LB_ALPHA = 5,
                      SERVO_LB_PHI   = 15,
                      SERVO_LB_BETA  = 4;
}

namespace Kinematics {
    constexpr float L0 = 25.0f,  // phi   (mm)
                    L1 = 70.0f,  // alpha (mm)
                    L2 = 70.0f;  // beta  (mm)

    // angle & workspace limits
    constexpr float C_MIN               = -0.70710678f,  // -1/sqrt2 (cos 135 deg)
                    K_PI                =  3.14159265f,
                    ALPHA_MIN           = -0.40f * K_PI, // -72 deg
                    ALPHA_MAX           =  0.40f * K_PI, // +72 deg
                    BETA_MIN            =  0.0f,
                    BETA_MAX            =  0.75f * K_PI, // +135 deg
                    PHI_MIN             = -0.30f * K_PI, // -54 deg ([45..135] enforced)
                    PHI_MAX             =  0.30f * K_PI, // +54 deg
                    R_MIN               =  50.0f,        // mm (from phi axis)
                    R_MAX               = 132.0f,        // mm (from phi axis)
                    STANCE_R_MIN        =  52.0f,        // mm safe floor reach min
                    STANCE_R_MAX        = 124.0f,        // mm safe floor reach max
                    MAX_STEP_RADIUS_MM  =  26.0f,        // mm max foot offset from neutral home point
                    Y_MIN               = -120.0f,       // mm
                    Y_MAX               =  -35.0f,       // mm
                    EPS                 =  1e-4f;

    constexpr float HOME_R = 75.0f;  // mm
    constexpr float HOME_Y = -70.0f;  // mm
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

    constexpr float FS90_NO_LOAD_RADS    = 8.73f,  // rad/s (0.12 s/60 deg @ 4.8V)
                    PDI2010_NO_LOAD_RADS = 11.64f; // rad/s (0.09 s/60 deg @ 6.0V)

    constexpr int DEFAULT_MIN_PULSE_US = 490,
                  DEFAULT_MAX_PULSE_US = 2400;

    constexpr int ALPHA_SERVO_MIN = 36,
                  ALPHA_SERVO_MAX = 156,
                  BETA_SERVO_MIN  = 18,
                  BETA_SERVO_MAX  = 168,
                  PHI_SERVO_MIN   = 45,
                  PHI_SERVO_MAX   = 135;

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
                              .zero     = 146,
                              .dir      = -1,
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
                              .zero     = 165,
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
                              .zero     = 100,
                              .dir      = 1,
                              .minAngle = ALPHA_SERVO_MIN,
                              .maxAngle = ALPHA_SERVO_MAX
                          },
                          CALIB_RF_BETA  = {
                              .zero     = 158,
                              .dir      = -1,
                              .minAngle = BETA_SERVO_MIN,
                              .maxAngle = BETA_SERVO_MAX
                          },
                          CALIB_RF_PHI   = {
                              .zero     = 97,
                              .dir      = -1,
                              .minAngle = PHI_SERVO_MIN,
                              .maxAngle = PHI_SERVO_MAX
                          };
}

namespace Chassis {
    constexpr float HIP_OFFSET_X = 35.0f;  // mm
    constexpr float HIP_OFFSET_Z = 47.5f;  // mm

    struct LegPlacement {
        float hipX;
        float hipZ;
        bool  isRight;
        bool  isFront;
        float gamma0Rad;
        float cosGamma0;
        float sinGamma0;
        float phiMinRad;
        float phiMaxRad;
    };

    constexpr float DEG2RAD     = Kinematics::K_PI / 180.0f;
    constexpr float MOUNT_45RAD = 0.25f * Kinematics::K_PI;
    constexpr float COS_MOUNT45 = 0.70710678f;
    constexpr float SIN_MOUNT45 = 0.70710678f;

    constexpr float phiMinFromCalib(const Servos::Calibration &c) {
        return static_cast<float>((c.dir > 0 ? (c.minAngle - c.zero) : (c.zero - c.maxAngle)) + 1) * DEG2RAD;
    }

    constexpr float phiMaxFromCalib(const Servos::Calibration &c) {
        return static_cast<float>((c.dir > 0 ? (c.maxAngle - c.zero) : (c.zero - c.minAngle)) - 1) * DEG2RAD;
    }

    constexpr LegPlacement LEGS[Servos::LEGS] = {
        {
            .hipX      = HIP_OFFSET_X,
            .hipZ      = HIP_OFFSET_Z,
            .isRight   = true,
            .isFront   = true,
            .gamma0Rad = MOUNT_45RAD,
            .cosGamma0 = COS_MOUNT45,
            .sinGamma0 = SIN_MOUNT45,
            .phiMinRad = phiMinFromCalib(Servos::CALIB_RF_PHI),
            .phiMaxRad = phiMaxFromCalib(Servos::CALIB_RF_PHI)
        }, // RF
        {
            .hipX      = -HIP_OFFSET_X,
            .hipZ      = HIP_OFFSET_Z,
            .isRight   = false,
            .isFront   = true,
            .gamma0Rad = MOUNT_45RAD,
            .cosGamma0 = COS_MOUNT45,
            .sinGamma0 = SIN_MOUNT45,
            .phiMinRad = phiMinFromCalib(Servos::CALIB_LF_PHI),
            .phiMaxRad = phiMaxFromCalib(Servos::CALIB_LF_PHI)
        }, // LF
        {
            .hipX      = HIP_OFFSET_X,
            .hipZ      = -HIP_OFFSET_Z,
            .isRight   = true,
            .isFront   = false,
            .gamma0Rad = -MOUNT_45RAD,
            .cosGamma0 = COS_MOUNT45,
            .sinGamma0 = -SIN_MOUNT45,
            .phiMinRad = phiMinFromCalib(Servos::CALIB_RB_PHI),
            .phiMaxRad = phiMaxFromCalib(Servos::CALIB_RB_PHI)
        }, // RB
        {
            .hipX      = -HIP_OFFSET_X,
            .hipZ      = -HIP_OFFSET_Z,
            .isRight   = false,
            .isFront   = false,
            .gamma0Rad = -MOUNT_45RAD,
            .cosGamma0 = COS_MOUNT45,
            .sinGamma0 = -SIN_MOUNT45,
            .phiMinRad = phiMinFromCalib(Servos::CALIB_LB_PHI),
            .phiMaxRad = phiMaxFromCalib(Servos::CALIB_LB_PHI)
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
        PUSH  = 0,  // 4-leg synchronous body push + sequential 1-by-1 leg transfer
        TROT  = 1,  // diagonal pairs (50% swing)
        CREEP = 2   // continuous wave crawl (25% swing)
    };

    constexpr uint16_t DEFAULT_CYCLE_MS       = 1200,   // ms default cycle for PUSH
                       DEFAULT_TROT_CYCLE_MS  = 900,    // ms default cycle for TROT
                       DEFAULT_CREEP_CYCLE_MS = 1200,   // ms default cycle for CREEP
                       MIN_PUSH_CYCLE_MS      = 1200,   // ms floor for PUSH (4 sequential swings + push)
                       MIN_CREEP_CYCLE_MS     = 1000,   // ms floor for CREEP (swingRatio = 0.25)
                       MIN_TROT_CYCLE_MS      = 450;    // ms floor for TROT (swingRatio = 0.50)
    constexpr float    LIFT_HEIGHT            = 26.0f,  // mm vertical swing clearance
                       SWING_RADIAL_EXTRA_MM  = 6.0f,   // mm outward knee clearance during swing
                       DEFAULT_COM_SHIFT_MM   = 12.0f,  // mm lateral CoM shift into support triangle
                       MAX_COM_SHIFT_MM       = 20.0f,  // mm max allowed CoM shift
                       PUSH_DUTY_RATIO        = 0.28f,  // fraction of PUSH cycle where all 4 feet propel body
                       MAX_VX_MMS             = 120.0f, // mm/s
                       MAX_VZ_MMS             = 120.0f, // mm/s
                       MAX_OMEGA_RADS         = 1.2f,   // rad/s
                       MAX_SWING_SPEED_MMS    = 205.0f, // mm/s max loaded foot transfer speed in air
                       ACCEL_MMS2             = 300.0f, // velocity smoothing, mm/s^2
                       ANG_ACCEL_RADS2        = 3.0f;   // angular velocity smoothing, rad/s^2
}

namespace Imu {
    constexpr uint8_t MPU6050_ADDR = 0x68;
}

namespace Timing {
    constexpr uint16_t TELEMETRY_INTERVAL = 100,  // ms
                       SUBOPERATION_TICK  = 20;   // ms
}

#endif
