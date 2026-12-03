#include "config.h"
#include "protocol.h"
#include "servo_driver.h"
#include "imu_reader.h"
#include "ir_sensors.h"
#include "gait_controller.h"
#include "motion_types.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>


static unsigned long last_suboperation_tick = 0;
static bool telemetryRequested = false;

static ServoDriver::Driver servoDriver;
static GaitController::GaitController gaitController(servoDriver);

static int16_t read_le_i16(const uint8_t *buf) {
    return static_cast<int16_t>(
        static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8)
    );
}

static uint16_t read_le_u16(const uint8_t *buf) {
    return static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
}

static void write_le_i16(uint8_t *buf, const int16_t val) {
    const auto u = static_cast<uint16_t>(val);
    buf[0] = static_cast<uint8_t>(u & 0xFF);
    buf[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

static void write_le_u16(uint8_t *buf, const uint16_t val) {
    buf[0] = static_cast<uint8_t>(val & 0xFF);
    buf[1] = static_cast<uint8_t>((val >> 8) & 0xFF);
}

static void handleCommand(const Frame &frame) {
    switch (frame.commandID) {
        case Protocol::SET_TWIST: {
            if (frame.length < 6) break;
            const float vxMms     = static_cast<float>(read_le_i16(frame.payload + 0));
            const float vzMms     = static_cast<float>(read_le_i16(frame.payload + 2));
            const float omegaRadS = static_cast<float>(read_le_i16(frame.payload + 4)) * 0.001f;
            gaitController.setTwist(vxMms, vzMms, omegaRadS);
            break;
        }

        case Protocol::STOP: {
            const bool immediate = (frame.length >= 1) ? (frame.payload[0] != 0) : false;
            gaitController.stop(immediate);
            break;
        }

        case Protocol::SET_GAIT_PARAMS: {
            if (frame.length < 5) {
                if (frame.length >= 1) gaitController.setType(frame.payload[0]);
                break;
            }
            const uint8_t  gaitType   = frame.payload[0];
            const uint16_t cycleMs    = read_le_u16(frame.payload + 1);
            const float    liftMm     = static_cast<float>(frame.payload[3]);
            const float    comShiftMm = static_cast<float>(frame.payload[4]);
            gaitController.setGaitParams(gaitType, cycleMs, liftMm, comShiftMm);
            break;
        }

        case Protocol::SET_BODY_POSE: {
            if (frame.length < 12) break;
            BodyPose pose{};
            pose.dx    = static_cast<float>(read_le_i16(frame.payload + 0)) * 0.1f;
            pose.dy    = static_cast<float>(read_le_i16(frame.payload + 2)) * 0.1f;
            pose.dz    = static_cast<float>(read_le_i16(frame.payload + 4)) * 0.1f;
            pose.roll  = static_cast<float>(read_le_i16(frame.payload + 6)) * 0.001f;
            pose.pitch = static_cast<float>(read_le_i16(frame.payload + 8)) * 0.001f;
            pose.yaw   = static_cast<float>(read_le_i16(frame.payload + 10)) * 0.001f;
            gaitController.setBodyPose(pose);
            break;
        }

        case Protocol::GOTO_DELTA: {
            if (frame.length < 8) break;
            const float dxMm    = static_cast<float>(read_le_i16(frame.payload + 0));
            const float dzMm    = static_cast<float>(read_le_i16(frame.payload + 2));
            const float dpsiRad = static_cast<float>(read_le_i16(frame.payload + 4)) * 0.001f;
            const float maxVMms = static_cast<float>(read_le_u16(frame.payload + 6));
            gaitController.setGotoDelta(dxMm, dzMm, dpsiRad, maxVMms);
            break;
        }

        case Protocol::SET_LEG_VECTORS: {
            if (frame.length < 26) break;
            const uint8_t legMask = frame.payload[0];
            const auto    dirMode = (frame.payload[1] == 0) ? DirectLegMode::POS_OFFSET : DirectLegMode::VEL_VECTOR;
            const float   scale   = (dirMode == DirectLegMode::POS_OFFSET) ? 0.1f : 1.0f;

            FootPosition vecs[Servos::LEGS]{};
            for (uint8_t i = 0; i < Servos::LEGS; i++) {
                const uint8_t *base = frame.payload + 2 + i * 6;
                vecs[i].x = static_cast<float>(read_le_i16(base + 0)) * scale;
                vecs[i].y = static_cast<float>(read_le_i16(base + 2)) * scale;
                vecs[i].z = static_cast<float>(read_le_i16(base + 4)) * scale;
            }
            gaitController.setLegVectors(legMask, dirMode, vecs);
            break;
        }

        case Protocol::SET_POSE_ANGLES: {
            if (frame.length < Servos::COUNT * 2) break;
            gaitController.stop(true);
            float angles[Servos::COUNT] = {};
            for (uint8_t i = 0; i < Servos::COUNT; i++) {
                angles[i] = static_cast<float>(read_le_i16(frame.payload + i * 2)) * 0.01f;
            }
            servoDriver.setAllAngles(angles);
            break;
        }

        case Protocol::REQUEST_TELEMETRY:
            telemetryRequested = true;
            break;

        case Protocol::SYSTEM_CTRL: {
            if (frame.length < 1) break;
            switch (frame.payload[0]) {
                case Protocol::SYS_HOME:
                    gaitController.resetToHome();
                    servoDriver.home();
                    break;
                case Protocol::SYS_RELAX:
                    gaitController.stop(true);
                    servoDriver.relaxAll();
                    break;
                case Protocol::SYS_WAKE:
                    servoDriver.wakeAll();
                    break;
                case Protocol::SYS_RESET_ODOM:
                    gaitController.resetOdometry();
                    break;
                default:
                    break;
            }
            break;
        }

        case Protocol::SET_LED:
            break;

        default:
            gaitController.stop(false);
            break;
    }
}

static void sendTelemetry() {
    ImuData imu{};
    IrReadings ir{};
    OdometryDelta odom{};

    imuRead(imu);
    irSensorsRead(ir);
    gaitController.popOdometryDelta(odom);

    // 39-byte Little-Endian frame: <6f4H3hB
    uint8_t payload[39];
    memcpy(payload + 0,  &imu.accelX, 4);
    memcpy(payload + 4,  &imu.accelY, 4);
    memcpy(payload + 8,  &imu.accelZ, 4);
    memcpy(payload + 12, &imu.gyroX,  4);
    memcpy(payload + 16, &imu.gyroY,  4);
    memcpy(payload + 20, &imu.gyroZ,  4);

    write_le_u16(payload + 24, ir.LF);
    write_le_u16(payload + 26, ir.RF);
    write_le_u16(payload + 28, ir.LB);
    write_le_u16(payload + 30, ir.RB);

    const auto dxMm     = static_cast<int16_t>(constrain(lroundf(odom.dx),           -32768L, 32767L));
    const auto dzMm     = static_cast<int16_t>(constrain(lroundf(odom.dz),           -32768L, 32767L));
    const auto dpsiMrad = static_cast<int16_t>(constrain(lroundf(odom.dpsi * 1000.f), -32768L, 32767L));

    write_le_i16(payload + 32, dxMm);
    write_le_i16(payload + 34, dzMm);
    write_le_i16(payload + 36, dpsiMrad);

    payload[38] = gaitController.getStatusFlags();

    protocolSend(Protocol::REQUEST_TELEMETRY, payload, sizeof(payload));
}


/*void setup() {
    protocolInit();
    // PHI:     [0..180] -> 90 deg (symmetric +-90 deg range)
    constexpr int PHI_RAW_ZERO = 90;
    // ALPHA:   [36..156] -> 96 deg (symmetric +-60 deg range)
    constexpr int ALPHA_RAW_ZERO = 96;
    // BETA:    [0..+135] inside [18..168] ->
    //   dir = +1 uses 25 deg (25..160), dir = -1 uses 160 deg (160..25)
    constexpr int RF_RB_BETA_RAW_ZERO = 160;
    constexpr int LF_LB_BETA_RAW_ZERO = 160;
    servoDriver.RF_phi.write(PHI_RAW_ZERO);
    servoDriver.LF_phi.write(PHI_RAW_ZERO);
    servoDriver.RB_phi.write(PHI_RAW_ZERO);
    servoDriver.LB_phi.write(PHI_RAW_ZERO);
    servoDriver.RF_alpha.write(ALPHA_RAW_ZERO);
    servoDriver.LF_alpha.write(ALPHA_RAW_ZERO);
    servoDriver.RB_alpha.write(ALPHA_RAW_ZERO);
    servoDriver.LB_alpha.write(ALPHA_RAW_ZERO);
    servoDriver.RF_beta.write(RF_RB_BETA_RAW_ZERO);
    servoDriver.RB_beta.write(RF_RB_BETA_RAW_ZERO);
    servoDriver.LF_beta.write(LF_LB_BETA_RAW_ZERO);
    servoDriver.LB_beta.write(LF_LB_BETA_RAW_ZERO);
}*/


void setup() {
    protocolInit();
    imuInit();
    irSensorsInit();
    // ledInit();

    servoDriver.begin();
    servoDriver.home();
}


void loop() {
    const unsigned long now = millis();

    Frame frame{};
    if (protocolReceive(frame))
        handleCommand(frame);

    if (now - last_suboperation_tick >= Timing::SUBOPERATION_TICK) {
        last_suboperation_tick = now;
        gaitController.tick();
    }

    if (telemetryRequested) {
        telemetryRequested = false;
        sendTelemetry();
    }
}
