// SPDX-License-Identifier: GPL-3.0-or-later
#include "platform.h"

#ifdef USE_FIREFLY_SERIAL_PROTOCOL
#include <math.h>
#include <string.h>

#include "common/crc.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "drivers/motor.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "rx/rx.h"
#include "sensors/adcinternal.h"
#include "sensors/battery.h"
#include "fc/rc_controls.h"
#include "drivers/serial_usb_vcp.h"
#include "io/firefly_serial_protocol.h"
#include "io/serial.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

#define CONTROL_FRAME_SIZE 12
#define CONTROL_TIMEOUT_US 100000U
#define SESSION_TIMEOUT_US 1000000U
#define HEARTBEAT_FRAME_SIZE 4
#define IMU_FRAME_SIZE 20
#define ATTITUDE_FRAME_SIZE 14
#define STATUS_FRAME_SIZE 68
#define STATUS_PERIOD_US 200000U

static serialPort_t *port;
static uint32_t connection;
static timeUs_t lastFrameUs;
static timeUs_t lastPollUs;
static timeUs_t lastByteUs;
static uint8_t controlFrame[CONTROL_FRAME_SIZE];
static unsigned buffered;
static uint16_t control[PRIMARY_CHANNEL_COUNT];
static timeUs_t lastCommandUs;
static bool haveCommand;
static bool companionApplied;
static timeUs_t statusSlotUs;
static uint32_t statusSequence;
static uint32_t disarmUs, failsafeUs;
static uint8_t disarmReason, entryPhase;
static bool disarmSeen;
static uint16_t minVoltage;
static int16_t peakCurrent;
static bool haveVoltage, haveCurrent;

void fireflySerialObserveVoltage(uint16_t centivolts)
{
    if (!haveVoltage || centivolts < minVoltage) {
        minVoltage = centivolts;
    }
    haveVoltage = true;
}

void fireflySerialObserveCurrent(int32_t centiamps)
{
    if (!haveCurrent || centiamps > peakCurrent) {
        peakCurrent = constrain(centiamps, INT16_MIN, INT16_MAX);
    }
    haveCurrent = true;
}

void fireflySerialRecordDisarm(timeUs_t now, uint8_t reason)
{
    disarmUs = now;
    disarmReason = reason;
    disarmSeen = true;
}

void fireflySerialRecordFailsafe(timeUs_t now, uint8_t phase)
{
    failsafeUs = now;
    entryPhase = phase;
}

void fireflySerialStart(serialPort_t *usb, uint32_t usbConnection, timeUs_t now)
{
    port = usb;
    connection = usbConnection;
    lastFrameUs = lastPollUs = lastByteUs = now;
    buffered = 0;
    haveCommand = false;
    companionApplied = false;
    statusSlotUs = now;
    statusSequence = 0;
    haveVoltage = haveCurrent = false;
}

bool fireflySerialOwnsPort(const serialPort_t *candidate)
{
    return port && port == candidate;
}

static bool sessionLive(timeUs_t now)
{
    return port && usbVcpConnectionId() == connection && (timeUs_t)(now - lastFrameUs) < SESSION_TIMEOUT_US;
}

static int16_t quantize(float value)
{
    return (int16_t)lrintf(constrainf(value, INT16_MIN, INT16_MAX));
}

void fireflySerialSendImu(timeUs_t sampleTimeUs)
{
    if (!sessionLive(sampleTimeUs)) {
        return;
    }

    uint8_t frame[IMU_FRAME_SIZE];
    sbuf_t dst = { frame, frame + sizeof(frame) };
    sbufWriteU8(&dst, 'F');
    sbufWriteU8(&dst, 'I');
    sbufWriteU32(&dst, sampleTimeUs);
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sbufWriteU16(&dst, quantize(acc.accADC.v[axis] * acc.dev.acc_1G_rec * 1000.0f));
    }
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sbufWriteU16(&dst, quantize(gyro.gyroADCf[axis] * 10.0f));
    }
    crc16_ccitt_sbuf_append(&dst, frame);
    usbVcpTryWriteFrame(connection, frame, sizeof(frame));
}

void fireflySerialSendAttitude(timeUs_t sampleTimeUs)
{
    if (!sessionLive(sampleTimeUs)) {
        return;
    }
    // Keep the CDC FIFO headroom for the 800 Hz IMU burst; a skipped attitude
    // update is preferable to delaying accelerometer/gyro samples.
    if (serialTxBytesFree(port) < ATTITUDE_FRAME_SIZE + 8 * IMU_FRAME_SIZE) {
        return;
    }

    uint8_t frame[ATTITUDE_FRAME_SIZE];
    sbuf_t dst = { frame, frame + sizeof(frame) };
    sbufWriteU8(&dst, 'F');
    sbufWriteU8(&dst, 'A');
    sbufWriteU32(&dst, sampleTimeUs);
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sbufWriteU16(&dst, (uint16_t)attitude.raw[axis]);
    }
    crc16_ccitt_sbuf_append(&dst, frame);
    usbVcpTryWriteFrame(connection, frame, sizeof(frame));
}

static void trySendStatus(timeUs_t now)
{
    const unsigned slots = (timeUs_t)(now - statusSlotUs) / STATUS_PERIOD_US;
    if (!slots) {
        return;
    }
    statusSlotUs += slots * STATUS_PERIOD_US;
    statusSequence += slots;
    // Shared CDC FIFO: keep room for the next burst of IMU samples.
    if (serialTxBytesFree(port) < STATUS_FRAME_SIZE + 8 * IMU_FRAME_SIZE) {
        return;
    }
    uint8_t frame[STATUS_FRAME_SIZE];
    sbuf_t dst = { frame, frame + sizeof(frame) };
    sbufWriteU8(&dst, 'F');
    sbufWriteU8(&dst, 'T');
    sbufWriteU32(&dst, now);
    sbufWriteU32(&dst, statusSequence);
    for (unsigned i = 0; i < XYZ_AXIS_COUNT; ++i) {
        sbufWriteU16(&dst, attitude.raw[i]);
    }
    for (unsigned i = 0; i < PRIMARY_CHANNEL_COUNT; ++i) {
        sbufWriteU16(&dst, quantize(rcData[i]));
    }
    for (unsigned i = 0; i < 4; ++i) {
        sbufWriteU16(&dst, i < getMotorCount() ? motorConvertToExternal(motor[i]) : 0);
    }
    sbufWriteU16(&dst, flightModeFlags);
    sbufWriteU16(&dst, (!!ARMING_FLAG(ARMED)) | (isRxReceivingSignal() << 1) | (companionApplied << 2));
    sbufWriteU32(&dst, getArmingDisableFlags());
    sbufWriteU8(&dst, failsafePhase());
    sbufWriteU8(&dst, disarmReason);
    sbufWriteU32(&dst, disarmUs);
    sbufWriteU32(&dst, failsafeUs);
    sbufWriteU8(&dst, entryPhase);
    sbufWriteU8(&dst, getBatteryState());
    sbufWriteU8(&dst, getBatteryCellCount());
    const bool currentAvailable = isAmperageConfigured() && getBatteryCellCount() > 0;
    uint8_t valid = isBatteryVoltageConfigured() | (currentAvailable << 1) | (disarmSeen << 3)
        | (haveVoltage << 4) | (haveCurrent << 5);
    int16_t temp = 0;
#ifdef USE_ADC_INTERNAL
    temp = getCoreTemperatureCelsius();
    valid |= 4;
#endif
    sbufWriteU8(&dst, valid);
    sbufWriteU16(&dst, getBatteryVoltageLatest());
    sbufWriteU16(&dst, constrain(getAmperageLatest(), INT16_MIN, INT16_MAX));
    sbufWriteU16(&dst, constrain(getMAhDrawn(), 0, UINT16_MAX));
    sbufWriteU16(&dst, temp);
    sbufWriteU16(&dst, minVoltage);
    sbufWriteU16(&dst, peakCurrent);
    crc16_ccitt_sbuf_append(&dst, frame);
    usbVcpTryWriteFrame(connection, frame, sizeof(frame));
    haveVoltage = haveCurrent = false;
}

static bool decodeControl(void)
{
    sbuf_t src = { controlFrame + 2, controlFrame + sizeof(controlFrame) };
    uint16_t next[PRIMARY_CHANNEL_COUNT];
    for (unsigned channel = 0; channel < PRIMARY_CHANNEL_COUNT; channel++) {
        next[channel] = sbufReadU16(&src);
        if (next[channel] < 1000 || next[channel] > 2000) {
            return false;
        }
    }
    memcpy(control, next, sizeof(control));
    return true;
}

static void receiveByte(uint8_t byte, timeUs_t now)
{
    controlFrame[buffered++] = byte;
    while (buffered) {
        unsigned consumed = 1;
        if (controlFrame[0] == 'F') {
            if (buffered == 1) {
                return;
            }
            const unsigned len = controlFrame[1] == 'H' ? HEARTBEAT_FRAME_SIZE :
                controlFrame[1] == 'C' ? CONTROL_FRAME_SIZE : 0;
            if (buffered < len) {
                return;
            }
            if (len && crc16_ccitt_update(0, controlFrame, len - 2) ==
                (controlFrame[len - 2] | (controlFrame[len - 1] << 8))) {
                consumed = len;
                if (len == HEARTBEAT_FRAME_SIZE) {
                    lastFrameUs = now;
                } else if (decodeControl()) {
                    lastFrameUs = lastCommandUs = now;
                    haveCommand = true;
                }
            }
        }
        buffered -= consumed;
        memmove(controlFrame, controlFrame + consumed, buffered);
    }
}

bool fireflySerialProcess(serialPort_t *candidate, timeUs_t now)
{
    if (!fireflySerialOwnsPort(candidate)) {
        return false;
    }
    if (!sessionLive(now)) {
        // Drop pending raw bytes on timeout. A new enumeration belongs to MSP.
        if (connection == usbVcpConnectionId()) {
            unsigned waiting = serialRxBytesWaiting(port);
            while (waiting--) {
                serialRead(port);
            }
        }
        port = NULL;
        buffered = 0;
        haveCommand = false;
        return false;
    }
    const bool stalled = (timeUs_t)(now - lastPollUs) >= CONTROL_TIMEOUT_US;
    lastPollUs = now;
    if (stalled || (timeUs_t)(now - lastCommandUs) >= CONTROL_TIMEOUT_US) {
        haveCommand = false;
    }
    if ((timeUs_t)(now - lastByteUs) >= CONTROL_TIMEOUT_US || stalled) {
        buffered = 0;
    }
    // Snapshot the byte count so incoming traffic cannot prolong this task.
    unsigned waiting = serialRxBytesWaiting(port);
    if (waiting) {
        lastByteUs = now;
    }
    while (waiting--) {
        const uint8_t byte = serialRead(port);
        if (!stalled) {
            receiveByte(byte, now);
        }
    }
    trySendStatus(now);
    return true;
}

void fireflySerialApplyControl(timeUs_t now, float channels[], bool authorized)
{
    companionApplied = authorized && haveCommand && sessionLive(now) && (timeUs_t)(now - lastCommandUs) < CONTROL_TIMEOUT_US;
    if (companionApplied) {
        for (unsigned i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            channels[i] = control[i];
        }
    }
}
#endif
