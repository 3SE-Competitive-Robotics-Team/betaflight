// SPDX-License-Identifier: GPL-3.0-or-later
#include "platform.h"

#ifdef USE_FIREFLY_SERIAL_PROTOCOL
#include <math.h>
#include <string.h>

#include "common/crc.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "fc/rc_controls.h"
#include "io/firefly_serial_protocol.h"
#include "io/serial.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

#define CONTROL_FRAME_SIZE 12
#define CONTROL_TIMEOUT_US 100000U
#define IMU_FRAME_SIZE 20

static serialPort_t *port;
static uint8_t controlFrame[CONTROL_FRAME_SIZE];
static unsigned buffered;
static uint16_t control[PRIMARY_CHANNEL_COUNT];
static timeUs_t lastCommandUs;
static bool haveCommand;

void fireflySerialInit(void)
{
    const serialPortConfig_t *cfg = serialFindPortConfiguration(SERIAL_PORT_USART1);
    // Factory settings leave UART1 unassigned. Respect any other assigned device.
    if (cfg && (cfg->functionMask == FUNCTION_NONE || cfg->functionMask == FUNCTION_FIREFLY)) {
        port = openSerialPort(cfg->identifier, FUNCTION_FIREFLY, NULL, NULL, 460800, MODE_RXTX, SERIAL_NOT_INVERTED);
    }
}

static int16_t quantize(float value)
{
    return (int16_t)lrintf(constrainf(value, INT16_MIN, INT16_MAX));
}

void fireflySerialSendImu(timeUs_t sampleTimeUs)
{
    if (!port || serialTxBytesFree(port) < IMU_FRAME_SIZE) {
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
    serialWriteBuf(port, frame, sizeof(frame));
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
    if (sbufReadU16(&src) != crc16_ccitt_update(0, controlFrame, CONTROL_FRAME_SIZE - 2)) {
        return false;
    }
    memcpy(control, next, sizeof(control));
    return true;
}

static void receiveByte(uint8_t byte, timeUs_t now)
{
    if (!buffered && byte != 'F') {
        return;
    }
    if (buffered == 1 && byte != 'C') {
        buffered = byte == 'F';
        return;
    }
    controlFrame[buffered++] = byte;
    if (buffered < sizeof(controlFrame)) {
        return;
    }
    if (decodeControl()) {
        haveCommand = true;
        lastCommandUs = now;
        buffered = 0;
        return;
    }
    // Retain an overlapping header after a truncated or corrupt frame.
    for (unsigned i = 1; i < sizeof(controlFrame); i++) {
        if (controlFrame[i] == 'F' && (i + 1 == sizeof(controlFrame) || controlFrame[i + 1] == 'C')) {
            buffered -= i;
            memmove(controlFrame, controlFrame + i, buffered);
            return;
        }
    }
    buffered = 0;
}

void fireflySerialReceive(timeUs_t now)
{
    static timeUs_t lastPollUs;
    static timeUs_t lastByteUs;
    if (!port) {
        return;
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
}

void fireflySerialApplyControl(timeUs_t now, float channels[])
{
    if (haveCommand && (timeUs_t)(now - lastCommandUs) < CONTROL_TIMEOUT_US) {
        for (unsigned i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            channels[i] = control[i];
        }
    }
}
#endif
