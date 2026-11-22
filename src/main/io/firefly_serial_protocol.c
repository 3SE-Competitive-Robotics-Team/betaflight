// SPDX-License-Identifier: GPL-3.0-or-later
#include "platform.h"

#ifdef USE_FIREFLY_SERIAL_PROTOCOL
#include <math.h>
#include <string.h>

#include "common/crc.h"
#include "common/maths.h"
#include "common/streambuf.h"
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

void fireflySerialStart(serialPort_t *usb, uint32_t usbConnection, timeUs_t now)
{
    port = usb;
    connection = usbConnection;
    lastFrameUs = lastPollUs = lastByteUs = now;
    buffered = 0;
    haveCommand = false;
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
    return true;
}

void fireflySerialApplyControl(timeUs_t now, float channels[])
{
    if (haveCommand && sessionLive(now) && (timeUs_t)(now - lastCommandUs) < CONTROL_TIMEOUT_US) {
        for (unsigned i = 0; i < PRIMARY_CHANNEL_COUNT; i++) {
            channels[i] = control[i];
        }
    }
}
#endif
