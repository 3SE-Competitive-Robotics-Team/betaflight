// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#ifdef USE_FIREFLY_SERIAL_PROTOCOL
#include "common/time.h"

struct serialPort_s;

#define MSP2_FIREFLY_ENTER 0x3F01

void fireflySerialStart(struct serialPort_s *port, uint32_t usbConnection, timeUs_t now);
bool fireflySerialProcess(struct serialPort_s *port, timeUs_t now);
bool fireflySerialOwnsPort(const struct serialPort_s *port);
void fireflySerialSendImu(timeUs_t sampleTimeUs);
void fireflySerialSendAttitude(timeUs_t sampleTimeUs);
void fireflySerialApplyControl(timeUs_t now, float channels[], bool authorized);
void fireflySerialRecordDisarm(timeUs_t now, uint8_t reason);
void fireflySerialRecordFailsafe(timeUs_t now, uint8_t phase);
void fireflySerialObserveVoltage(uint16_t centivolts);
void fireflySerialObserveCurrent(int32_t centiamps);
#endif
