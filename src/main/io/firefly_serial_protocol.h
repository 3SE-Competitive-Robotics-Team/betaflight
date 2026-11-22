// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#ifdef USE_FIREFLY_SERIAL_PROTOCOL
#include "common/time.h"

void fireflySerialInit(void);
void fireflySerialSendImu(timeUs_t sampleTimeUs);
void fireflySerialReceive(timeUs_t now);
void fireflySerialApplyControl(timeUs_t now, float channels[]);
#endif
