/*
 * This file is part of INAV Project.
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this file,
 * You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * Alternatively, the contents of this file may be used under the terms
 * of the GNU General Public License Version 3, as described below:
 *
 * This file is free software: you may copy, redistribute and/or modify
 * it under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see http://www.gnu.org/licenses/.
 */

/*
 * Optical flow module from the E88 toy drone (sold on AliExpress).
 * The module streams frames on its TX pin at 115200 8N1 and needs no commands.
 *
 * Frame as captured (13 bytes, little-endian):
 *   0x99 0x77 0x0E  motionX:int16  motionY:int16  quality:uint8  5 x 0x00
 *
 * Quality moves in steps of 255/36 (255, 247, 240, 233, ...): a 0..36 count
 * scaled to 255. It is a confidence value; motion is not scaled by it.
 *
 * No checksum has been confirmed, so a frame is accepted only when the
 * three sync bytes and the five zero bytes all match.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#include "common/maths.h"

#include "io/serial.h"

#if defined(USE_OPFLOW_E88)
#include "drivers/opflow/opflow_virtual.h"
#include "drivers/time.h"
#include "io/opflow.h"

#define E88_BAUDRATE        115200
#define E88_QUALITY_MAX     255

typedef struct __attribute__((packed)) {
    uint8_t     sync[3];        // 0x99 0x77 0x0E
    int16_t     motionX;
    int16_t     motionY;
    uint8_t     quality;        // 0..255
    uint8_t     reserved[5];    // Always zero in captures
} e88OpflowFrame_t;

static const uint8_t e88FrameSync[3] = { 0x99, 0x77, 0x0E };
static const uint8_t e88FrameReserved[5] = { 0 };

static serialPort_t * flowPort = NULL;
static serialPortConfig_t * portConfig;
static uint8_t  buffer[sizeof(e88OpflowFrame_t)];
static unsigned bufferPtr;

static bool e88OpflowDetect(void)
{
    portConfig = findSerialPortConfig(FUNCTION_OPTICAL_FLOW);
    return portConfig != NULL;
}

static bool e88OpflowInit(void)
{
    if (!portConfig) {
        return false;
    }

    flowPort = openSerialPort(portConfig->identifier, FUNCTION_OPTICAL_FLOW, NULL, NULL, E88_BAUDRATE, MODE_RX, SERIAL_NOT_INVERTED);
    if (!flowPort) {
        return false;
    }

    bufferPtr = 0;

    return true;
}

static bool e88OpflowUpdate(opflowData_t * data)
{
    static timeUs_t previousTimeUs = 0;
    const timeUs_t currentTimeUs = micros();

    bool newFrame = false;
    int32_t motionX = 0;
    int32_t motionY = 0;
    uint8_t quality = E88_QUALITY_MAX;

    while (serialRxBytesWaiting(flowPort) > 0) {
        const uint8_t c = serialRead(flowPort);

        // Hunt for the sync bytes; a mismatching byte may itself start the next sync
        if (bufferPtr < sizeof(e88FrameSync) && c != e88FrameSync[bufferPtr]) {
            bufferPtr = 0;
            if (c != e88FrameSync[0]) {
                continue;
            }
        }

        buffer[bufferPtr++] = c;

        if (bufferPtr == sizeof(e88OpflowFrame_t)) {
            const e88OpflowFrame_t * frame = (const e88OpflowFrame_t *)buffer;

            if (memcmp(frame->reserved, e88FrameReserved, sizeof(e88FrameReserved)) == 0) {
                // Several frames may arrive per task cycle: sum the motion, keep the worst quality
                motionX += frame->motionX;
                motionY += frame->motionY;
                quality = MIN(quality, frame->quality);
                newFrame = true;
            }

            bufferPtr = 0;
        }
    }

    if (!newFrame) {
        return false;
    }

    data->deltaTime = currentTimeUs - previousTimeUs;
    data->flowRateRaw[0] = motionX;
    data->flowRateRaw[1] = motionY;
    data->flowRateRaw[2] = 0;
    data->quality = quality * 100 / E88_QUALITY_MAX;

    previousTimeUs = currentTimeUs;

    return true;
}

virtualOpflowVTable_t opflowE88Vtable = {
    .detect = e88OpflowDetect,
    .init = e88OpflowInit,
    .update = e88OpflowUpdate
};

#endif
