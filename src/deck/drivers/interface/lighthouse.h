/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2019 Bitcraze AB
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * lighthouse.h: lighthouse tracking system receiver
 */

#pragma once


// Updated to Lighthouse bitstream V7 (bitcraze/lighthouse-fpga, released 2026-08-20) to
// match upstream bitcraze/crazyflie-firmware master. This fork had been pinned to V6
// since a 2021 sync (commit ebf0a1c, "#700: Update lighthouse bitstream hash to V6") and
// was never updated when upstream moved to V7, even though the rest of the lighthouse
// driver/estimator code here is already in sync with upstream. Flashing a V7 deck
// bitstream against the old V6 constants here causes the CRC check in
// lighthouse_deck_flasher.c to fail and the deck to be left in bootloader mode
// ("LH: FPGA not booted. Lighthouse disabled!"). Verified against the real V7 bitstream
// (bitcraze/lighthouse-fpga release V7): CRC32 0x563a0d3e, size 104092 bytes.
#define LIGHTHOUSE_BITSTREAM_CRC 0x563a0d3e
#define LIGHTHOUSE_BITSTREAM_SIZE 104092
