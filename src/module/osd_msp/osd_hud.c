/******************************************************************************
 * Copyright 2026 The Firmament Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
#include <firmament.h>
#include <math.h>
#include <string.h>

#include "module/osd_msp/osd_hud.h"

/*
 * ASCII only. DJI does not map the Betaflight AH bar glyphs (0x80..0x88) to
 * bars, they come out as digits and punctuation.
 *
 * The horizon is drawn as a fixed band that is rewritten completely on every
 * update: '.' where there is no line, '-' on the line. Filling the band means
 * we never depend on a space erasing an old glyph.
 */
#define AH_LINE_CHAR    '-'
#define AH_FILL_CHAR    '.'
#define AH_CENTER_CHAR  '+'

#define AH_UNITS_PER_ROW         9
#define AH_CENTER_UNITS          (OSD_HUD_CENTER_ROW * AH_UNITS_PER_ROW + 4)

/* Compass tape: 32 entries, 11.25 degrees each, index 0 is north. */
#define COMPASS_STEPS            32
#define COMPASS_STEP_DEG         (360.0f / COMPASS_STEPS)

#define HORIZON_PERIOD_MS        300u /* 3.3 Hz */
#define COMPASS_PERIOD_MS        500u /* 2 Hz */

static uint8_t s_compass_prev[OSD_HUD_COMPASS_LEN + 1];
static uint32_t s_horizon_ms;
static uint32_t s_compass_ms;

void osd_hud_set_erase(bool enable)
{
    (void)enable;
}

static char compass_glyph(int index)
{
    index = ((index % COMPASS_STEPS) + COMPASS_STEPS) % COMPASS_STEPS;

    switch (index) {
    case 0:
        return 'N';
    case 8:
        return 'E';
    case 16:
        return 'S';
    case 24:
        return 'W';
    default:
        break;
    }

    return (index % 4) == 0 ? '+' : '-';
}

void osd_hud_reset(void)
{
    memset(s_compass_prev, 0, sizeof(s_compass_prev));
    s_horizon_ms = 0;
    s_compass_ms = 0;
}

static bool hud_draw_horizon(osd_dp_t* dp, float roll_deg, float pitch_deg, bool force)
{
    const float slope = tanf(roll_deg * 0.017453293f);
    const int first_row = OSD_HUD_CENTER_ROW - 2;
    const int last_row = OSD_HUD_CENTER_ROW + 2;
    const int first_col = OSD_HUD_CENTER_COL - (OSD_HUD_COLS / 2);
    int line_row[OSD_HUD_COLS];
    bool wrote = false;
    int i;
    int row;

    (void)force;

    for (i = 0; i < OSD_HUD_COLS; i++) {
        int dx = i - (OSD_HUD_COLS / 2);
        int units = AH_CENTER_UNITS
                    - (int)lroundf(slope * (float)dx * (float)AH_UNITS_PER_ROW)
                    + (int)lroundf(pitch_deg * (float)AH_UNITS_PER_ROW / OSD_HUD_PITCH_DEG_PER_ROW);

        line_row[i] = units / AH_UNITS_PER_ROW;

        if (line_row[i] < first_row) {
            line_row[i] = first_row;
        } else if (line_row[i] > last_row) {
            line_row[i] = last_row;
        }
    }

    for (row = first_row; row <= last_row; row++) {
        char text[OSD_HUD_COLS + 1];

        for (i = 0; i < OSD_HUD_COLS; i++) {
            text[i] = (line_row[i] == row) ? AH_LINE_CHAR : AH_FILL_CHAR;
        }
        text[OSD_HUD_COLS] = '\0';

        if (osd_dp_write_string(dp, (uint8_t)row, (uint8_t)first_col, 0, text) == FMT_EOK) {
            wrote = true;
        }
    }

    /* Fixed aircraft reference on top of the band. */
    {
        char left = AH_LINE_CHAR;
        char center = AH_CENTER_CHAR;
        char right = AH_LINE_CHAR;

        osd_dp_write_string(dp, OSD_HUD_CENTER_ROW, OSD_HUD_CENTER_COL - 1, 0, &left);
        osd_dp_write_string(dp, OSD_HUD_CENTER_ROW, OSD_HUD_CENTER_COL, 0, &center);
        osd_dp_write_string(dp, OSD_HUD_CENTER_ROW, OSD_HUD_CENTER_COL + 1, 0, &right);
        wrote = true;
    }

    return wrote;
}

static bool hud_draw_compass(osd_dp_t* dp, float yaw_deg, bool force)
{
    char tape[OSD_HUD_COMPASS_LEN + 1];
    int heading_index = (int)lroundf(yaw_deg / COMPASS_STEP_DEG);
    int start;
    int i;

    heading_index = ((heading_index % COMPASS_STEPS) + COMPASS_STEPS) % COMPASS_STEPS;
    start = heading_index - (OSD_HUD_COMPASS_LEN / 2);

    for (i = 0; i < OSD_HUD_COMPASS_LEN; i++) {
        tape[i] = compass_glyph(start + i);
    }
    tape[OSD_HUD_COMPASS_LEN] = '\0';

    if (!force && strncmp(tape, (const char*)s_compass_prev, OSD_HUD_COMPASS_LEN) == 0) {
        return false;
    }

    memcpy(s_compass_prev, tape, sizeof(tape));

    return osd_dp_write_string(dp, OSD_HUD_COMPASS_ROW, OSD_HUD_COMPASS_COL, 0, tape)
           == FMT_EOK;
}

bool osd_hud_update(osd_dp_t* dp, float roll_deg, float pitch_deg, float yaw_deg,
                    bool force)
{
    uint32_t now = systime_now_ms();
    bool wrote = false;

    if (dp == RT_NULL) {
        return false;
    }

    if (force || (now - s_horizon_ms) >= HORIZON_PERIOD_MS) {
        s_horizon_ms = now;
        wrote |= hud_draw_horizon(dp, roll_deg, pitch_deg, force);
    }

    if (force || (now - s_compass_ms) >= COMPASS_PERIOD_MS) {
        s_compass_ms = now;
        wrote |= hud_draw_compass(dp, yaw_deg, force);
    }

    return wrote;
}
