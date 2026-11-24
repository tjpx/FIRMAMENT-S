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
#include <string.h>

#include "module/osd_msp/displayport.h"

static size_t dp_strnlen(const char* str, size_t max_len)
{
    size_t len = 0;

    while (len < max_len && str[len] != '\0') {
        len++;
    }

    return len;
}

/* Kept static so a DMA transmit would still see valid data. */
static uint8_t s_tx_frame[MSP_V1_FRAME_MAX];

static fmt_err_t dp_write_frame(osd_dp_t* dp, const uint8_t* frame, int frame_len)
{
    rt_size_t written;

    if (dp == RT_NULL || dp->dev == RT_NULL || frame == RT_NULL || frame_len <= 0) {
        return FMT_EINVAL;
    }

    written = rt_device_write(dp->dev, dp->timeout, frame, (rt_size_t)frame_len);

    if (written != (rt_size_t)frame_len) {
        dp->tx_errors++;
        return FMT_ERROR;
    }

    dp->tx_frames++;
    dp->tx_bytes += (uint32_t)frame_len;

    return FMT_EOK;
}

fmt_err_t osd_dp_init(osd_dp_t* dp, rt_device_t dev, uint8_t rows, uint8_t cols)
{
    if (dp == RT_NULL || dev == RT_NULL) {
        return FMT_EINVAL;
    }

    memset(dp, 0, sizeof(osd_dp_t));
    dp->dev = dev;
    dp->rows = (rows == 0 || rows > OSD_DP_ROWS_MAX) ? OSD_DP_ROWS_MAX : rows;
    dp->cols = (cols == 0 || cols > OSD_DP_COLS_MAX) ? OSD_DP_COLS_MAX : cols;

    return FMT_EOK;
}

fmt_err_t osd_dp_send(osd_dp_t* dp, uint8_t subcmd, const uint8_t* data, uint8_t len)
{
    int frame_len;

    if (dp == RT_NULL) {
        return FMT_EINVAL;
    }

    frame_len = msp_v1_encode_displayport(s_tx_frame, sizeof(s_tx_frame), subcmd, data, len);
    if (frame_len < 0) {
        return FMT_EINVAL;
    }

    return dp_write_frame(dp, s_tx_frame, frame_len);
}

fmt_err_t osd_dp_send_raw(osd_dp_t* dp, uint8_t cmd, const uint8_t* data, uint8_t len)
{
    int frame_len;

    if (dp == RT_NULL) {
        return FMT_EINVAL;
    }

    frame_len = msp_v1_encode(s_tx_frame, sizeof(s_tx_frame), cmd, data, len);
    if (frame_len < 0) {
        return FMT_EINVAL;
    }

    return dp_write_frame(dp, s_tx_frame, frame_len);
}

fmt_err_t osd_dp_heartbeat(osd_dp_t* dp)
{
    return osd_dp_send(dp, OSD_DP_HEARTBEAT, RT_NULL, 0);
}

fmt_err_t osd_dp_release(osd_dp_t* dp)
{
    return osd_dp_send(dp, OSD_DP_RELEASE, RT_NULL, 0);
}

fmt_err_t osd_dp_clear(osd_dp_t* dp)
{
    return osd_dp_send(dp, OSD_DP_CLEAR_SCREEN, RT_NULL, 0);
}

fmt_err_t osd_dp_draw(osd_dp_t* dp)
{
    return osd_dp_send(dp, OSD_DP_DRAW_SCREEN, RT_NULL, 0);
}

fmt_err_t osd_dp_write_string(osd_dp_t* dp, uint8_t row, uint8_t col,
                              uint8_t attr, const char* text)
{
    uint8_t payload[3 + OSD_DP_STR_MAX];
    size_t len;

    if (dp == RT_NULL || text == RT_NULL) {
        return FMT_EINVAL;
    }

    if (row >= dp->rows || col >= dp->cols) {
        return FMT_EINVAL;
    }

    len = dp_strnlen(text, OSD_DP_STR_MAX);
    if (len > (size_t)(dp->cols - col)) {
        len = (size_t)(dp->cols - col);
    }

    payload[0] = row;
    payload[1] = col;
    payload[2] = attr & (OSD_DP_ATTR_BLINK | OSD_DP_ATTR_FONT_MASK);
    memcpy(&payload[3], text, len);

    return osd_dp_send(dp, OSD_DP_WRITE_STRING, payload, (uint8_t)(len + 3u));
}
