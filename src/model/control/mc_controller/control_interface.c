/******************************************************************************
 * Copyright 2020 The Firmament Authors. All Rights Reserved.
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

#include <Controller.h>
#include <firmament.h>

#include "module/log/mlog.h"
#include "module/mavproxy/mavproxy.h"
#include "module/param/param.h"

#define TAG "Controller"

/* controller input topic */
MCN_DECLARE(fms_output);
MCN_DECLARE(ins_output);

/* controller output topic */
MCN_DEFINE(control_output, sizeof(Control_Out_Bus));

/* define parameters */
static param_t __param_list[] = {
    PARAM_UINT8_RO(AIRFRAME, AIRFRAME),
    PARAM_FLOAT(MC_VEL_XY_P, 1.4),
    PARAM_FLOAT(MC_VEL_XY_I, 0.2),
    PARAM_FLOAT(MC_VEL_XY_D, 0.05),
    PARAM_FLOAT(MC_VEL_Z_P, 0.5),
    PARAM_FLOAT(MC_VEL_Z_I, 0.12),
    PARAM_FLOAT(MC_VEL_Z_D, 0.0),
    PARAM_FLOAT(MC_VEL_XY_I_MIN, -1),
    PARAM_FLOAT(MC_VEL_XY_I_MAX, 1),
    PARAM_FLOAT(MC_VEL_XY_D_MIN, -1),
    PARAM_FLOAT(MC_VEL_XY_D_MAX, 1),
    PARAM_FLOAT(MC_VEL_Z_I_MIN, -0.2),
    PARAM_FLOAT(MC_VEL_Z_I_MAX, 0.2),
    PARAM_FLOAT(MC_VEL_Z_D_MIN, -0.1),
    PARAM_FLOAT(MC_VEL_Z_D_MAX, 0.1),
    PARAM_FLOAT(MC_ROLL_P, 7),
    PARAM_FLOAT(MC_PITCH_P, 7),
    PARAM_FLOAT(MC_ROLL_PITCH_LIM, PI / 6),
    PARAM_FLOAT(MC_ROLLRATE_P, 0.15),
    PARAM_FLOAT(MC_PITCHRATE_P, 0.15),
    PARAM_FLOAT(MC_YAWRATE_P, 0.3),
    PARAM_FLOAT(MC_ROLLRATE_I, 0.15),
    PARAM_FLOAT(MC_PITCHRATE_I, 0.15),
    PARAM_FLOAT(MC_YAWRATE_I, 0.3),
    PARAM_FLOAT(MC_ROLLRATE_D, 0.005),
    PARAM_FLOAT(MC_PITCHRATE_D, 0.005),
    PARAM_FLOAT(MC_YAWRATE_D, 0.002),
    PARAM_FLOAT(MC_ROLLRATE_FF, 0.03),
    PARAM_FLOAT(MC_PITCHRATE_FF, 0.03),
    PARAM_FLOAT(MC_YAWRATE_FF, 0.05),
    /* P2d: one authority knob -- the I/D clamps are derived from it (see
     * update_rate_limits()), so there is no separate limit to tune.
     * 0.5 reproduces the old defaults: D +/-0.5, I +/-0.2. */
    PARAM_FLOAT(MC_RATE_AUTH, 0.5),
    PARAM_FLOAT(MC_RATE_XY_LIM, PI / 2),
    PARAM_FLOAT(MC_RATE_Z_LIM, PI),
    PARAM_FLOAT(MC_HOVER_THRO, 0.5),
    /* P0 safety switch (runtime, no model regeneration needed) */
    PARAM_UINT8(MC_SAFE_COL_LIMIT_EN, 1),
    /* Air-mode: 1 = Betaflight-like minimal collective shift (authority
     * first), 0 = differential scaling below half throttle (thrust first) */
    PARAM_UINT8(MC_AIRMODE, 1),
    /* BF-like motor idle while armed (us). Disarm is the only way to stop the
     * motors; set to 1000 to force a hard stop at zero throttle. */
    PARAM_UINT16(MC_MOTOR_IDLE, 1055),
    /* TPA (throttle PID attenuation): attenuate roll/pitch P/D above the
     * breakpoint so the rate loop gain does not grow with throttle.
     * MC_TPA_RATE=0 disables it (0..1). MC_TPA_BREAKPOINT is in us. */
    PARAM_FLOAT(MC_TPA_RATE, 0.5),
    PARAM_FLOAT(MC_TPA_BREAKPOINT, 1350),
    /* P2b: iterm relax (0=off) + anti-windup is always on with the AUTH clamp;
     * P3-4: anti-gravity gain (0=off). Both default off for safe rollout. */
    PARAM_FLOAT(MC_ITM_RELAX, 0.0),
    PARAM_FLOAT(MC_AG_GAIN, 0.0),
    /* P2b anti-windup switch: 1 = freeze I at the authority limit (default) */
    PARAM_UINT8(MC_ITM_WINDUP_EN, 1),
};
PARAM_GROUP_DEFINE(CONTROL, __param_list);

/* P0 safety switch, linked to the CONTROL param in init_parameter() */
static uint8_t mc_safe_col_limit_en = 1;
/* Motor idle floor in flight (us), linked to MC_MOTOR_IDLE */
static uint16_t mc_motor_idle = 1055;
/* Rate-loop authority (P2d), linked to MC_RATE_AUTH; I/D clamps derive from it */
static float mc_rate_auth = 0.5f;

/* define log data */
static mlog_elem_t Control_Out_Elems[] = {
    MLOG_ELEMENT(timestamp, MLOG_UINT32),
    MLOG_ELEMENT_VEC(actuator_cmd, MLOG_UINT16, 16),
};
MLOG_BUS_DEFINE(Control_Out, Control_Out_Elems);

static McnNode_t fms_out_nod;
static McnNode_t ins_out_nod;

static int Control_Out_ID;
static mavlink_system_t mavlink_system;
static mavlink_message_t msg;

fmt_model_info_t control_model_info;

static int control_out_echo(void* param)
{
    Control_Out_Bus control_out;

    if (mcn_copy_from_hub((McnHub*)param, &control_out) != FMT_EOK)
        return -1;

    printf("timestamp:%d actuator:", control_out.timestamp);
    for (uint8_t i = 0; i < 16; i++) {
        if (control_out.actuator_cmd[i] > 0) {
            printf(" %d", control_out.actuator_cmd[i]);
        } else {
            break;
        }
    }
    printf("\n");
    return 0;
}

static void init_parameter(void)
{
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_P), &CONTROL_PARAM.MC_VEL_XY_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_I), &CONTROL_PARAM.MC_VEL_XY_I));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_D), &CONTROL_PARAM.MC_VEL_XY_D));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_P), &CONTROL_PARAM.MC_VEL_Z_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_I), &CONTROL_PARAM.MC_VEL_Z_I));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_D), &CONTROL_PARAM.MC_VEL_Z_D));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_I_MIN), &CONTROL_PARAM.MC_VEL_XY_I_MIN));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_I_MAX), &CONTROL_PARAM.MC_VEL_XY_I_MAX));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_D_MIN), &CONTROL_PARAM.MC_VEL_XY_D_MIN));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_XY_D_MAX), &CONTROL_PARAM.MC_VEL_XY_D_MAX));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_I_MIN), &CONTROL_PARAM.MC_VEL_Z_I_MIN));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_I_MAX), &CONTROL_PARAM.MC_VEL_Z_I_MAX));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_D_MIN), &CONTROL_PARAM.MC_VEL_Z_D_MIN));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_VEL_Z_D_MAX), &CONTROL_PARAM.MC_VEL_Z_D_MAX));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLL_P), &CONTROL_PARAM.MC_ROLL_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_PITCH_P), &CONTROL_PARAM.MC_PITCH_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLL_PITCH_LIM), &CONTROL_PARAM.MC_ROLL_PITCH_LIM));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLLRATE_P), &CONTROL_PARAM.MC_ROLLRATE_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_PITCHRATE_P), &CONTROL_PARAM.MC_PITCHRATE_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_YAWRATE_P), &CONTROL_PARAM.MC_YAWRATE_P));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLLRATE_I), &CONTROL_PARAM.MC_ROLLRATE_I));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_PITCHRATE_I), &CONTROL_PARAM.MC_PITCHRATE_I));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_YAWRATE_I), &CONTROL_PARAM.MC_YAWRATE_I));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLLRATE_D), &CONTROL_PARAM.MC_ROLLRATE_D));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_PITCHRATE_D), &CONTROL_PARAM.MC_PITCHRATE_D));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_YAWRATE_D), &CONTROL_PARAM.MC_YAWRATE_D));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ROLLRATE_FF), &CONTROL_PARAM.MC_ROLLRATE_FF));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_PITCHRATE_FF), &CONTROL_PARAM.MC_PITCHRATE_FF));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_YAWRATE_FF), &CONTROL_PARAM.MC_YAWRATE_FF));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_RATE_AUTH), &mc_rate_auth));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_RATE_XY_LIM), &CONTROL_PARAM.MC_RATE_XY_LIM));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_RATE_Z_LIM), &CONTROL_PARAM.MC_RATE_Z_LIM));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_HOVER_THRO), &CONTROL_PARAM.MC_HOVER_THRO));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_SAFE_COL_LIMIT_EN), &mc_safe_col_limit_en));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_AIRMODE), &CONTROL_PARAM.MC_AIRMODE));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_MOTOR_IDLE), &mc_motor_idle));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_TPA_RATE), &CONTROL_PARAM.MC_TPA_RATE));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_TPA_BREAKPOINT), &CONTROL_PARAM.MC_TPA_BREAKPOINT));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ITM_RELAX), &CONTROL_PARAM.MC_ITM_RELAX));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_AG_GAIN), &CONTROL_PARAM.MC_AG_GAIN));
    FMT_CHECK(param_link_variable(PARAM_GET(CONTROL, MC_ITM_WINDUP_EN), &CONTROL_PARAM.MC_ITM_WINDUP_EN));
}

/* ---------------------------------------------------------------------------
 * P0: manual-mode collective thrust safety guard
 *
 * The Control_Allocation used to boost the collective throttle without any
 * gating (crude +/-0.2 corr with a 10%/90% dead-band).  It is now modelled on
 * Betaflight legacy airmode (minimal collective shift), but while the rate
 * loop is still being tuned this firmware-side guard keeps the "throttle
 * stick == thrust" contract in manual modes.
 *
 * This guard runs after Controller_step() and enforces:
 *   1) MC_SAFE_COL_LIMIT_EN=1, manual attitude modes (ctrl_mode <= 3) while
 *      armed/running (status == 3): mean(motor[0..3]) must not exceed
 *      FMS_Out.throttle_cmd. The differential is shifted/scaled down so the
 *      mean equals the command exactly while keeping the torque direction and
 *      fitting the 1000..2000us range.
 *
 * Motor stop is NOT handled here: only disarm (status == 1) stops the motors,
 * as commanded by the pilot's arm channel.  A zero throttle stick keeps the
 * motors at idle/low output, exactly like Betaflight.
 *
 * The switch is a runtime CONTROL param (default enabled) and can be changed
 * with "param set CONTROL MC_SAFE_COL_LIMIT_EN 0" without a rebuild.
 * ------------------------------------------------------------------------- */
#define MC_MOTOR_PWM_MIN               1000.0f
#define MC_MOTOR_PWM_MAX               2000.0f

static void manual_throttle_guard(void)
{
    Control_Out_Bus* out = &Controller_Y.Control_Out;
    float thr_cmd;
    float m[4];
    float mean, up, dn, k;
    int i;

    /* Only manual attitude modes while armed & running; altitude/position
     * control owns its throttle through the vertical velocity loop.
     * PATCH (hand-edit): Acro (ctrl_mode 2) is left to airmode - the guard
     * would cancel airmode's collective shift and starve low-throttle
     * authority (prop-wash recovery, zero-throttle flips). */
    if (Controller_U.FMS_Out.ctrl_mode > 3 ||
        Controller_U.FMS_Out.ctrl_mode == 2 ||
        Controller_U.FMS_Out.status != 3) {
        return;
    }

    thr_cmd = (float)Controller_U.FMS_Out.throttle_cmd;
    if (thr_cmd < MC_MOTOR_PWM_MIN) {
        thr_cmd = MC_MOTOR_PWM_MIN;
    } else if (thr_cmd > MC_MOTOR_PWM_MAX) {
        thr_cmd = MC_MOTOR_PWM_MAX;
    }

    if (mc_safe_col_limit_en) {
        m[0] = (float)out->actuator_cmd[0];
        m[1] = (float)out->actuator_cmd[1];
        m[2] = (float)out->actuator_cmd[2];
        m[3] = (float)out->actuator_cmd[3];
        mean = (m[0] + m[1] + m[2] + m[3]) * 0.25f;

        /* Only clamp the "collective thrust raised" direction; lower thrust
         * than commanded is the safe transient direction. */
        if (mean > thr_cmd) {
            up = 0.0f;
            dn = 0.0f;
            for (i = 0; i < 4; i++) {
                float d = m[i] - mean;
                if (d > up) {
                    up = d;
                }
                if (-d > dn) {
                    dn = -d;
                }
            }

            /* Scale the differential so that thr_cmd +/- diff stays within
             * [1000, 2000]; with this k the mean is exactly thr_cmd. */
            k = 1.0f;
            if (up > MC_MOTOR_PWM_MAX - thr_cmd) {
                k = (MC_MOTOR_PWM_MAX - thr_cmd) / up;
            }
            if (dn > thr_cmd - MC_MOTOR_PWM_MIN) {
                float k2 = (thr_cmd - MC_MOTOR_PWM_MIN) / dn;
                if (k2 < k) {
                    k = k2;
                }
            }

            for (i = 0; i < 4; i++) {
                float v = thr_cmd + (m[i] - mean) * k;
                if (v < MC_MOTOR_PWM_MIN) {
                    v = MC_MOTOR_PWM_MIN;
                }
                if (v > MC_MOTOR_PWM_MAX) {
                    v = MC_MOTOR_PWM_MAX;
                }
                out->actuator_cmd[i] = (uint16_t)(v + 0.5f);
            }
        }
    }

    /* BF-like idle floor while armed in manual modes: only disarm stops the
     * motors, a zero throttle stick keeps them spinning at MC_MOTOR_IDLE
     * (default 1055us ~= BF motor_idle 5.5%). */
    {
        uint16_t idle = mc_motor_idle;
        if (idle < 1000) {
            idle = 1000;
        } else if (idle > 2000) {
            idle = 2000;
        }
        for (i = 0; i < 4; i++) {
            if (out->actuator_cmd[i] < idle) {
                out->actuator_cmd[i] = idle;
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * P2d: derive rate-loop I/D limits from a single authority parameter.
 *
 * Other flight controllers do not expose per-term limits: Betaflight clamps
 * the summed torque with pidSumLimit (normalized to the mixer) and derives
 * the I limit from it via iterm_windup (80%).  FMT instead had four
 * independent knobs whose values had no relation to the mixer scale, which
 * is exactly what made "tuning the limits" look necessary.
 *
 * Here one knob remains:
 *   MC_RATE_AUTH = 0.5 -> D clamp +/-0.5, I clamp +/-0.2 (old defaults)
 * The I fraction (0.4) keeps the previous numeric behaviour.  The limits are
 * recomputed every control step so a runtime param set takes effect at once.
 * ------------------------------------------------------------------------- */
#define MC_RATE_I_FRACTION   0.4f

static void update_rate_limits(void)
{
    float auth = mc_rate_auth;

    if (auth < 0.05f) {
        auth = 0.05f;
    } else if (auth > 1.0f) {
        auth = 1.0f;
    }

    CONTROL_PARAM.MC_RATE_D_MIN = -auth;
    CONTROL_PARAM.MC_RATE_D_MAX = auth;
    CONTROL_PARAM.MC_RATE_I_MIN = -MC_RATE_I_FRACTION * auth;
    CONTROL_PARAM.MC_RATE_I_MAX = MC_RATE_I_FRACTION * auth;
}

void control_interface_step(uint32_t timestamp)
{
    if (mcn_poll(fms_out_nod)) {
        mcn_copy(MCN_HUB(fms_output), fms_out_nod, &Controller_U.FMS_Out);
    }

    if (mcn_poll(ins_out_nod)) {
        mcn_copy(MCN_HUB(ins_output), ins_out_nod, &Controller_U.INS_Out);
    }

    /* P2d: refreshed before Controller_step() consumes the clamps */
    update_rate_limits();

    Controller_step();

    /* P0 hotfix: keep manual-mode collective thrust <= pilot throttle command
     * (see manual_throttle_guard).  Motor stop is left to disarm only. */
    manual_throttle_guard();

    mcn_publish(MCN_HUB(control_output), &Controller_Y.Control_Out);

    DEFINE_TIMETAG(control_output, 100);
    /* Log Control output bus data */
    if (check_timetag(TIMETAG(control_output))) {
        /* Log Control out data */
        mlog_push_msg((uint8_t*)&Controller_Y.Control_Out, Control_Out_ID, sizeof(Control_Out_Bus));

        /* send attitude command to gcs */
        Euler e = { .roll = att_cmd_B_rad[0], .pitch = att_cmd_B_rad[1], .yaw = 0 };
        quaternion q;
        mavlink_attitude_target_t att_target;

        quaternion_fromEuler(e, &q);

        att_target.time_boot_ms = systime_now_ms();
        att_target.type_mask = 64; /* ignore throttle */
        att_target.body_roll_rate = rate_cmd_B_radPs[0];
        att_target.body_pitch_rate = rate_cmd_B_radPs[1];
        att_target.body_yaw_rate = rate_cmd_B_radPs[2];
        att_target.q[0] = q.w;
        att_target.q[1] = q.x;
        att_target.q[2] = q.y;
        att_target.q[3] = q.z;

        mavlink_msg_attitude_target_encode(mavlink_system.sysid, mavlink_system.compid, &msg, &att_target);
        mavproxy_send_msg(MAVPROXY_GCS_CHAN, &msg, false);
    }
}

void control_interface_init(void)
{
    control_model_info.period = CONTROL_EXPORT.period;
    control_model_info.info = (char*)CONTROL_EXPORT.model_info;

    mcn_advertise(MCN_HUB(control_output), control_out_echo);

    fms_out_nod = mcn_subscribe(MCN_HUB(fms_output), NULL);
    ins_out_nod = mcn_subscribe(MCN_HUB(ins_output), NULL);

    Control_Out_ID = mlog_get_bus_id("Control_Out");
    FMT_ASSERT(Control_Out_ID >= 0);

    Controller_init();

    init_parameter();

    mavlink_system = mavproxy_get_system();
}