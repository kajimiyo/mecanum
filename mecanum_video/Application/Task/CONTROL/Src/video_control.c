#include "video_control.h"
#include "chassis_link.h"
#include "usart.h"
#include <math.h>

static float limit(float value, float max)
{
    return fminf(max, fmaxf(-max, value));
}

static float deadband(float value, float width)
{
    return copysignf(fmaxf(0, fabsf(value) - width), value);
}

/* 正偏差表示线在右方。微分只在新图像上更新，启动首帧不求导。 */
static void plan_motion(VideoControlState *next, const VideoControlState *prev,
                        const VisionResult_t *r)
{
    VideoControlCommand_t *cmd = &next->command;
    cmd->enable = true;
    next->lateral = deadband(r->lateral_error, TRACK_LAT_DEAD);
    next->heading = deadband(r->heading_error, TRACK_HEAD_DEAD);
    float ceiling = TRACK_START_VY;
    float dt = 0.0f;
    if (prev->command.enable && !prev->line_loss_test) {
        dt = (float)(r->timestamp_ms - prev->command.timestamp_ms);
        if (dt > 0) {
            float alpha = dt / (TRACK_D_TAU_MS + dt);
            next->lateral_rate = (1 - alpha) * prev->lateral_rate +
                1000 * (next->lateral - prev->lateral) / (TRACK_D_TAU_MS + dt);
            next->heading_rate = (1 - alpha) * prev->heading_rate +
                1000 * (next->heading - prev->heading) / (TRACK_D_TAU_MS + dt);
        }
        if (!next->confirmed) {
            ceiling = fminf(ceiling, prev->command.vy);
        } else {
            /* 启动时可能沿用刚采集的旧帧，起步前的时间不计入加速。 */
            float elapsed = (float)(next->last_update_ms - next->start_ms);
            ceiling = prev->command.vy + TRACK_ACCEL * fminf(dt, elapsed) * 0.001f;
        }
    }
    float curve = next->curve_valid ? r->curve_angle : 0;
    /* 让车头对准路线。近端横偏负责回线，航向项在接近中心时帮助回正。 */
    cmd->vx = 0.0f;
    float lateral_turn = TRACK_LAT_KP * next->lateral + TRACK_LAT_KD * next->lateral_rate;
    float heading_turn = TRACK_HEAD_KP * next->heading + TRACK_HEAD_KD * next->heading_rate;
    float curve_turn = TRACK_CURVE_K * deadband(curve, CURVE_THRESHOLD_DEG);
    float base_turn = lateral_turn + heading_turn + curve_turn;

    /* 只对连续同侧的横偏积分。每帧状态从零开始，回中、换边、丢线和停车均清零。 */
    if (prev->confirmed && next->confirmed && r->confidence >= TRACK_START_SCORE &&
        prev->lateral * next->lateral > 0.0f) {
        float integral = prev->lateral_i + TRACK_LAT_KI * next->lateral * (dt * 0.001f);
        /* 回线时随比例项收小，并按该方向剩余的转向余量防止积分饱和。 */
        float room = TRACK_OMEGA_MAX - (next->lateral > 0 ? base_turn : -base_turn);
        float cap = fminf(TRACK_LAT_I_MAX, TRACK_LAT_KP * fabsf(next->lateral));
        next->lateral_i = limit(integral, fminf(cap, fmaxf(0.0f, room)));
    }
    cmd->omega = limit(base_turn + next->lateral_i, TRACK_OMEGA_MAX);

    /* 弯道限速与转向饱和分开，避免上调转向上限时反而推迟减速。 */
    float severity = fmaxf(fabsf(next->lateral) / 32, fabsf(next->heading) / 25);
    severity = fmaxf(severity, fabsf(curve) / 30);
    severity = fmaxf(severity, fabsf(cmd->omega) / TRACK_SLOW_OMEGA);
    float quality = next->curve_valid ?
        (r->confidence - LINE_MIN_SCORE) / (0.90f - LINE_MIN_SCORE) : 0;
    float turn_cap = VIDEO_CRUISE_MIN + fmaxf(0, 1 - severity) *
                     (TRACK_STRAIGHT_VY - VIDEO_CRUISE_MIN);
    float quality_cap = TRACK_START_VY + limit(quality, 1) * (TRACK_STRAIGHT_VY - TRACK_START_VY);
    cmd->vy = fminf(ceiling, fminf(turn_cap, quality_cap));
}

static void decide(VideoControlState *next, const VideoControlState *prev, const VisionResult_t *r,
                   uint32_t now, const ChassisStatus *link)
{
    if (prev->locked || !next->heading_valid) return;
    unsigned drive = link->flags & (CH_BRAKE | CH_ENABLED);
    bool continuous = prev->received && !prev->expired &&
                      now - prev->last_update_ms < VISION_TIMEOUT_MS &&
                      r->timestamp_ms - prev->command.timestamp_ms < VISION_TIMEOUT_MS;
    if (!prev->command.enable) {
        if (drive != CH_BRAKE || link->tx_enabled || r->confidence < TRACK_START_SCORE) return;
        if (continuous) next->good_frames = prev->good_frames;
        if (next->new_frame && next->good_frames < TRACK_START_FRAMES) ++next->good_frames;
        next->ready = next->good_frames >= TRACK_START_FRAMES;
        if (!next->ready || now < TRACK_BOOT_DELAY_MS) return;
        next->ready = false;
        next->start_ms = now;
    } else {
        if (!continuous) return;
        next->start_ms = prev->start_ms;
        next->confirmed = drive == CH_ENABLED;
        if (!next->new_frame) {
            next->command = prev->command;
            next->lateral = prev->lateral;
            next->heading = prev->heading;
            next->lateral_i = prev->lateral_i;
            next->lateral_rate = prev->lateral_rate;
            next->heading_rate = prev->heading_rate;
            return;
        }
    }
    plan_motion(next, prev, r);
}

/* 清障使用图像采集时间，重复读取同一帧不会推动计时。 */
static bool obstacle_stop(VideoControlState *next, const VideoControlState *prev,
                          const VisionResult_t *r, const ChassisStatus *link)
{
    if (!prev->obstacle_wait && r->obstacle_pct < OBSTACLE_STOP_PCT) return false;
    next->obstacle_wait = true;
    next->paused_run = prev->command.enable || prev->paused_run;
    if (r->obstacle_pct >= OBSTACLE_CLEAR_PCT) next->stop_reason = "BLOCKED";
    else if (!next->line_found) next->stop_reason = "NO_LINE";
    else if (!next->valid) next->stop_reason = "LOW_CONF";
    else if (!next->heading_valid) next->stop_reason = "NO_HEAD";
    else if (!r->forward_line) next->stop_reason = "NO_PATH";
    else if (!link || link->state != CH_OK || link->tx_enabled ||
             (link->flags & (CH_BRAKE | CH_ENABLED | CH_TIMEOUT | CH_FAULT)) != CH_BRAKE)
        next->stop_reason = "WAIT_BRAKE";
    if (next->stop_reason) return true;

    next->clearing = true;
    bool continuous = prev->clearing && next->last_update_ms - prev->last_update_ms < VISION_TIMEOUT_MS &&
                      r->timestamp_ms - prev->command.timestamp_ms < VISION_TIMEOUT_MS;
    next->clear_since_ms = continuous ? prev->clear_since_ms : r->timestamp_ms;
    /* 清障只要求循迹有效。计时完成后仍须通过连续高置信度启动检查。
       置信度短暂介于运行门限和启动门限之间，不清空已确认的空路时间。 */
    if (r->timestamp_ms - next->clear_since_ms < OBSTACLE_CLEAR_MS) {
        next->stop_reason = "CLEAR_HOLD";
        return true;
    }
    next->stop_reason = r->confidence < TRACK_START_SCORE ? "LOW_CONF" : "WAIT_START";
    return false;
}

/* 故障优先级高于短暂丢线和障碍等待，保留首次锁定原因供低频日志查看。 */
static const char *drive_fault(const VideoControlState *prev, const VideoControlState *next,
                               const VisionResult_t *r, const ChassisStatus *link)
{
    if (!link || link->state != CH_OK) return "LINK";
    if (link->flags & CH_FAULT) return "CH_FAULT";
    if (link->flags & CH_TIMEOUT) return "CH_TIMEOUT";
    if (!r || next->expired) return "IMAGE";
    if (prev->received && (next->last_update_ms - prev->last_update_ms >= VISION_TIMEOUT_MS ||
        r->timestamp_ms - prev->command.timestamp_ms >= VISION_TIMEOUT_MS)) return "FRAME_GAP";
    unsigned drive = link->flags & (CH_BRAKE | CH_ENABLED);
    if (prev->confirmed && drive != CH_ENABLED) return "CH_BRAKE";
    if (prev->command.enable && drive != CH_ENABLED &&
        (drive != CH_BRAKE || next->last_update_ms - prev->start_ms >= CHASSIS_TIMEOUT_MS))
        return "NO_ENABLE";
    if (!isfinite(r->confidence) || r->confidence < 0 || r->confidence > 1 ||
        !isfinite(r->lateral_error) || fabsf(r->lateral_error) > 94 ||
        !isfinite(r->heading_error) || fabsf(r->heading_error) > 180 ||
        !isfinite(r->curve_angle) || fabsf(r->curve_angle) > 180) return "BAD_DATA";
    return NULL;
}

void VideoControl_Update(VideoControlState *state, const VisionResult_t *result, uint32_t now,
                         const ChassisStatus *link)
{
    if (!state) return;
    VideoControlState next = {.last_update_ms = now};
    if (result) {
        next.received = true;
        next.new_frame = !state->received || result->frame_id != state->command.frame_id;
        next.command.frame_id = result->frame_id;
        next.command.timestamp_ms = result->timestamp_ms;
        next.age_ms = now - result->timestamp_ms;
        /* 同一帧超时后保持失效，即使计时器在长时间断流期间回绕。 */
        next.expired = next.age_ms >= VISION_TIMEOUT_MS || (!next.new_frame &&
            (state->expired || result->timestamp_ms != state->command.timestamp_ms));
        next.line_found = result->line_found;
        next.valid = !next.expired && next.line_found && isfinite(result->lateral_error) &&
                     result->confidence >= LINE_MIN_SCORE && result->confidence <= 1;
        next.heading_valid = next.valid && result->heading_valid && isfinite(result->heading_error);
        next.curve_valid = next.heading_valid && result->curve_valid && isfinite(result->curve_angle);
    }
    const char *fault = drive_fault(state, &next, result, link);
    bool blocked = result && obstacle_stop(&next, state, result, link);
#if TRACK_LINE_LOSS_TEST
    /* 仅架空对照测试。启动仍要求连续有效帧，丢线不能从静止起步。
       G0 要求 VALID 和 LINE 才能运行，测试期间只沿用上次的这两位。
       帧号、采集时间和检测结果仍取当前帧，不沿用转向或横移。 */
    if (!fault && !blocked && !state->locked && state->command.enable &&
        !next.line_found && (next.new_frame || state->line_loss_test)) {
        next.line_loss_test = true;
        next.start_ms = state->start_ms;
        next.confirmed = (link->flags & (CH_BRAKE | CH_ENABLED)) == CH_ENABLED;
        next.command.vision_flags = state->command.vision_flags & (CMD_VALID | CMD_LINE);
        next.command.enable = true;
        next.command.vy = TRACK_START_VY;
        *state = next;
        return;
    }
#endif
    if (!blocked && next.valid) {
        next.command.vision_flags = CMD_VALID | CMD_LINE;
        if (next.heading_valid) next.command.vision_flags |= CMD_HEADING;
        if (next.curve_valid) next.command.vision_flags |= CMD_CURVE;
        if (!fault) decide(&next, state, result, now, link);
    }
    const char *miss = !next.line_found ? "NO_LINE" : !next.valid ? "LOW_CONF" :
                       !next.heading_valid ? "NO_HEAD" : NULL;
    bool active = state->command.enable || state->paused_run;
    next.locked = state->locked || (active && fault);
    if (state->locked) next.stop_reason = state->stop_reason;
    else if (fault) next.stop_reason = fault;
    if (!next.locked && !next.obstacle_wait && !fault) {
        /* 识别中断当帧立即刹车。仅允许新鲜图像在短窗口内通过原有的
           刹车反馈、置信度和连续三帧检查，不能靠重复帧或反复丢线续期。 */
        if (state->recovering || (state->command.enable && next.new_frame && miss)) {
            next.recover_since_ms = state->recovering ? state->recover_since_ms : result->timestamp_ms;
            next.stop_reason = state->recovering ? state->stop_reason : miss;
            next.locked = now - next.recover_since_ms >= TRACK_RECOVER_MS;
            next.paused_run = next.recovering = !next.locked && !next.command.enable;
        } else if (state->command.enable && !next.command.enable) {
            next.locked = true;
            next.stop_reason = miss ? miss : "INVALID";
        } else if (!next.command.enable) {
            next.stop_reason = miss ? miss : result->confidence < TRACK_START_SCORE ? "LOW_CONF" :
                               now < TRACK_BOOT_DELAY_MS ? "BOOT" : "WAIT_START";
        }
    }
    if (next.locked) {
        next.command.enable = false;
        next.command.vx = next.command.vy = next.command.omega = 0;
    }
    if (next.locked || next.command.enable)
        next.paused_run = next.obstacle_wait = next.clearing = false;
    if (next.command.enable) next.stop_reason = NULL;
    *state = next;
}

static int16_t encode_target(float value)
{
    float raw = value * VIDEO_COMMAND_SCALE;
    if (raw >= INT16_MAX) return INT16_MAX;
    if (raw <= INT16_MIN) return INT16_MIN;
    return (int16_t)lroundf(raw);
}

void VideoControl_Send(const VideoControlCommand_t *command)
{
    uint16_t id = command ? (uint16_t)command->frame_id : 0;
    if (!command || !command->enable ||
        HAL_GetTick() - command->timestamp_ms >= VISION_TIMEOUT_MS ||
        !isfinite(command->vx) || !isfinite(command->vy) || !isfinite(command->omega)) {
        Chassis_SendStop(id);
        return;
    }

    /* 只限制正向巡航。停车、倒车、横移和转向不套用前进下限。 */
    float vy = command->vy;
    if (vy > 0.0f) vy = fminf(VIDEO_CRUISE_MAX, fmaxf(VIDEO_CRUISE_MIN, vy));
    Chassis_SendCommand(id, CMD_ENABLE | command->vision_flags,
                        encode_target(command->vx), encode_target(vy), encode_target(command->omega));
}
