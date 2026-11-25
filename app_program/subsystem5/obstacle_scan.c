/* Buddy 5 decision logic: classify a completed three-direction scan. */
#include <stdbool.h>

#include "obstacle_scan.h"

#define S5_MIN_SIDE_RANGE_X10     (250U)
#define S5_MIN_VALID_DISTANCE_X10 (20U)
#define S5_MAX_VALID_DISTANCE_X10 (4000U)
#define S5_MAX_SCAN_SAMPLES       (17U)
#define S5_MAX_EDGE_SCAN_SAMPLES  (53U)
#define S5_EDGE_CONSECUTIVE_SAMPLES (3U)
#define S5_SCAN_DIRECTION_MIN_FAR_RUN (3U)
#define S5_SCAN_DIRECTION_MIN_ADVANTAGE (3U)
#define S5_COARSE_DIRECTION_MIN_FAR_RANGE_CM_X10 \
	(S5_PROFILE_NEAR_DISTANCE_X10)
#define S5_COARSE_DIRECTION_MIN_ADVANTAGE_CM_X10 (200U)
/* Two-ping coarse positions are admitted only after the scanner's agreement
 * checks; otherwise it takes a third ping or marks the position incomplete. */
#define S5_MIN_VALID_SCAN_PINGS         (2U)
#define S5_POSITIONING_MAX_LATERAL_CM_X10 (350U)
#define S5_POSITIONING_MAX_ADVANCE_CM_X10 (450U)
#define S5_POSITIONING_MAX_NEAR_ANGLE_DEG_X10 (600)
#define S5_POSITIONING_MAX_TURN_ANGLE_DEG_X10 (650U)
#define S5_POSITIONING_FORWARD_ANGLE_TOLERANCE_DEG_X10 (10)

typedef struct
{
    uint16_t pulse_us;
    int16_t angle_deg_x10;
} s5_servo_angle_calibration_t;

static const s5_servo_angle_calibration_t s5_servo_angle_calibration[] = {
    /* Visual estimates; 2150/2200 us are extrapolated from measured sweep. */
    { 900U, -600},
    { 950U, -580},
    {1000U, -550},
    {1050U, -530},
    {1100U, -430},
    {1150U, -380},
    {1200U, -370},
    {1250U, -310},
    {1300U, -220},
    {1350U, -180},
    {1400U, -140},
    {1450U, -130},
    {1500U,  -80},
    {1550U,  -50},
    {1600U,    0},
    {1650U,   50},
    {1700U,  100},
    {1750U,  120},
    {1800U,  150},
    {1850U,  200},
    {1900U,  250},
    {1950U,  290},
    {2000U,  330},
    {2050U,  380},
    {2100U,  420},
    {2150U,  460},
    {2200U,  500}
};

typedef struct
{
    uint16_t q1000 : 10;
} s5_trig_value_t;

int16_t s5_profile_angle_for_servo_pulse(uint16_t pulse_us)
{
    uint8_t index;
    int32_t angle_delta;
    int32_t scaled_delta;

    if (pulse_us < s5_servo_angle_calibration[0].pulse_us ||
        pulse_us > s5_servo_angle_calibration[
            (sizeof(s5_servo_angle_calibration) /
             sizeof(s5_servo_angle_calibration[0])) - 1U].pulse_us) {
        return S5_SCAN_ANGLE_UNCALIBRATED;
    }

    for (index = 0U;
         index + 1U <
             (sizeof(s5_servo_angle_calibration) /
              sizeof(s5_servo_angle_calibration[0]));
         index++) {
        const s5_servo_angle_calibration_t *lower =
            &s5_servo_angle_calibration[index];
        const s5_servo_angle_calibration_t *upper =
            &s5_servo_angle_calibration[index + 1U];

        if (pulse_us <= upper->pulse_us) {
            angle_delta = (int32_t)upper->angle_deg_x10 -
                lower->angle_deg_x10;
            scaled_delta = angle_delta *
                (int32_t)(pulse_us - lower->pulse_us);
            scaled_delta += scaled_delta >= 0 ? 50 : -50;
            return (int16_t)(lower->angle_deg_x10 +
                scaled_delta /
                    (int32_t)(upper->pulse_us - lower->pulse_us));
        }
    }

    return S5_SCAN_ANGLE_UNCALIBRATED;
}

static const s5_trig_value_t s5_sin_deg_q1000[19] = {
    {0U}, {87U}, {174U}, {259U}, {342U}, {423U}, {500U},
    {574U}, {643U}, {707U}, {766U}, {819U}, {866U},
    {906U}, {940U}, {966U}, {985U}, {996U}, {1000U}
};

static const s5_trig_value_t s5_cos_deg_q1000[19] = {
    {1000U}, {996U}, {985U}, {966U}, {940U}, {906U}, {866U},
    {819U}, {766U}, {707U}, {643U}, {574U}, {500U},
    {423U}, {342U}, {259U}, {174U}, {87U}, {0U}
};

static bool s5_distance_valid(uint16_t distance_cm_x10)
{
    return distance_cm_x10 >= S5_MIN_VALID_DISTANCE_X10 &&
           distance_cm_x10 <= S5_MAX_VALID_DISTANCE_X10;
}

static bool s5_scan_lateral_cm_x10(
    const s5_scan_sample_t *sample,
    int16_t *lateral_cm_x10
)
{
    uint16_t angle_abs_x10;
    uint16_t index;
    uint16_t remainder;
    uint16_t sin_q1000;
    int32_t lateral;

    if (sample == 0 || lateral_cm_x10 == 0 ||
        sample->angle_deg_x10 < -600 || sample->angle_deg_x10 > 600) {
        return false;
    }

    angle_abs_x10 = (uint16_t)(sample->angle_deg_x10 < 0
        ? -sample->angle_deg_x10 : sample->angle_deg_x10);
    index = (uint16_t)(angle_abs_x10 / 50U);
    remainder = (uint16_t)(angle_abs_x10 % 50U);
    if (index >= 12U && remainder != 0U) return false;
    if (index >= 12U) {
        sin_q1000 = s5_sin_deg_q1000[12].q1000;
    } else {
        sin_q1000 = (uint16_t)(s5_sin_deg_q1000[index].q1000 +
            ((uint32_t)(s5_sin_deg_q1000[index + 1U].q1000 -
                s5_sin_deg_q1000[index].q1000) * remainder) / 50U);
    }

    lateral = ((int32_t)sample->distance_cm_x10 * sin_q1000) / 1000;
    if (sample->angle_deg_x10 < 0) lateral = -lateral;
    *lateral_cm_x10 = (int16_t)lateral;
    return true;
}

static uint16_t s5_scan_forward_cm_x10(const s5_scan_sample_t *sample)
{
    uint16_t angle_abs_x10;
    uint16_t index;
    uint16_t remainder;
    uint16_t cos_q1000;
    uint16_t sin_q1000;

    angle_abs_x10 = (uint16_t)(sample->angle_deg_x10 < 0
        ? -sample->angle_deg_x10 : sample->angle_deg_x10);
    index = (uint16_t)(angle_abs_x10 / 50U);
    remainder = (uint16_t)(angle_abs_x10 % 50U);
    if (index >= 12U) {
        cos_q1000 = s5_cos_deg_q1000[12].q1000;
    } else {
        cos_q1000 = (uint16_t)(s5_cos_deg_q1000[index].q1000 -
            ((uint32_t)(s5_cos_deg_q1000[index].q1000 -
                s5_cos_deg_q1000[index + 1U].q1000) * remainder) / 50U);
    }

    return (uint16_t)(((uint32_t)sample->distance_cm_x10 * cos_q1000) / 1000U);
}

static uint16_t s5_ceil_sqrt_u32(uint32_t value)
{
    uint32_t root = 0U;

    while (root * root < value) root++;
    return (uint16_t)root;
}

static void s5_sin_cos_for_angle_q1000(
    uint16_t angle_deg_x10,
    int16_t *sin_q1000,
    int16_t *cos_q1000
)
{
    uint16_t normalized_angle = (uint16_t)(angle_deg_x10 % 3600U);
    uint16_t first_quadrant_angle;
    uint16_t index;
    uint16_t remainder;
    uint16_t sine;
    uint16_t cosine;
    int16_t sine_sign = 1;
    int16_t cosine_sign = 1;

    if (normalized_angle <= 900U) {
        first_quadrant_angle = normalized_angle;
    } else if (normalized_angle <= 1800U) {
        first_quadrant_angle = (uint16_t)(1800U - normalized_angle);
        cosine_sign = -1;
    } else if (normalized_angle <= 2700U) {
        first_quadrant_angle = (uint16_t)(normalized_angle - 1800U);
        sine_sign = -1;
        cosine_sign = -1;
    } else {
        first_quadrant_angle = (uint16_t)(3600U - normalized_angle);
        sine_sign = -1;
    }

    index = (uint16_t)(first_quadrant_angle / 50U);
    remainder = (uint16_t)(first_quadrant_angle % 50U);
    if (index >= 18U) {
        sine = s5_sin_deg_q1000[18].q1000;
        cosine = s5_cos_deg_q1000[18].q1000;
    } else {
        sine = (uint16_t)(s5_sin_deg_q1000[index].q1000 +
            ((uint32_t)(s5_sin_deg_q1000[index + 1U].q1000 -
                s5_sin_deg_q1000[index].q1000) * remainder) / 50U);
        cosine = (uint16_t)(s5_cos_deg_q1000[index].q1000 -
            ((uint32_t)(s5_cos_deg_q1000[index].q1000 -
                s5_cos_deg_q1000[index + 1U].q1000) * remainder) / 50U);
    }
    *sin_q1000 = (int16_t)(sine_sign * (int16_t)sine);
    *cos_q1000 = (int16_t)(cosine_sign * (int16_t)cosine);
}

s5_profile_status_t s5_profile_from_readings(
    uint16_t left_distance_cm_x10,
    uint16_t centre_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_profile_t *profile
)
{
    if (profile == 0) return S5_PROFILE_INVALID;

    profile->valid = 0U;
    profile->left_distance_cm_x10 = 0U;
    profile->centre_distance_cm_x10 = 0U;
    profile->right_distance_cm_x10 = 0U;
    profile->obstacle_detected = 0U;
    profile->candidate_direction = S5_DIRECTION_NONE;
    profile->clearance_valid = 0U;
    profile->safe_to_bypass = 0U;
    profile->obstacle_lateral_cm_x10 = 0;
    profile->obstacle_forward_cm_x10 = 0U;
    profile->obstacle_width_sampled_cm_x10 = 0U;
    profile->geometry_valid = 0U;
    profile->width_valid = 0U;

    if (!s5_distance_valid(left_distance_cm_x10) ||
        !s5_distance_valid(centre_distance_cm_x10) ||
        !s5_distance_valid(right_distance_cm_x10)) {
        return S5_PROFILE_INVALID;
    }

    profile->left_distance_cm_x10 = left_distance_cm_x10;
    profile->centre_distance_cm_x10 = centre_distance_cm_x10;
    profile->right_distance_cm_x10 = right_distance_cm_x10;
    profile->candidate_direction = S5_DIRECTION_NONE;
    /* A close return at any scanned bearing is a stop condition. */
    profile->obstacle_detected =
        left_distance_cm_x10 < S5_DETECT_DISTANCE_X10 ||
        centre_distance_cm_x10 < S5_DETECT_DISTANCE_X10 ||
        right_distance_cm_x10 < S5_DETECT_DISTANCE_X10;
    profile->clearance_valid = 0U;
    profile->safe_to_bypass = 0U;
    profile->valid = 1U;

    if (!profile->obstacle_detected) return S5_PROFILE_OK;

    if (left_distance_cm_x10 < S5_MIN_SIDE_RANGE_X10 &&
        right_distance_cm_x10 < S5_MIN_SIDE_RANGE_X10)
    {
        return S5_PROFILE_OK;
    }

    if (left_distance_cm_x10 >= right_distance_cm_x10 &&
        left_distance_cm_x10 >= S5_MIN_SIDE_RANGE_X10)
    {
        profile->candidate_direction = S5_DIRECTION_LEFT;
    }
    else if (right_distance_cm_x10 >= S5_MIN_SIDE_RANGE_X10)
    {
        profile->candidate_direction = S5_DIRECTION_RIGHT;
    }

    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_geometry_from_scan(
    const s5_scan_sample_t *samples,
    uint8_t sample_count,
    s5_obstacle_profile_t *profile
)
{
    uint8_t nearest;
    uint8_t first;
    uint8_t last;
    uint8_t i;
    uint8_t hit_count;
    int8_t angle_direction;
    int16_t angle_delta;
    int16_t lateral;
    int16_t min_lateral;
    int16_t max_lateral;

    if (profile == 0) return S5_PROFILE_INVALID;

    if (profile->valid == 0U) return S5_PROFILE_INVALID;

    profile->geometry_valid = 0U;
    profile->width_valid = 0U;
    profile->obstacle_lateral_cm_x10 = 0;
    profile->obstacle_forward_cm_x10 = 0U;
    profile->obstacle_width_sampled_cm_x10 = 0U;
    profile->safe_to_bypass = 0U;
    profile->clearance_valid = 0U;

    if (samples == 0 || sample_count == 0U ||
        sample_count > S5_MAX_SCAN_SAMPLES) {
        return S5_PROFILE_INVALID;
    }

    angle_direction = 0;
    for (i = 0U; i < sample_count; i++) {
        if (samples[i].valid == 0U ||
            !s5_distance_valid(samples[i].distance_cm_x10) ||
            samples[i].angle_deg_x10 < -600 ||
            samples[i].angle_deg_x10 > 600) {
            return S5_PROFILE_INVALID;
        }
        if (i > 0U) {
            angle_delta = (int16_t)(samples[i].angle_deg_x10 -
                samples[i - 1U].angle_deg_x10);
            if (angle_delta == 0) return S5_PROFILE_INVALID;
            if (angle_direction == 0) {
                angle_direction = (angle_delta > 0) ? 1 : -1;
            } else if ((angle_direction > 0 && angle_delta < 0) ||
                (angle_direction < 0 && angle_delta > 0)) {
                return S5_PROFILE_INVALID;
            }
        }
    }

    nearest = sample_count;
    for (i = 0U; i < sample_count; i++) {
        if (samples[i].distance_cm_x10 < S5_DETECT_DISTANCE_X10 &&
            (nearest == sample_count || samples[i].distance_cm_x10 <
                samples[nearest].distance_cm_x10)) {
            nearest = i;
        }
    }
    if (nearest == sample_count) return S5_PROFILE_OK;

    first = nearest;
    while (first > 0U && samples[first - 1U].distance_cm_x10 <
        S5_DETECT_DISTANCE_X10) first--;
    last = nearest;
    while ((uint8_t)(last + 1U) < sample_count &&
        samples[last + 1U].distance_cm_x10 < S5_DETECT_DISTANCE_X10) last++;

    if (!s5_scan_lateral_cm_x10(&samples[nearest], &lateral)) {
        return S5_PROFILE_INVALID;
    }
    profile->obstacle_lateral_cm_x10 = lateral;
    profile->obstacle_forward_cm_x10 =
        s5_scan_forward_cm_x10(&samples[nearest]);
    profile->geometry_valid = 1U;

    min_lateral = lateral;
    max_lateral = lateral;
    hit_count = 0U;
    for (i = first; i <= last; i++) {
        if (!s5_scan_lateral_cm_x10(&samples[i], &lateral)) {
            profile->geometry_valid = 0U;
            return S5_PROFILE_INVALID;
        }
        if (lateral < min_lateral) min_lateral = lateral;
        if (lateral > max_lateral) max_lateral = lateral;
        hit_count++;
    }

    if (hit_count >= 2U && first > 0U &&
        (uint8_t)(last + 1U) < sample_count) {
        profile->obstacle_width_sampled_cm_x10 =
            (uint16_t)(max_lateral - min_lateral);
        profile->width_valid = 1U;
    }

    /* No scan can prove lateral clearance without course bounds and car width. */
    profile->clearance_valid = 0U;
    profile->safe_to_bypass = 0U;
    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_find_relative_edges(
    const s5_scan_sample_t *samples,
    uint8_t sample_count,
    uint16_t rise_cm_x10,
    s5_scan_edge_diagnostic_t *diagnostic
)
{
    uint8_t i;
    uint8_t nearest;
    uint8_t consecutive;
    uint32_t threshold;

    if (diagnostic == 0) return S5_PROFILE_INVALID;
    diagnostic->left_edge_found = 0U;
    diagnostic->right_edge_found = 0U;

    if (samples == 0 || sample_count < 3U ||
        sample_count > S5_MAX_EDGE_SCAN_SAMPLES || rise_cm_x10 == 0U) {
        return S5_PROFILE_INVALID;
    }

    nearest = 0U;
    for (i = 0U; i < sample_count; i++) {
        if (samples[i].valid == 0U ||
            !s5_distance_valid(samples[i].distance_cm_x10)) {
            return S5_PROFILE_INVALID;
        }
        if (samples[i].distance_cm_x10 <
                samples[nearest].distance_cm_x10) {
            nearest = i;
        }
    }

    threshold = samples[nearest].distance_cm_x10 + rise_cm_x10;

    consecutive = 0U;
    i = nearest;
    while (i > 0U) {
        i--;
        if (samples[i].distance_cm_x10 >= threshold) {
            consecutive++;
            if (consecutive >= S5_EDGE_CONSECUTIVE_SAMPLES) {
                diagnostic->left_edge_found = 1U;
                break;
            }
        } else {
            consecutive = 0U;
        }
    }

    consecutive = 0U;
    i = nearest;
    while ((uint8_t)(i + 1U) < sample_count) {
        i++;
        if (samples[i].distance_cm_x10 >= threshold) {
            consecutive++;
            if (consecutive >= S5_EDGE_CONSECUTIVE_SAMPLES) {
                diagnostic->right_edge_found = 1U;
                break;
            }
        } else {
            consecutive = 0U;
        }
    }

    return S5_PROFILE_OK;
}

static uint8_t s5_scan_longest_far_run(
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t first,
    uint8_t last
)
{
    uint8_t run_length = 0U;
    uint8_t longest_run = 0U;
    uint8_t i;

    for (i = first; i <= last; i++) {
        if ((uint16_t)near_counts[i] * 5U <= valid_counts[i]) {
            run_length++;
            if (run_length > longest_run) longest_run = run_length;
        } else {
            run_length = 0U;
        }
    }

    return longest_run;
}

s5_profile_status_t s5_profile_prefer_scan_direction(
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_scan_direction_diagnostic_t *diagnostic
)
{
    uint8_t scan_centre;
    uint8_t right_start;
    uint8_t i;

    if (diagnostic == 0) return S5_PROFILE_INVALID;
    diagnostic->left_far_run_length = 0U;
    diagnostic->right_far_run_length = 0U;
    diagnostic->positions_per_side = 0U;
    diagnostic->complete = 0U;
    diagnostic->preferred_direction = S5_DIRECTION_NONE;

    if (near_counts == 0 || valid_counts == 0 ||
        sample_count < 3U || sample_count > S5_MAX_EDGE_SCAN_SAMPLES) {
        return S5_PROFILE_INVALID;
    }

    for (i = 0U; i < sample_count; i++) {
        if (valid_counts[i] < S5_MIN_VALID_SCAN_PINGS ||
            near_counts[i] > valid_counts[i]) {
            return S5_PROFILE_OK;
        }
    }
    diagnostic->complete = 1U;

    scan_centre = (uint8_t)(sample_count / 2U);
    right_start = (uint8_t)(sample_count - scan_centre);
    diagnostic->positions_per_side = scan_centre;
    diagnostic->left_far_run_length =
        s5_scan_longest_far_run(near_counts, valid_counts, right_start,
                                (uint8_t)(sample_count - 1U));
    diagnostic->right_far_run_length =
        s5_scan_longest_far_run(near_counts, valid_counts, 0U,
                                (uint8_t)(scan_centre - 1U));

    if (diagnostic->left_far_run_length >= S5_SCAN_DIRECTION_MIN_FAR_RUN &&
        (uint16_t)diagnostic->left_far_run_length >=
            (uint16_t)diagnostic->right_far_run_length +
                S5_SCAN_DIRECTION_MIN_ADVANTAGE) {
        diagnostic->preferred_direction = S5_DIRECTION_LEFT;
    } else if (diagnostic->right_far_run_length >=
                   S5_SCAN_DIRECTION_MIN_FAR_RUN &&
        (uint16_t)diagnostic->right_far_run_length >=
            (uint16_t)diagnostic->left_far_run_length +
                S5_SCAN_DIRECTION_MIN_ADVANTAGE) {
        diagnostic->preferred_direction = S5_DIRECTION_RIGHT;
    }

    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_prefer_coarse_direction(
    uint16_t left_distance_cm_x10,
    uint16_t right_distance_cm_x10,
    s5_obstacle_direction_t *preferred_direction
)
{
    uint16_t difference;

    if (preferred_direction == 0) return S5_PROFILE_INVALID;
    *preferred_direction = S5_DIRECTION_NONE;
    if (!s5_distance_valid(left_distance_cm_x10) ||
        !s5_distance_valid(right_distance_cm_x10)) {
        return S5_PROFILE_INVALID;
    }

    if (left_distance_cm_x10 >= right_distance_cm_x10) {
        difference = (uint16_t)(left_distance_cm_x10 -
            right_distance_cm_x10);
        if (left_distance_cm_x10 >=
                S5_COARSE_DIRECTION_MIN_FAR_RANGE_CM_X10 &&
            difference >= S5_COARSE_DIRECTION_MIN_ADVANTAGE_CM_X10) {
            *preferred_direction = S5_DIRECTION_LEFT;
        }
    } else {
        difference = (uint16_t)(right_distance_cm_x10 -
            left_distance_cm_x10);
        if (right_distance_cm_x10 >=
                S5_COARSE_DIRECTION_MIN_FAR_RANGE_CM_X10 &&
            difference >= S5_COARSE_DIRECTION_MIN_ADVANTAGE_CM_X10) {
            *preferred_direction = S5_DIRECTION_RIGHT;
        }
    }

    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_select_turn_direction(
    s5_obstacle_direction_t preferred_direction,
    s5_obstacle_direction_t *turn_direction,
    uint8_t *used_default
)
{
    if (turn_direction == 0 || used_default == 0) {
        return S5_PROFILE_INVALID;
    }

    *turn_direction = S5_DIRECTION_NONE;
    *used_default = 0U;
    if (preferred_direction != S5_DIRECTION_NONE &&
        preferred_direction != S5_DIRECTION_LEFT &&
        preferred_direction != S5_DIRECTION_RIGHT) {
        return S5_PROFILE_INVALID;
    }

    *turn_direction = S5_DIRECTION_RIGHT;
    *used_default = (uint8_t)(
        preferred_direction == S5_DIRECTION_NONE);
    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_select_positioning_direction(
    const s5_positioning_plan_t *left_plan,
    const s5_positioning_plan_t *right_plan,
    s5_obstacle_direction_t preferred_direction,
    s5_obstacle_direction_t *selected_direction
)
{
    uint8_t left_valid;
    uint8_t right_valid;

    if (left_plan == 0 || right_plan == 0 || selected_direction == 0 ||
        (preferred_direction != S5_DIRECTION_NONE &&
         preferred_direction != S5_DIRECTION_LEFT &&
         preferred_direction != S5_DIRECTION_RIGHT)) {
        return S5_PROFILE_INVALID;
    }

    *selected_direction = S5_DIRECTION_NONE;
    left_valid = left_plan->valid != 0U;
    right_valid = right_plan->valid != 0U;
    if ((left_valid != 0U &&
         (left_plan->direction != S5_DIRECTION_LEFT ||
          left_plan->lateral_offset_cm_x10 == 0U ||
          left_plan->advance_distance_cm_x10 == 0U ||
          left_plan->turn_angle_deg_x10 == 0U)) ||
        (right_valid != 0U &&
         (right_plan->direction != S5_DIRECTION_RIGHT ||
          right_plan->lateral_offset_cm_x10 == 0U ||
          right_plan->advance_distance_cm_x10 == 0U ||
          right_plan->turn_angle_deg_x10 == 0U))) {
        return S5_PROFILE_INVALID;
    }

    if (left_valid == 0U && right_valid == 0U) return S5_PROFILE_OK;
    if (left_valid == 0U) {
        *selected_direction = S5_DIRECTION_RIGHT;
        return S5_PROFILE_OK;
    }
    if (right_valid == 0U) {
        *selected_direction = S5_DIRECTION_LEFT;
        return S5_PROFILE_OK;
    }

    if (preferred_direction == S5_DIRECTION_LEFT) {
        *selected_direction = S5_DIRECTION_LEFT;
    } else {
        *selected_direction = S5_DIRECTION_RIGHT;
    }
    return S5_PROFILE_OK;
}

static bool s5_scan_position_is_far(
    uint8_t near_count,
    uint8_t valid_count
)
{
    return valid_count >= S5_MIN_VALID_SCAN_PINGS &&
        near_count <= valid_count &&
        (uint16_t)near_count * 5U <= valid_count;
}

static bool s5_scan_position_is_near(
    uint8_t near_count,
    uint8_t valid_count
)
{
    return valid_count >= S5_MIN_VALID_SCAN_PINGS &&
        near_count <= valid_count &&
        (uint16_t)near_count * 5U >= (uint16_t)valid_count * 4U;
}

s5_profile_status_t s5_profile_turn_angle_for_clearance(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_obstacle_direction_t direction,
    uint16_t robot_width_cm_x10,
    uint16_t robot_length_cm_x10,
    uint16_t clearance_margin_cm_x10,
    uint16_t sensor_forward_offset_cm_x10,
    uint16_t max_turn_angle_deg_x10,
    uint16_t *turn_angle_deg_x10,
    s5_clearance_rejection_reason_t *rejection_reason,
    s5_turn_clearance_diagnostic_t *diagnostic
)
{
    uint8_t index;
    int16_t lateral;
    uint32_t nearest_point_distance_sq = UINT32_MAX;
    uint8_t calibrated_near_count = 0U;
    uint8_t calibrated_near_run = 0U;
    uint8_t maximum_calibrated_near_run = 0U;
    uint16_t angle_deg_x10;
    int16_t sin_q1000;
    int16_t cos_q1000;
    uint32_t cross_track_cm_x10;
    uint32_t minimum_cross_track_cm_x10;
    uint32_t required_clearance_cm_x10;
    uint32_t robot_sweep_clearance_cm_x10;
    uint32_t point_distance_sq;
    int32_t signed_cross_track_cm_x10;
    uint16_t forward_cm_x10;
    uint16_t robot_corner_radius_cm_x10;
    uint8_t nearest_point_index = 0U;
    int8_t obstacle_side_sign;

    if (rejection_reason != 0) {
        *rejection_reason = S5_CLEARANCE_REJECTION_INVALID_INPUT;
    }
    if (diagnostic != 0) {
        diagnostic->evaluated_angle_deg_x10 = 0U;
        diagnostic->minimum_cross_track_cm_x10 = 0U;
        diagnostic->required_clearance_cm_x10 = 0U;
        diagnostic->nearest_point_distance_cm_x10 = 0U;
        diagnostic->sweep_radius_cm_x10 = 0U;
        diagnostic->limiting_sample_index = 0U;
        diagnostic->nearest_sample_index = 0U;
        diagnostic->geometry_valid = 0U;
        diagnostic->valid = 0U;
    }
    if (turn_angle_deg_x10 == 0) return S5_PROFILE_INVALID;
    *turn_angle_deg_x10 = 0U;
    if (samples == 0 || near_counts == 0 || valid_counts == 0 ||
        sample_count < 3U || sample_count > S5_MAX_EDGE_SCAN_SAMPLES ||
        (direction != S5_DIRECTION_LEFT &&
         direction != S5_DIRECTION_RIGHT) ||
        robot_width_cm_x10 == 0U || robot_length_cm_x10 == 0U ||
        max_turn_angle_deg_x10 == 0U ||
        max_turn_angle_deg_x10 > 3600U) {
        return S5_PROFILE_INVALID;
    }
    if (rejection_reason != 0) {
        *rejection_reason = S5_CLEARANCE_REJECTION_INCOMPLETE_SCAN;
    }

    robot_corner_radius_cm_x10 = s5_ceil_sqrt_u32(
        ((uint32_t)robot_width_cm_x10 * robot_width_cm_x10 +
         (uint32_t)robot_length_cm_x10 * robot_length_cm_x10 + 3U) / 4U);
    robot_sweep_clearance_cm_x10 =
        robot_corner_radius_cm_x10 + clearance_margin_cm_x10;
    if (diagnostic != 0) {
        diagnostic->sweep_radius_cm_x10 =
            (uint16_t)robot_sweep_clearance_cm_x10;
    }
    for (index = 0U; index < sample_count; index++) {
        if (valid_counts[index] < S5_MIN_VALID_SCAN_PINGS ||
            near_counts[index] > valid_counts[index]) {
            if (rejection_reason != 0) {
                *rejection_reason =
                    S5_CLEARANCE_REJECTION_INCOMPLETE_SCAN;
            }
            return S5_PROFILE_OK;
        }
        if (!s5_scan_position_is_near(
                near_counts[index], valid_counts[index])) {
            calibrated_near_run = 0U;
            continue;
        }
        if (samples[index].valid == 0U ||
            !s5_distance_valid(samples[index].distance_cm_x10)) {
            if (rejection_reason != 0) {
                *rejection_reason =
                    S5_CLEARANCE_REJECTION_INVALID_NEAR_SAMPLE;
            }
            return S5_PROFILE_OK;
        }
        if (samples[index].angle_deg_x10 ==
            S5_SCAN_ANGLE_UNCALIBRATED) {
            calibrated_near_run = 0U;
            uint8_t centre_index = (uint8_t)(sample_count / 2U);
            if ((direction == S5_DIRECTION_RIGHT &&
                 index < centre_index) ||
                (direction == S5_DIRECTION_LEFT &&
                 index > centre_index)) {
                if (rejection_reason != 0) {
                    *rejection_reason =
                        S5_CLEARANCE_REJECTION_UNCALIBRATED_NEAR_ANGLE;
                }
                return S5_PROFILE_OK;
            }
            /* Bound unknown beam angles at the validated 60-degree sweep edge. */
            point_distance_sq =
                (uint32_t)samples[index].distance_cm_x10 *
                    samples[index].distance_cm_x10 +
                (uint32_t)sensor_forward_offset_cm_x10 *
                    sensor_forward_offset_cm_x10 +
                (uint32_t)samples[index].distance_cm_x10 *
                    sensor_forward_offset_cm_x10;
        } else {
            if (!s5_scan_lateral_cm_x10(&samples[index], &lateral)) {
                if (rejection_reason != 0) {
                    *rejection_reason =
                        S5_CLEARANCE_REJECTION_INVALID_NEAR_SAMPLE;
                }
                return S5_PROFILE_OK;
            }
            calibrated_near_count++;
            calibrated_near_run++;
            if (calibrated_near_run > maximum_calibrated_near_run) {
                maximum_calibrated_near_run = calibrated_near_run;
            }
            forward_cm_x10 = (uint16_t)(
                s5_scan_forward_cm_x10(&samples[index]) +
                sensor_forward_offset_cm_x10);
            point_distance_sq =
                (uint32_t)((int32_t)lateral * lateral) +
                (uint32_t)forward_cm_x10 * forward_cm_x10;
        }
        if (point_distance_sq < nearest_point_distance_sq) {
            nearest_point_distance_sq = point_distance_sq;
            nearest_point_index = index;
        }
    }

    if (calibrated_near_count < S5_EDGE_CONSECUTIVE_SAMPLES ||
        maximum_calibrated_near_run < S5_EDGE_CONSECUTIVE_SAMPLES ||
        nearest_point_distance_sq == UINT32_MAX) {
        if (rejection_reason != 0) {
            *rejection_reason =
                S5_CLEARANCE_REJECTION_TOO_FEW_CALIBRATED_NEAR_SAMPLES;
        }
        return S5_PROFILE_OK;
    }
    if (diagnostic != 0) {
        diagnostic->nearest_point_distance_cm_x10 =
            s5_ceil_sqrt_u32(nearest_point_distance_sq);
        diagnostic->nearest_sample_index = nearest_point_index;
        diagnostic->geometry_valid = 1U;
    }
    /* Do not reject solely because the nearest point is inside the current
     * robot-radius envelope. That point may be cleared by the selected turn.
     * The angle-by-angle cross-track test below is the authoritative path
     * clearance check; retain the radius comparison for diagnostics only. */
    obstacle_side_sign = direction == S5_DIRECTION_RIGHT ? 1 : -1;

    for (angle_deg_x10 = 10U;
         angle_deg_x10 <= max_turn_angle_deg_x10;
         angle_deg_x10 = (uint16_t)(angle_deg_x10 + 10U)) {
        s5_sin_cos_for_angle_q1000(
            angle_deg_x10, &sin_q1000, &cos_q1000);
        minimum_cross_track_cm_x10 = UINT32_MAX;
        for (index = 0U; index < sample_count; index++) {
            if (!s5_scan_position_is_near(
                    near_counts[index], valid_counts[index]) ||
                samples[index].angle_deg_x10 ==
                    S5_SCAN_ANGLE_UNCALIBRATED) {
                continue;
            }
            if (!s5_scan_lateral_cm_x10(&samples[index], &lateral)) {
                if (rejection_reason != 0) {
                    *rejection_reason =
                        S5_CLEARANCE_REJECTION_INVALID_NEAR_SAMPLE;
                }
                return S5_PROFILE_OK;
            }
            forward_cm_x10 = (uint16_t)(
                s5_scan_forward_cm_x10(&samples[index]) +
                sensor_forward_offset_cm_x10);
            signed_cross_track_cm_x10 =
                ((int32_t)forward_cm_x10 * sin_q1000 +
                 (int32_t)obstacle_side_sign *
                     lateral * cos_q1000) / 1000;
            if (signed_cross_track_cm_x10 <= 0) {
                minimum_cross_track_cm_x10 = 0U;
                if (diagnostic != 0) {
                    diagnostic->limiting_sample_index = index;
                }
                break;
            }
            cross_track_cm_x10 =
                (uint32_t)signed_cross_track_cm_x10;
            if (cross_track_cm_x10 < minimum_cross_track_cm_x10) {
                minimum_cross_track_cm_x10 = cross_track_cm_x10;
                if (diagnostic != 0) {
                    diagnostic->limiting_sample_index = index;
                }
            }
        }
        required_clearance_cm_x10 =
            (uint32_t)(robot_width_cm_x10 + 1U) / 2U +
            clearance_margin_cm_x10;
        if (diagnostic != 0) {
            diagnostic->evaluated_angle_deg_x10 = angle_deg_x10;
            diagnostic->minimum_cross_track_cm_x10 =
                (uint16_t)minimum_cross_track_cm_x10;
            diagnostic->required_clearance_cm_x10 =
                (uint16_t)required_clearance_cm_x10;
            diagnostic->valid = 1U;
        }
        if (minimum_cross_track_cm_x10 >= required_clearance_cm_x10) {
            *turn_angle_deg_x10 = angle_deg_x10;
            if (rejection_reason != 0) {
                *rejection_reason = S5_CLEARANCE_REJECTION_NONE;
            }
            return S5_PROFILE_OK;
        }
    }

    if (rejection_reason != 0) {
        *rejection_reason = S5_CLEARANCE_REJECTION_NO_TURN_CLEARANCE;
    }
    return S5_PROFILE_OK;
}

s5_profile_status_t s5_profile_plan_positioning(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    s5_obstacle_direction_t direction,
    uint16_t robot_width_cm_x10,
    uint16_t robot_length_cm_x10,
    uint16_t clearance_margin_cm_x10,
    uint16_t sensor_forward_offset_cm_x10,
    uint16_t max_turn_angle_deg_x10,
    uint16_t desired_front_gap_cm_x10,
    uint16_t staging_front_gap_cm_x10,
    s5_positioning_plan_t *plan
)
{
    int16_t lateral;
    int32_t target_lateral;
    uint16_t near_count;
    uint32_t required_lateral_cm_x10;
    uint16_t longitudinal_cm_x10;
    uint16_t cos_q1000;
    uint16_t sin_q1000;
    uint16_t turn_angle_deg_x10;
    uint16_t edge_turn_angle_deg_x10;
    uint32_t advance_cm_x10;
    uint8_t centre_found;
    uint8_t i;
    int16_t min_near_lateral;
    int16_t max_near_lateral;
    s5_clearance_rejection_reason_t clearance_reason;

    if (plan == 0) return S5_PROFILE_INVALID;
    plan->retreat_distance_cm_x10 = 0U;
    plan->advance_distance_cm_x10 = 0U;
    plan->turn_angle_deg_x10 = 0U;
    plan->straighten_angle_deg_x10 = 0U;
    plan->lateral_offset_cm_x10 = 0U;
    plan->direction = S5_DIRECTION_NONE;
    plan->valid = 0U;
    plan->rejection_reason = S5_PLAN_REJECTION_INVALID_INPUT;
    plan->clearance_rejection_reason = S5_CLEARANCE_REJECTION_NONE;

    if (samples == 0 || near_counts == 0 || valid_counts == 0 ||
        sample_count < 3U || sample_count > S5_MAX_EDGE_SCAN_SAMPLES ||
        (direction != S5_DIRECTION_LEFT &&
         direction != S5_DIRECTION_RIGHT) ||
        robot_width_cm_x10 == 0U || robot_length_cm_x10 == 0U ||
        desired_front_gap_cm_x10 == 0U ||
        staging_front_gap_cm_x10 <= desired_front_gap_cm_x10) {
        return S5_PROFILE_INVALID;
    }

    if (s5_profile_turn_angle_for_clearance(
            samples,
            near_counts,
            valid_counts,
            sample_count,
            direction,
            robot_width_cm_x10,
            robot_length_cm_x10,
            clearance_margin_cm_x10,
            sensor_forward_offset_cm_x10,
            max_turn_angle_deg_x10,
            &edge_turn_angle_deg_x10,
            &clearance_reason,
            0) != S5_PROFILE_OK ||
        edge_turn_angle_deg_x10 == 0U) {
        plan->rejection_reason = S5_PLAN_REJECTION_CLEARANCE;
        plan->clearance_rejection_reason = (uint8_t)clearance_reason;
        return S5_PROFILE_OK;
    }
    plan->clearance_rejection_reason = S5_CLEARANCE_REJECTION_NONE;
    plan->rejection_reason = S5_PLAN_REJECTION_INCOMPLETE_SCAN;

    centre_found = 0U;
    near_count = 0U;
    min_near_lateral = INT16_MAX;
    max_near_lateral = INT16_MIN;
    for (i = 0U; i < sample_count; i++) {
        if (valid_counts[i] < S5_MIN_VALID_SCAN_PINGS ||
            near_counts[i] > valid_counts[i]) {
            plan->rejection_reason = S5_PLAN_REJECTION_INCOMPLETE_SCAN;
            return S5_PROFILE_OK;
        }
        if (samples[i].valid == 0U ||
            !s5_distance_valid(samples[i].distance_cm_x10)) {
            plan->rejection_reason =
                S5_PLAN_REJECTION_INVALID_SCAN_SAMPLE;
            return S5_PROFILE_OK;
        }
        if (samples[i].angle_deg_x10 != S5_SCAN_ANGLE_UNCALIBRATED &&
            samples[i].angle_deg_x10 >=
                -S5_POSITIONING_FORWARD_ANGLE_TOLERANCE_DEG_X10 &&
            samples[i].angle_deg_x10 <=
                S5_POSITIONING_FORWARD_ANGLE_TOLERANCE_DEG_X10) {
            centre_found = 1U;
        }
        if ((uint16_t)near_counts[i] * 5U <
            (uint16_t)valid_counts[i] * 4U) {
            continue;
        }

        if (samples[i].angle_deg_x10 == S5_SCAN_ANGLE_UNCALIBRATED) {
            plan->rejection_reason =
                S5_PLAN_REJECTION_UNCALIBRATED_NEAR_ANGLE;
            return S5_PROFILE_OK;
        }
        if ((int32_t)samples[i].angle_deg_x10 <
                -S5_POSITIONING_MAX_NEAR_ANGLE_DEG_X10 ||
            (int32_t)samples[i].angle_deg_x10 >
                S5_POSITIONING_MAX_NEAR_ANGLE_DEG_X10) {
            continue;
        }
        if (!s5_scan_lateral_cm_x10(&samples[i], &lateral)) {
            continue;
        }
        near_count++;
        if (lateral < min_near_lateral) min_near_lateral = lateral;
        if (lateral > max_near_lateral) max_near_lateral = lateral;
    }
    if (centre_found == 0U || near_count < S5_EDGE_CONSECUTIVE_SAMPLES) {
        plan->rejection_reason = centre_found == 0U
            ? S5_PLAN_REJECTION_CENTRE_SAMPLE_MISSING
            : S5_PLAN_REJECTION_TOO_FEW_NEAR_SAMPLES;
        return S5_PROFILE_OK;
    }

    required_lateral_cm_x10 =
        ((uint32_t)robot_width_cm_x10 + 1U) / 2U +
        clearance_margin_cm_x10;
    if (required_lateral_cm_x10 > S5_POSITIONING_MAX_LATERAL_CM_X10) {
        plan->rejection_reason =
            S5_PLAN_REJECTION_LATERAL_OFFSET_EXCEEDED;
        return S5_PROFILE_OK;
    }
    /*
     * Use the measured near-return edge rather than an assumed object width.
     * Positive lateral is physical left; negative lateral is physical right.
     */
    target_lateral = direction == S5_DIRECTION_LEFT
        ? (int32_t)max_near_lateral +
            (int32_t)required_lateral_cm_x10
        : (int32_t)min_near_lateral -
            (int32_t)required_lateral_cm_x10;
    if ((direction == S5_DIRECTION_LEFT && target_lateral <= 0) ||
        (direction == S5_DIRECTION_RIGHT && target_lateral >= 0)) {
        plan->rejection_reason =
            S5_PLAN_REJECTION_TARGET_DIRECTION_INVALID;
        return S5_PROFILE_OK;
    }
    if (target_lateral < 0) target_lateral = -target_lateral;
    if ((uint32_t)target_lateral > S5_POSITIONING_MAX_LATERAL_CM_X10) {
        plan->rejection_reason =
            S5_PLAN_REJECTION_LATERAL_OFFSET_EXCEEDED;
        return S5_PROFILE_OK;
    }

    longitudinal_cm_x10 = (uint16_t)(
        staging_front_gap_cm_x10 - desired_front_gap_cm_x10);
    turn_angle_deg_x10 = edge_turn_angle_deg_x10;
    if (turn_angle_deg_x10 > S5_POSITIONING_MAX_TURN_ANGLE_DEG_X10) {
        plan->rejection_reason = S5_PLAN_REJECTION_TURN_ANGLE_EXCEEDED;
        return S5_PROFILE_OK;
    }
    i = (uint8_t)((turn_angle_deg_x10 + 49U) / 50U);
    if (i == 0U || i > 13U) {
        plan->rejection_reason = S5_PLAN_REJECTION_TURN_ANGLE_EXCEEDED;
        return S5_PROFILE_OK;
    }
    cos_q1000 = s5_cos_deg_q1000[i].q1000;
    sin_q1000 = s5_sin_deg_q1000[i].q1000;
    advance_cm_x10 = (
        (uint32_t)target_lateral * 1000U + sin_q1000 - 1U) /
        sin_q1000;
    if (advance_cm_x10 * cos_q1000 <
        (uint32_t)longitudinal_cm_x10 * 1000U) {
        advance_cm_x10 = (
            (uint32_t)longitudinal_cm_x10 * 1000U +
            cos_q1000 - 1U) / cos_q1000;
    }
    if (advance_cm_x10 > S5_POSITIONING_MAX_ADVANCE_CM_X10) {
        plan->rejection_reason =
            S5_PLAN_REJECTION_ADVANCE_DISTANCE_EXCEEDED;
        return S5_PROFILE_OK;
    }

    plan->retreat_distance_cm_x10 = 0U;
    plan->advance_distance_cm_x10 = (uint16_t)advance_cm_x10;
    plan->turn_angle_deg_x10 = turn_angle_deg_x10;
    plan->straighten_angle_deg_x10 = turn_angle_deg_x10;
    plan->lateral_offset_cm_x10 = (uint16_t)target_lateral;
    plan->direction = direction;
    plan->valid = 1U;
    plan->rejection_reason = S5_PLAN_REJECTION_NONE;
    return S5_PROFILE_OK;
}

/*
 * Obstacle width from the dense sweep (up to 255 samples, unlike
 * s5_profile_geometry_from_scan, which takes 17 fully valid samples).
 *
 * The obstacle is the run of consecutive NEAR positions (>= 80% of pings
 * near) around the nearest NEAR sample. Its width is the lateral span of
 * that run. An edge counts as seen only when the position just beyond the
 * run is positively FAR; a run that reaches the end of the sweep, or ends
 * at an unclear position, may continue, so the width is then a minimum.
 *
 * edges: bit 0 = edge seen at the low-index (first) end of the run,
 * bit 1 = edge seen at the high-index end. The caller maps index order
 * to the physical side (dense sweep: low index = low pulse = RIGHT).
 * Returns S5_PROFILE_OK with *width_cm_x10 = 0 when nothing is near.
 */
s5_profile_status_t s5_profile_width_from_sweep(
    const s5_scan_sample_t *samples,
    const uint8_t *near_counts,
    const uint8_t *valid_counts,
    uint8_t sample_count,
    uint16_t *width_cm_x10,
    uint8_t *edges
)
{
    uint8_t nearest = sample_count;
    uint8_t first;
    uint8_t last;
    uint8_t i;
    int16_t lateral;
    int16_t min_lateral;
    int16_t max_lateral;

    if (samples == 0 || near_counts == 0 || valid_counts == 0 ||
        width_cm_x10 == 0 || edges == 0 || sample_count == 0U) {
        return S5_PROFILE_INVALID;
    }
    *width_cm_x10 = 0U;
    *edges = 0U;

    for (i = 0U; i < sample_count; i++) {
        if (samples[i].valid != 0U &&
            s5_scan_position_is_near(near_counts[i], valid_counts[i]) &&
            (nearest == sample_count ||
             samples[i].distance_cm_x10 < samples[nearest].distance_cm_x10)) {
            nearest = i;
        }
    }
    if (nearest == sample_count) return S5_PROFILE_OK;

    first = nearest;
    while (first > 0U && samples[first - 1U].valid != 0U &&
           s5_scan_position_is_near(near_counts[first - 1U],
                                    valid_counts[first - 1U])) {
        first--;
    }
    last = nearest;
    while ((uint8_t)(last + 1U) < sample_count &&
           samples[last + 1U].valid != 0U &&
           s5_scan_position_is_near(near_counts[last + 1U],
                                    valid_counts[last + 1U])) {
        last++;
    }

    if (first > 0U &&
        s5_scan_position_is_far(near_counts[first - 1U],
                                valid_counts[first - 1U])) {
        *edges |= 1U;
    }
    if ((uint8_t)(last + 1U) < sample_count &&
        s5_scan_position_is_far(near_counts[last + 1U],
                                valid_counts[last + 1U])) {
        *edges |= 2U;
    }

    if (!s5_scan_lateral_cm_x10(&samples[first], &lateral)) {
        return S5_PROFILE_INVALID;
    }
    min_lateral = lateral;
    max_lateral = lateral;
    for (i = first; i <= last; i++) {
        if (!s5_scan_lateral_cm_x10(&samples[i], &lateral)) {
            return S5_PROFILE_INVALID;
        }
        if (lateral < min_lateral) min_lateral = lateral;
        if (lateral > max_lateral) max_lateral = lateral;
    }
    *width_cm_x10 = (uint16_t)(max_lateral - min_lateral);
    return S5_PROFILE_OK;
}
