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
#define S5_MIN_VALID_SCAN_PINGS         (3U)

typedef struct
{
    uint16_t q1000 : 10;
} s5_trig_value_t;

static const s5_trig_value_t s5_sin_deg_q1000[13] = {
    {0U}, {87U}, {174U}, {259U}, {342U}, {423U}, {500U},
    {574U}, {643U}, {707U}, {766U}, {819U}, {866U}
};

static const s5_trig_value_t s5_cos_deg_q1000[13] = {
    {1000U}, {996U}, {985U}, {966U}, {940U}, {906U}, {866U},
    {819U}, {766U}, {707U}, {643U}, {574U}, {500U}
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
        s5_scan_longest_far_run(near_counts, valid_counts, 0U,
                                (uint8_t)(scan_centre - 1U));
    diagnostic->right_far_run_length =
        s5_scan_longest_far_run(near_counts, valid_counts, right_start,
                                (uint8_t)(sample_count - 1U));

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
