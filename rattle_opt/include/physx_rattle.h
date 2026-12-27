/* SPDX-License-Identifier: Apache-2.0 */
#ifndef PHYSX_RATTLE_H
#define PHYSX_RATTLE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void physx_rattle_sah_half_area_base(
    const float *min_x, size_t min_x_len,
    const float *min_y, size_t min_y_len,
    const float *min_z, size_t min_z_len,
    const float *max_x, size_t max_x_len,
    const float *max_y, size_t max_y_len,
    const float *max_z, size_t max_z_len,
    float *out, size_t out_len);

void physx_rattle_sah_cost_eval_base(
    const float *p_below, size_t p_below_len,
    const float *p_above, size_t p_above_len,
    const float *n_left, size_t n_left_len,
    const float *n_right, size_t n_right_len,
    float *out, size_t out_len);

void physx_rattle_sah_split_costs_fixed_base(
    const float *cum_lower, size_t cum_lower_len,
    const float *cum_upper, size_t cum_upper_len,
    size_t nb,
    float *out, size_t out_len);

void physx_rattle_sah_half_area_opt(
    const float *min_x, size_t min_x_len,
    const float *min_y, size_t min_y_len,
    const float *min_z, size_t min_z_len,
    const float *max_x, size_t max_x_len,
    const float *max_y, size_t max_y_len,
    const float *max_z, size_t max_z_len,
    float *out, size_t out_len);

void physx_rattle_sah_cost_eval_opt(
    const float *p_below, size_t p_below_len,
    const float *p_above, size_t p_above_len,
    const float *n_left, size_t n_left_len,
    const float *n_right, size_t n_right_len,
    float *out, size_t out_len);

#ifdef __cplusplus
}
#endif

#endif /* PHYSX_RATTLE_H */
