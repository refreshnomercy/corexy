/* 两电机共用一个梯形时间进度；输出绝对脉冲目标与反馈修正后的整数RPM。 */
#ifndef LINE_PLAN_H
#define LINE_PLAN_H
#include "main.h"
#define LINE_PLAN_ACC_MMPS2 100.0f
#define LINE_PLAN_LOOKAHEAD_MS 80u
#define LINE_PLAN_UPDATE_MS 20u
#define LINE_PLAN_PATH_TOL_MM 1.0f
#define LINE_PLAN_FEEDBACK_SKEW_MS 20u
typedef struct {
  float start[2], delta[2], length, feed, ramp, coast, total;
  int32_t target[2];
} LinePlan_t;
void LinePlan_Init(LinePlan_t *plan, const int32_t start_enc[2],
                   const int32_t target_pulse[2], float feed);
void LinePlan_Sample(const LinePlan_t *plan, uint32_t elapsed_ms,
                     const int32_t actual_enc[2], int32_t target[2], uint16_t rpm[2]);
float LinePlan_PathError(const LinePlan_t *plan, const int32_t actual_enc[2]);
uint32_t LinePlan_DurationMs(const LinePlan_t *plan);

/* One complete pen stroke. All vertices are validated before execution; no
 * host round trip or stop/arrival handshake at internal vertices. */
#define PATH_PLAN_MAX 128u
#define PATH_PLAN_JUNCTION_MM 0.12f
#define PATH_PLAN_AHEAD_S 0.025f
typedef struct {
  float point[PATH_PLAN_MAX+1u][2]; /* motor mm */
  float length[PATH_PLAN_MAX], speed[PATH_PLAN_MAX+1u];
  float limit[PATH_PLAN_MAX];
  uint8_t corner[PATH_PLAN_MAX+1u];
  float time[PATH_PLAN_MAX+1u];
  float feed, acceleration, distance;
  uint16_t count;
} PathPlan_t;
uint8_t PathPlan_Init(PathPlan_t *p, const int32_t start_enc[2],
                      const uint16_t xy100[][2], uint16_t count,
                      float feed, float acceleration);
void PathPlan_Sample(const PathPlan_t *p, uint32_t elapsed_ms,
                     const int32_t actual_enc[2], int32_t target[2], uint16_t rpm[2]);
float PathPlan_Error(const PathPlan_t *p, uint32_t elapsed_ms,
                     const int32_t actual_enc[2]);
uint32_t PathPlan_DurationMs(const PathPlan_t *p);
#endif
