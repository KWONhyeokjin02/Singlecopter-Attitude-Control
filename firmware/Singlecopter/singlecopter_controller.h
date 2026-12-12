#ifndef SINGLECOPTER_CONTROLLER_H
#define SINGLECOPTER_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#define SINGLECOPTER_STEP_SECONDS 0.005

/* 입력 — 목표·측정 각도(°), 각속도(°/s) */
typedef struct {
    double roll_reference_deg;
    double roll_deg;
    double roll_rate_dps;
    double pitch_reference_deg;
    double pitch_deg;
    double pitch_rate_dps;
    double yaw_rate_reference_dps;
    double yaw_rate_dps;
} SinglecopterInput;

/* 조종기 목표 범위와 전체/자동 보정 출력의 비율 */ 
typedef struct {
    double roll_full_stick_deg;
    double pitch_full_stick_deg;
    double yaw_full_stick_dps;
    double total_to_automatic;
} SinglecopterLimits;

/* 상태 — 롤·피치 적분 보정량 */
typedef struct {
    double roll_integral;
    double pitch_integral;
} SinglecopterState;

/* 출력 — 정규화된 베인 명령 [-1, +1] */
typedef struct {
    double front;
    double right;
    double rear;
    double left;
} SinglecopterOutput;

/* 상태 초기화 및 5 ms 제어 계산 */
void singlecopter_reset(SinglecopterState *state);
SinglecopterOutput singlecopter_step(SinglecopterState *state,
                                   const SinglecopterInput *input,
                                   const SinglecopterLimits *limits);

#ifdef __cplusplus
}
#endif

#endif
