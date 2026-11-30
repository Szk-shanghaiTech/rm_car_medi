#ifndef HOST_STUB_MOTOR_DJI_H
#define HOST_STUB_MOTOR_DJI_H
#include <stdint.h>
/* Deliberately minimal: only the chassis-facing hardware contract. */
enum { CAN_1 = 0, CAN_COUNT = 2 };
enum { MOTOR_DJI_M3508 = 0 };
#define MOTOR_DJI_FEEDBACK_TIMEOUT_MS 100U
typedef struct {
  int bus;
  uint8_t deviceId;
  int model;
  int direction;
  float reductionRatio;
  float zeroPosition;
} motor_dji_config_t;
typedef struct { motor_dji_config_t config; } motor_dji_t;
typedef struct { uint32_t receivedAtMs; } motor_dji_feedback_t;
extern motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];
void motor_dji_init(void);
void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config);
int motor_dji_getVelocity_deg_s(const motor_dji_t *motor, float *velocity);
void motor_dji_setCurrent(motor_dji_t *motor, float current);
#endif
