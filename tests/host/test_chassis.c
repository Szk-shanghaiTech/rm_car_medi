/* Link against real chassis.c and pid.c, not copied controller logic. */
/* Embedded pid_t collides with the host POSIX process-id typedef. Rename
 * only its spelling in this translation unit; the real header/layout/API
 * and separately compiled production PID implementation stay unchanged. */
#define pid_t chassis_host_pid_t
#include "chassis.h"
#undef pid_t
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(c) do { ++checks; if (!(c)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); exit(EXIT_FAILURE); } } while (0)
static uint32_t now_ms = 1000U;
static float measured[12], sent[12];
static unsigned char valid[12];
motor_dji_feedback_t motor_dji_feedback[CAN_COUNT][12];
uint32_t os_getTime(void) { return now_ms; }
_Noreturn void debug_panic(const char *message) {
  fprintf(stderr, "unexpected panic: %s\n", message); abort();
}
void motor_dji_init(void) {}
void motor_dji_create(motor_dji_t *motor, const motor_dji_config_t *config) { motor->config = *config; }
static unsigned index_of(const motor_dji_t *motor) {
  CHECK(motor->config.deviceId >= 1U && motor->config.deviceId <= 12U);
  return (unsigned)motor->config.deviceId - 1U;
}
int motor_dji_getVelocity_deg_s(const motor_dji_t *motor, float *velocity) {
  const unsigned i = index_of(motor);
  if (!valid[i]) return 0;
  *velocity = measured[i]; return 1;
}
void motor_dji_setCurrent(motor_dji_t *motor, float current) {
  CHECK(isfinite(current)); /* Catch every hardware write, not just final state. */
  sent[index_of(motor)] = current;
}
static void near(float value, float expected, float tolerance) {
  CHECK(isfinite(value)); CHECK(fabsf(value - expected) <= tolerance);
}
static void fresh(chassis_t *c) {
  memset(c, 0, sizeof *c); memset(sent, 0, sizeof sent); memset(measured, 0, sizeof measured);
  memset(valid, 1, sizeof valid);
  for (unsigned b = 0; b < CAN_COUNT; ++b)
    for (unsigned i = 0; i < 12U; ++i) motor_dji_feedback[b][i].receivedAtMs = now_ms;
  chassis_init(c);
  chassis_update(c, 0.0f, 0.0f, 0.0f, .002f);
  CHECK(chassis_isReady(c)); chassis_start(c);
}
static void all_zero(const chassis_t *c) {
  near(c->vx, 0.0f, 0.0f); near(c->vy, 0.0f, 0.0f); near(c->wz, 0.0f, 0.0f);
  CHECK(c->brakeMask == 0U);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    near(sent[index_of(&c->motor[i])], 0.0f, 0.0f); near(c->currentA[i], 0.0f, 0.0f);
    near(c->pid[i].integral, 0.0f, 0.0f); CHECK(!c->pid[i].hasPrevious);
    near(c->ffAccel[i], 0.0f, 0.0f); near(c->ffPrevTarget[i], 0.0f, 0.0f);
  }
}
static void drive(chassis_t *c, unsigned ticks) {
  for (unsigned tick = 0; tick < ticks; ++tick) {
    float previous[CHASSIS_WHEEL_COUNT]; memcpy(previous, c->currentA, sizeof previous);
    chassis_update(c, 1.0f, .7f, .3f, .002f);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      /* A wheel whose solved target and feedback are stationary may
       * immediately withdraw current rather than retaining a slew tail. */
      if (!(c->currentA[i] == 0.0f && fabsf(c->targetDegS[i]) < 1.0f &&
            fabsf(c->velocityDegS[i]) < 40.0f))
        CHECK(fabsf(c->currentA[i] - previous[i]) <= .040002f);
      near(sent[index_of(&c->motor[i])], c->currentA[i], 0.0f);
    }
  }
}
static void test_dummy_feedback_startup(void) {
  chassis_t c; fresh(&c);
  drive(&c, 1U);
  near(hypotf(c.vx, c.vy), .003f, 1e-6f);
  unsigned nonzero = 0U;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    CHECK(fabsf(c.currentA[i]) <= .040001f);
    if (fabsf(c.currentA[i]) > 0.0f) ++nonzero;
  }
  CHECK(nonzero > 0U);
  drive(&c, 250U);
}
static void test_brake_steps(void) {
  chassis_t c; fresh(&c);
  for (unsigned i = 0; i < 12U; ++i) measured[i] = 1000.0f;
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) near(c.currentA[i], -.04f, 1e-6f);
  for (unsigned tick = 0; tick < 100U; ++tick) {
    float previous[CHASSIS_WHEEL_COUNT]; memcpy(previous, c.currentA, sizeof previous);
    chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      CHECK(fabsf(c.currentA[i] - previous[i]) <= .040002f);
      CHECK(c.currentA[i] >= -2.500001f); CHECK(c.currentA[i] <= 0.0f);
    }
  }
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) near(c.currentA[i], -2.5f, 1e-6f);
  for (unsigned i = 0; i < 12U; ++i) measured[i] = -1000.0f;
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    near(c.currentA[i], .04f, 1e-6f);
    CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
  }
  for (unsigned tick = 0; tick < 100U; ++tick) chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) near(c.currentA[i], 2.5f, 1e-6f);
  for (unsigned i = 0; i < 12U; ++i) measured[i] = 1000.0f;
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    near(c.currentA[i], -.04f, 1e-6f);
    CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
  }
  memset(measured, 0, sizeof measured);
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f); all_zero(&c);
}
static void test_drive_to_brake(void) {
  for (int direction = -1; direction <= 1; direction += 2) {
    chassis_t c; fresh(&c);
    /* A small nonzero target is a real driving state yet decelerates to zero
     * in one tick, exposing any retained positive-power drive current. */
    for (unsigned tick = 0; tick < 50U; ++tick)
      chassis_update(&c, (float)direction * .003f, 0.0f, 0.0f, .002f);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      CHECK(fabsf(c.currentA[i]) > .04f);
      measured[index_of(&c.motor[i])] = copysignf(1000.0f, c.currentA[i]);
    }
    chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
    CHECK(c.brakeMask == 15U);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      near(c.currentA[i], -copysignf(.04f, c.velocityDegS[i]), 1e-6f);
      CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
      near(c.ffCurrentA[i], 0.0f, 0.0f);
    }
  }
}
static void test_brake_hard_bounds(void) {
  for (int direction = -1; direction <= 1; direction += 2) {
    chassis_t c; fresh(&c);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      /* Seed a plausible prior drive current opposing the new feedback.
       * Residual-brake limits must still be hard limits, not slew targets. */
      c.currentA[i] = -(float)direction * 6.0f;
      measured[index_of(&c.motor[i])] = (float)direction * 1000.0f;
    }
    chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      near(c.currentA[i], -(float)direction * 2.5f, 1e-6f);
      CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
      measured[index_of(&c.motor[i])] = (float)direction * 50.0f;
    }
    chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f);
    CHECK(c.brakeMask == 15U);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      near(c.currentA[i], -(float)direction * .2f, 1e-6f);
      CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
    }
  }
}
static void test_safety(void) {
  chassis_t c;
  fresh(&c); drive(&c, 30U); chassis_stop(&c); all_zero(&c);
  CHECK(!c.enabled);
  chassis_update(&c, 1.0f, 1.0f, 1.0f, .002f); all_zero(&c);
  for (unsigned missing = 0; missing < CHASSIS_WHEEL_COUNT; ++missing) {
    fresh(&c); drive(&c, 30U); valid[index_of(&c.motor[missing])] = 0U;
    chassis_update(&c, 1.0f, .7f, .3f, .002f); all_zero(&c); CHECK(!c.feedbackValid);
    valid[index_of(&c.motor[missing])] = 1U; drive(&c, 1U);
  }
  const float bad[] = {NAN, INFINITY, -INFINITY};
  for (unsigned b = 0; b < sizeof bad / sizeof bad[0]; ++b) {
    for (unsigned input = 0; input < 4U; ++input) {
      float args[4] = {1.0f, .7f, .3f, .002f}; args[input] = bad[b];
      fresh(&c); drive(&c, 30U); chassis_update(&c, args[0], args[1], args[2], args[3]);
      all_zero(&c); drive(&c, 1U);
    }
  }
  for (unsigned i = 0; i < 2U; ++i) {
    fresh(&c); drive(&c, 30U); chassis_update(&c, 1.0f, .7f, .3f, i == 0U ? 0.0f : -.002f); all_zero(&c);
  }
  for (unsigned wheel = 0; wheel < CHASSIS_WHEEL_COUNT; ++wheel) {
    fresh(&c); drive(&c, 30U); measured[index_of(&c.motor[wheel])] = NAN;
    chassis_update(&c, 1.0f, .7f, .3f, .002f); all_zero(&c);
  }
}
static void test_integral_limits(void) {
  chassis_t c; fresh(&c);
  /* Establish constant targets, then isolate the wheel's I contribution.
   * Mutating gains is explicitly supported by the real PID API. */
  c.vx = .5f;
  chassis_update(&c, .5f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float sign = copysignf(1.0f, c.targetDegS[i]);
    c.pid[i].config.kp = 0.0f; c.pid[i].config.ki = 1.0f;
    pid_reset(&c.pid[i], sign * .5f);
    c.ffAccel[i] = 0.0f; c.currentA[i] = 0.0f;
    measured[index_of(&c.motor[i])] = c.targetDegS[i] - sign * 10.0f;
  }
  chassis_update(&c, .5f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float sign = copysignf(1.0f, c.targetDegS[i]);
    near(c.currentA[i], sign * .04f, 1e-6f);
    near(c.pid[i].integral, sign * .5f, 1e-6f); /* deepening slew saturation frozen */
    measured[index_of(&c.motor[i])] = c.targetDegS[i] + sign * 10.0f;
  }
  chassis_update(&c, .5f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float sign = copysignf(1.0f, c.targetDegS[i]);
    near(c.currentA[i], sign * .08f, 1e-6f);
    near(c.pid[i].integral, sign * .48f, 2e-6f); /* unwind despite slew saturation */
    c.pid[i].config.kp = .09f;
    pid_reset(&c.pid[i], sign * 1.0f);
    c.currentA[i] = sign * 10.0f;
    measured[index_of(&c.motor[i])] = c.targetDegS[i] - sign * 98.0f;
  }
  chassis_update(&c, .5f, 0.0f, 0.0f, .002f);
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    const float sign = copysignf(1.0f, c.targetDegS[i]);
    near(c.currentA[i], sign * 10.0f, 1e-6f);
    near(c.pid[i].integral, sign * 1.0f, 1e-6f); /* final FF+PID amplitude saturation */
  }
}
static void test_target_bounds_and_restart(void) {
  chassis_t c; fresh(&c);
  const float tx = .012f, ty = .016f;
  for (unsigned tick = 0; tick < 20U; ++tick) {
    const float before = hypotf(tx - c.vx, ty - c.vy);
    chassis_update(&c, tx, ty, 0.0f, .002f);
    CHECK(hypotf(c.vx, c.vy) <= .020001f);
    CHECK(hypotf(tx - c.vx, ty - c.vy) <= before + 1e-7f);
  }
  near(c.vx, tx, 0.0f); near(c.vy, ty, 0.0f);
  unsigned saw_zero = 0U;
  for (unsigned tick = 0; tick < 20U; ++tick) {
    chassis_update(&c, -tx, -ty, 0.0f, .002f);
    if (c.vx == 0.0f && c.vy == 0.0f) saw_zero = 1U;
    if (c.vx < 0.0f || c.vy < 0.0f) CHECK(saw_zero);
  }
  CHECK(saw_zero); near(c.vx, -tx, 0.0f); near(c.vy, -ty, 0.0f);
  /* Real inverse solve globally caps wheel targets, preserving proportions. */
  c.vx = 100.0f; c.vy = 25.0f; c.wz = 10.0f;
  chassis_update(&c, 100.0f, 25.0f, 10.0f, .002f);
  float peak = 0.0f;
  for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
    CHECK(fabsf(c.targetDegS[i]) <= 4000.001f);
    peak = fmaxf(peak, fabsf(c.targetDegS[i]));
  }
  near(peak, 4000.0f, .001f);
  fresh(&c);
  for (unsigned i = 0; i < 12U; ++i) measured[i] = 1000.0f;
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f); CHECK(c.brakeMask == 15U);
  chassis_stop(&c); all_zero(&c);
  chassis_start(&c); all_zero(&c);
  /* 60 deg/s is below enter and above exit: stale brakeMask would rebrake. */
  for (unsigned i = 0; i < 12U; ++i) measured[i] = 60.0f;
  chassis_update(&c, 0.0f, 0.0f, 0.0f, .002f); all_zero(&c);
  drive(&c, 1U); CHECK(c.brakeMask == 0U);
}
static void test_finite_overflow_and_drive_braking(void) {
  chassis_t c; fresh(&c); drive(&c, 20U);
  chassis_update(&c, 0.0f, 0.0f, FLT_MAX, FLT_MAX);
  all_zero(&c);
  /* Finite inputs can overflow PID/FF intermediates: no NaN may reach a
   * motor even transiently, and the safety path must clear every wheel. */
  fresh(&c); c.vx = .5f;
  chassis_update(&c, .5f, 0.0f, 0.0f, FLT_MIN);
  all_zero(&c);
  for (int direction = -1; direction <= 1; direction += 2) {
    fresh(&c);
    /* Pure rotation gives all wheels the same signed nonzero drive target.
     * The retained old current would do positive work on reversed feedback. */
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      c.currentA[i] = -(float)direction * 2.5f;
      measured[index_of(&c.motor[i])] = -(float)direction * 1000.0f;
    }
    chassis_update(&c, 0.0f, 0.0f, (float)direction, .002f);
    for (unsigned i = 0; i < CHASSIS_WHEEL_COUNT; ++i) {
      CHECK(c.targetDegS[i] * (float)direction > 1.0f);
      near(c.currentA[i], (float)direction * .04f, 1e-6f);
      CHECK(c.currentA[i] * c.velocityDegS[i] <= 0.0f);
    }
  }
}
int main(void) {
  test_finite_overflow_and_drive_braking();
  test_dummy_feedback_startup(); test_brake_steps(); test_drive_to_brake(); test_safety();
  test_integral_limits(); test_target_bounds_and_restart(); test_brake_hard_bounds();
  printf("real chassis + PID integration: %u checks passed\n", checks);
  return EXIT_SUCCESS;
}
