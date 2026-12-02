/**
 * @file chassis_motion.h
 * @brief Sensor-free command shaping, NOT a wheel-slip/traction-force observer.
 * Header-only so Keil and CMake use the same implementation without project edits.
 */
#ifndef RMCB_APP_CHASSIS_MOTION_H_
#define RMCB_APP_CHASSIS_MOTION_H_

#include <math.h>

/** Limit the Euclidean velocity increment, including diagonal commands.
 * A target more than 90 degrees away is reached via zero: decelerate first,
 * then accelerate in the new direction. No leftover deceleration budget is
 * applied to acceleration on the zero-crossing tick.
 */
static inline void chassis_motion_step(float *vx, float *vy, float targetX, float targetY,
                                       float accel, float decel, float dt) {
  if (!(dt > 0.0f) || !isfinite(dt))
    return;
  if (*vx * targetX + *vy * targetY < 0.0f) {
    targetX = 0.0f;
    targetY = 0.0f;
  }
  const float dx = targetX - *vx;
  const float dy = targetY - *vy;
  const float distance = hypotf(dx, dy);
  const float rate = (*vx * dx + *vy * dy < 0.0f) ? decel : accel;
  const float step = rate * dt;
  if (distance <= step) {
    *vx = targetX;
    *vy = targetY;
  } else if (distance > 0.0f) {
    const float scale = step / distance;
    *vx += dx * scale;
    *vy += dy * scale;
  }
}

/** Empirical current slew limit, not a mu*N torque/current limit.
 * Safety shutdowns must bypass this function and command zero immediately.
 */
static inline float chassis_current_step(float previous, float requested, float slewAps, float dt) {
  const float step = slewAps * dt;
  if (requested > previous + step)
    return previous + step;
  if (requested < previous - step)
    return previous - step;
  return requested;
}

/** Residual-speed brake: always oppose measured rotation, taper near zero.
 * Internal friction already helps deceleration; do not add its magnitude to
 * the reverse motor current. No integral or constant-current brake kick.
 */
static inline float chassis_residual_brake(float speedDegS, float kp, float limitA) {
  const float current = -kp * speedDegS;
  if (current > limitA)
    return limitA;
  if (current < -limitA)
    return -limitA;
  return current;
}

#endif /* RMCB_APP_CHASSIS_MOTION_H_ */
