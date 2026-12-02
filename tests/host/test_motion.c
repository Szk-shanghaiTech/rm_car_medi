#include "chassis_motion.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned checks;
#define CHECK(c) do { ++checks; if (!(c)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); exit(EXIT_FAILURE); } } while (0)
static void near(float actual, float expected, float tolerance) {
  CHECK(isfinite(actual));
  CHECK(fabsf(actual - expected) <= tolerance);
}
static void step(float *x, float *y, float tx, float ty) {
  chassis_motion_step(x, y, tx, ty, 1.5f, 2.0f, .002f);
}
static void test_angles(void) {
  /* Full circle includes axial, diagonal, and oblique commands. */
  for (unsigned angle = 0; angle < 360U; angle += 5U) {
    const float radians = (float)angle * .017453292519943295f;
    const float tx = 2.0f * cosf(radians), ty = 2.0f * sinf(radians);
    float x = 0.0f, y = 0.0f;
    step(&x, &y, tx, ty);
    near(hypotf(x, y), .003f, 1e-6f);
    near(x, .003f * cosf(radians), 1e-6f);
    near(y, .003f * sinf(radians), 1e-6f);
    for (unsigned tick = 0; tick < 800U; ++tick) {
      const float px = x, py = y;
      const float before = hypotf(tx - x, ty - y);
      step(&x, &y, tx, ty);
      CHECK(hypotf(x - px, y - py) <= .003002f);
      CHECK(hypotf(tx - x, ty - y) <= before + 1e-6f);
      CHECK(hypotf(x, y) <= 2.000002f);
    }
    near(x, tx, 1e-6f); near(y, ty, 1e-6f);
  }
}
static void test_stop_and_reverse(void) {
  for (unsigned angle = 0; angle < 360U; angle += 15U) {
    const float r = (float)angle * .017453292519943295f;
    float x = .6f * cosf(r), y = .6f * sinf(r);
    step(&x, &y, 0.0f, 0.0f);
    near(hypotf(x, y), .596f, 1e-6f);
    for (unsigned i = 0; i < 160U; ++i) step(&x, &y, 0.0f, 0.0f);
    near(x, 0.0f, 0.0f); near(y, 0.0f, 0.0f);
    x = .010f * cosf(r); y = .010f * sinf(r);
    const float tx = -x, ty = -y;
    unsigned saw_zero = 0U, saw_reverse = 0U;
    for (unsigned i = 0; i < 15U; ++i) {
      const float px = x, py = y;
      step(&x, &y, tx, ty);
      CHECK(hypotf(x - px, y - py) <= .004001f);
      if (x == 0.0f && y == 0.0f) saw_zero = 1U;
      if (x * tx + y * ty > 0.0f) { CHECK(saw_zero); saw_reverse = 1U; }
    }
    CHECK(saw_zero && saw_reverse);
    near(x, tx, 1e-7f); near(y, ty, 1e-7f);
  }
  /* Same-direction reduction uses decel and stops exactly at its target. */
  float x = .21f, y = .28f;
  step(&x, &y, .12f, .16f);
  near(hypotf(x, y), .346f, 1e-6f);
  for (unsigned i = 0; i < 100U; ++i) step(&x, &y, .12f, .16f);
  near(x, .12f, 0.0f); near(y, .16f, 0.0f);
  /* An oblique >90-degree turn also reaches zero before its new direction. */
  x = .001f; y = 0.0f;
  step(&x, &y, -1.0f, 1.0f);
  near(x, 0.0f, 0.0f); near(y, 0.0f, 0.0f);
  step(&x, &y, -1.0f, 1.0f);
  near(hypotf(x, y), .003f, 1e-6f);
  /* A turn under 90 degrees remains a bounded vector increment. */
  x = .4f; y = 0.0f;
  step(&x, &y, .4f, .4f);
  near(hypotf(x - .4f, y), .003f, 1e-6f);
  /* Tiny targets snap exactly, never overshoot. */
  x = 0.0f; y = 0.0f;
  step(&x, &y, .0001f, -.0002f);
  near(x, .0001f, 0.0f); near(y, -.0002f, 0.0f);
}
static void test_large_finite_target(void) {
  float x = 0.0f, y = 0.0f;
  step(&x, &y, 1e20f, 0.0f);
  near(x, .003f, 1e-7f); near(y, 0.0f, 0.0f);
}
static void test_invalid_dt(void) {
  const float invalid[] = {0.0f, -.002f, NAN, INFINITY, -INFINITY};
  for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
    float x = .3f, y = -.4f;
    chassis_motion_step(&x, &y, 1.0f, 1.0f, 1.5f, 2.0f, invalid[i]);
    near(x, .3f, 0.0f); near(y, -.4f, 0.0f);
  }
}
static void test_current(void) {
  near(chassis_current_step(0.0f, 10.0f, 20.0f, .002f), .04f, 1e-7f);
  near(chassis_current_step(0.0f, -10.0f, 20.0f, .002f), -.04f, 1e-7f);
  near(chassis_current_step(.02f, -10.0f, 20.0f, .002f), -.02f, 1e-7f);
  near(chassis_current_step(-.02f, 10.0f, 20.0f, .002f), .02f, 1e-7f);
  near(chassis_current_step(2.0f, 2.01f, 20.0f, .002f), 2.01f, 0.0f);
  for (int sign = -1; sign <= 1; sign += 2) {
    float current = (float)sign * 1000.0f;
    for (unsigned i = 0; i < 1000U; ++i) {
      const float next = chassis_current_step(current, -(float)sign * 1000.0f, 20.0f, .002f);
      CHECK(fabsf(next - current) <= .04004f);
      CHECK((next - current) * (float)sign < 0.0f);
      current = next;
    }
  }
}
static void test_brake(void) {
  const float speeds[] = {-10000.0f, -625.0f, -100.0f, -1.0f, 0.0f, 1.0f, 100.0f, 625.0f, 10000.0f};
  for (unsigned i = 0; i < sizeof speeds / sizeof speeds[0]; ++i) {
    const float v = speeds[i];
    const float b = chassis_residual_brake(v, .004f, 2.5f);
    CHECK(b * v <= 0.0f); CHECK(fabsf(b) <= 2.5f);
    near(b, -copysignf(fminf(.004f * fabsf(v), 2.5f), v), 1e-6f);
  }
  CHECK(fabsf(chassis_residual_brake(1.0f, .004f, 2.5f)) < fabsf(chassis_residual_brake(10.0f, .004f, 2.5f)));
  near(chassis_residual_brake(0.0f, .004f, 2.5f), 0.0f, 0.0f);
}
int main(void) {
  test_angles(); test_stop_and_reverse(); test_invalid_dt(); test_current(); test_brake();
  test_large_finite_target();
  printf("header motion: %u checks passed\n", checks);
  return EXIT_SUCCESS;
}
