#define ROBOT_EIGHT_CELL_PROFILE 1
#include "firmware_fixture.h"
#include <cstdio>
#include <cstdlib>
// Closed-loop sensitivity test: ideal sonar rays, circular wall, rectangular
// chassis, and an illustrative motor response. The physical course is
// irregular.
static void followCircle(float pace, float radius) {
  setup();
  serviceOdometry();
  tape(7);
  configureCoursePace(pace, false);
  if (pace == 601)
    configureFullLinePower(false);
  assert(startTournament(true));
  auto &p = odometry.pose;
  p = {};
  p.y = -(radius + 65 + 140);
  const auto car = hardware::CAR;
  float vl = 0, vr = 0, minGap = 1000, maxGap = 0, arc = 0,
        lastAngle = atan2f(p.y, p.x);
  auto ray = [&](float x, float y, float angle) {
    const float dot = x * cosf(angle) + y * sinf(angle);
    const float d = dot * dot - x * x - y * y + radius * radius;
    return d >= 0 && -dot - sqrtf(d) > 0 ? -dot - sqrtf(d) : 4000.f;
  };
  for (int k = 0; k < 14000 && arc < 5.42f; ++k) {
    nowMs += 5;
    const float cs = cosf(p.heading), sn = sinf(p.heading);
    if (k % 28 == 0) {
      const float d = ray(p.x + cs * car.sideSonarX - sn * car.sideSonarY,
                          p.y + sn * car.sideSonarX + cs * car.sideSonarY,
                          p.heading + maze::PI_F / 2);
      acceptReading(1, lroundf(d / 10), lroundf(d * 5.8f));
    }
    if (k % 28 == 14) {
      const float d =
          ray(p.x + cs * car.frontSonar, p.y + sn * car.frontSonar, p.heading);
      acceptReading(0, lroundf(d / 10), lroundf(d * 5.8f));
    }
    serviceNavigation();
    serviceMotor();
    auto wheel = [](float v, int pwm) {
      float goal = abs(pwm) < 45 ? 0.f : copysignf((abs(pwm) - 25) * 5.f, pwm);
      return v + wall::limit(goal - v, -7.f, 7.f);
    };
    vl = wheel(vl, motorLeft);
    vr = wheel(vr, motorRight);
    const float ds = (vl + vr) * .0025f, dh = (vr - vl) * .005f / car.track;
    p.left += vl * .005f;
    p.right += vr * .005f;
    p.path += fabsf(ds);
    p.x += ds * cosf(p.heading + dh * .5f);
    p.y += ds * sinf(p.heading + dh * .5f);
    p.heading += dh;
    float angle = atan2f(p.y, p.x);
    arc += maze::wrap(angle - lastAngle);
    lastAngle = angle;
    const float x = -p.x * cosf(p.heading) - p.y * sinf(p.heading),
                y = p.x * sinf(p.heading) - p.y * cosf(p.heading);
    const float gap =
        hypotf(x - wall::limit(x, -car.rear, car.front),
               y - wall::limit(y, -car.halfWidth, car.halfWidth)) -
        radius;
    minGap = fminf(minGap, gap);
    maxGap = fmaxf(maxGap, gap);
  }
  printf("maximum gap %.0f mm; ", maxGap);
  assert(arc >= 5.41f && minGap > 0 && maxGap < 300);
  printf(
      "pace %.0f radius %.0f traversed %.1f deg minimum chassis gap %.0f mm\n",
      pace, radius, arc * 180 / maze::PI_F, minGap);
}

int main() {
  for (float radius : {45.f, 90.f, 200.f})
    for (float pace : {142.f, 300.f, 450.f, 600.f, 601.f})
      followCircle(pace, radius);
}
