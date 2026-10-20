// Host-side tests for heat.h. Build and run with tests/run.sh.
#include "../components/loctek_desk/heat.h"

#include <cmath>
#include <cstdio>

using esphome::loctek_desk::MotorHeat;

static int failures = 0;
#define CHECK(cond)                                                \
  do {                                                             \
    if (!(cond)) {                                                 \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);  \
      failures++;                                                  \
    }                                                              \
  } while (0)

static bool near(float a, float b, float tol = 0.05f) { return std::fabs(a - b) <= tol; }

static void run(MotorHeat &h, uint32_t &now, float seconds, bool running) {
  for (int i = 0; i < seconds * 10; i++) {
    now += 100;
    h.update(now, running);
  }
}

int main() {
  MotorHeat h;
  h.configure(110, 2.0f / 18.0f);
  uint32_t now = 1000;
  h.update(now, false);

  // Two minutes of running at once fills the budget.
  run(h, now, 100, true);
  CHECK(near(h.level(), 100, 0.2f));
  CHECK(h.allows(10));
  CHECK(!h.allows(11));
  run(h, now, 15, true);
  CHECK(h.exceeded());

  // 18 minutes of rest per 2 minutes of running brings it back.
  float before = h.level();
  run(h, now, 90, false);
  CHECK(near(h.level(), before - 10, 0.2f));
  CHECK(near(h.wait_for(0), (h.level() - 110) > 0 ? (h.level() - 110) * 9 : 0, 0.5f));

  // A loop stall is ignored, not counted as running or cooling.
  float level = h.level();
  now += 60000;
  h.update(now, true);
  CHECK(near(h.level(), level));

  // Restoring applies the cooling for the time the ESP was off.
  MotorHeat r;
  r.configure(110, 2.0f / 18.0f);
  r.restore(90, 18 * 60);
  CHECK(near(r.level(), 0));
  r.restore(90, 90);
  CHECK(near(r.level(), 80));
  CHECK(near(r.wait_for(40), 10 * 9, 0.5f));

  if (failures == 0) {
    std::printf("all heat tests passed\n");
    return 0;
  }
  std::printf("%d heat failure(s)\n", failures);
  return 1;
}
