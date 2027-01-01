// Tests for the encoder click counter: pio test -e native
#include <unity.h>

#include "encoder.h"

void setUp() {}
void tearDown() {}

// The contacts in the order that turning up moves through them.
constexpr bool UP_PIN[] = {false, true, true, false};
constexpr bool DOWN_PIN[] = {false, false, true, true};

struct Knob {
  EncoderCounter counter;
  int at;

  explicit Knob(int start = 0) : at(start) { counter.begin(UP_PIN[at], DOWN_PIN[at]); }
  void go(int to) {
    at = to & 3;
    counter.contacts(UP_PIN[at], DOWN_PIN[at]);
  }
  void turn(int clicks, int bounces = 0) {
    const int way = clicks > 0 ? 1 : -1;
    for (int i = 0; i < clicks * way * 4; i++) {
      go(at + way);
      for (int b = 0; b < bounces; b++) {
        go(at - way);
        go(at + way);
      }
    }
  }
};

void test_counts_clicks_each_way() {
  Knob k;
  k.turn(1);
  TEST_ASSERT_EQUAL(1, k.counter.take());
  TEST_ASSERT_EQUAL(0, k.counter.take());
  k.turn(-1);
  TEST_ASSERT_EQUAL(-1, k.counter.take());
  k.turn(25);  // all of them, even if the main loop was busy
  TEST_ASSERT_EQUAL(25, k.counter.take());
  k.turn(5);
  k.turn(-2);
  TEST_ASSERT_EQUAL(3, k.counter.take());
}

void test_bounce_does_not_add_clicks() {
  Knob k;
  k.turn(10, 7);
  TEST_ASSERT_EQUAL(10, k.counter.take());
  k.turn(-10, 7);
  TEST_ASSERT_EQUAL(-10, k.counter.take());
}

void test_noise_or_a_half_turn_back_is_not_a_click() {
  Knob k;
  for (int i = 0; i < 50; i++) {  // one contact flickering
    k.go(1);
    k.go(0);
    k.go(3);
    k.go(0);
  }
  k.go(1);
  k.go(2);
  k.go(1);
  k.go(0);
  k.go(0);  // an interrupt with nothing changed
  TEST_ASSERT_EQUAL(0, k.counter.take());
}

void test_works_if_it_rests_with_both_contacts_closed() {
  Knob k(2);
  for (int i = 1; i <= 5; i++) {
    k.turn(1);
    TEST_ASSERT_EQUAL(1, k.counter.take());
  }
  // Including the first one after changing direction.
  for (int i = 1; i <= 5; i++) {
    k.turn(-1);
    TEST_ASSERT_EQUAL(-1, k.counter.take());
  }
}

void test_a_missed_change_does_not_lose_the_click_or_the_next_one() {
  Knob k;
  k.go(1);
  k.go(3);  // 2 was missed
  k.go(0);
  TEST_ASSERT_EQUAL(1, k.counter.take());
  k.turn(-3);
  TEST_ASSERT_EQUAL(-3, k.counter.take());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_counts_clicks_each_way);
  RUN_TEST(test_bounce_does_not_add_clicks);
  RUN_TEST(test_noise_or_a_half_turn_back_is_not_a_click);
  RUN_TEST(test_works_if_it_rests_with_both_contacts_closed);
  RUN_TEST(test_a_missed_change_does_not_lose_the_click_or_the_next_one);
  return UNITY_END();
}
