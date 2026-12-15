/*
 * L0 tests for hal/can_recovery (platform-bus bus-off backoff, D-139): first wait, doubling of
 * back-to-back episodes up to the 2 s cap, reset to the first step after a quiet run, repeated
 * bus-off calls inside one episode, tick wrap, saturating episode count.
 */
#include "hal/can_recovery.h"

#include <stdint.h>
#include <unity.h>

void setUp(void) {}
void tearDown(void) {}

static can_recovery_t r;

static void restart_when_due(uint32_t off_at)
{
    TEST_ASSERT_FALSE(can_recovery_due(&r, off_at + r.wait_ms - 1u));
    TEST_ASSERT_TRUE(can_recovery_due(&r, off_at + r.wait_ms));
    can_recovery_restarted(&r, off_at + r.wait_ms);
}

static void test_reset_state(void)
{
    can_recovery_reset(&r);
    TEST_ASSERT_FALSE(r.off);
    TEST_ASSERT_FALSE(can_recovery_due(&r, 0u));
    TEST_ASSERT_FALSE(can_recovery_due(&r, 123456u));
    TEST_ASSERT_EQUAL_UINT32(0u, r.episodes);
}

static void test_first_episode_waits_first_step(void)
{
    can_recovery_reset(&r);
    can_recovery_on_bus_off(&r, 1000u);
    TEST_ASSERT_TRUE(r.off);
    TEST_ASSERT_EQUAL_UINT32(CAN_RECOVERY_FIRST_MS, r.wait_ms);
    TEST_ASSERT_EQUAL_UINT32(1u, r.episodes);
    restart_when_due(1000u);
    TEST_ASSERT_FALSE(r.off);
    TEST_ASSERT_FALSE(can_recovery_due(&r, 1000u + 10u * CAN_RECOVERY_CAP_MS));
}

static void test_repeated_call_in_episode_changes_nothing(void)
{
    can_recovery_reset(&r);
    can_recovery_on_bus_off(&r, 50u);
    can_recovery_on_bus_off(&r, 90u);
    TEST_ASSERT_EQUAL_UINT32(50u, r.since_ms);
    TEST_ASSERT_EQUAL_UINT32(1u, r.episodes);
    TEST_ASSERT_EQUAL_UINT32(CAN_RECOVERY_FIRST_MS, r.wait_ms);
}

static void test_back_to_back_doubles_up_to_cap(void)
{
    const uint32_t expected[] = {100u, 200u, 400u, 800u, 1600u, 2000u, 2000u};
    uint32_t t = 0u;
    uint32_t i;

    can_recovery_reset(&r);
    for (i = 0u; i < (sizeof expected / sizeof expected[0]); i++) {
        can_recovery_on_bus_off(&r, t + 1u); /* bus-off again 1 ms after each restart */
        TEST_ASSERT_EQUAL_UINT32(expected[i], r.wait_ms);
        t = t + 1u + r.wait_ms;
        restart_when_due(t - r.wait_ms);
    }
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(CAN_RECOVERY_CAP_MS, r.wait_ms);
}

static void test_quiet_run_resets_to_first_step(void)
{
    can_recovery_reset(&r);
    can_recovery_on_bus_off(&r, 0u);
    restart_when_due(0u);                       /* restart at 100 */
    can_recovery_on_bus_off(&r, 101u);          /* back-to-back: 200 */
    TEST_ASSERT_EQUAL_UINT32(200u, r.wait_ms);
    restart_when_due(101u);                     /* restart at 301 */
    can_recovery_on_bus_off(&r, 301u + CAN_RECOVERY_CAP_MS - 1u); /* still inside the run */
    TEST_ASSERT_EQUAL_UINT32(400u, r.wait_ms);
    restart_when_due(301u + CAN_RECOVERY_CAP_MS - 1u);
    can_recovery_on_bus_off(&r, r.since_ms + CAN_RECOVERY_CAP_MS); /* quiet for the cap */
    TEST_ASSERT_EQUAL_UINT32(CAN_RECOVERY_FIRST_MS, r.wait_ms);
}

static void test_tick_wrap(void)
{
    const uint32_t near_wrap = UINT32_MAX - 30u;

    can_recovery_reset(&r);
    can_recovery_on_bus_off(&r, near_wrap);
    TEST_ASSERT_FALSE(can_recovery_due(&r, near_wrap + 50u)); /* wrapped, 50 ms elapsed */
    TEST_ASSERT_TRUE(can_recovery_due(&r, near_wrap + CAN_RECOVERY_FIRST_MS));
    can_recovery_restarted(&r, near_wrap + CAN_RECOVERY_FIRST_MS);
    can_recovery_on_bus_off(&r, near_wrap + CAN_RECOVERY_FIRST_MS + 5u);
    TEST_ASSERT_EQUAL_UINT32(2u * CAN_RECOVERY_FIRST_MS, r.wait_ms);
}

static void test_failed_restart_doubles(void)
{
    /* the port calls on_bus_off in the same tick as restarted when the restart failed */
    can_recovery_reset(&r);
    can_recovery_on_bus_off(&r, 10u);
    restart_when_due(10u);
    can_recovery_on_bus_off(&r, r.since_ms);
    TEST_ASSERT_EQUAL_UINT32(2u * CAN_RECOVERY_FIRST_MS, r.wait_ms);
    TEST_ASSERT_EQUAL_UINT32(2u, r.episodes);
}

static void test_episode_count_saturates(void)
{
    can_recovery_reset(&r);
    r.episodes = UINT32_MAX;
    can_recovery_on_bus_off(&r, 0u);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, r.episodes);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_reset_state);
    RUN_TEST(test_first_episode_waits_first_step);
    RUN_TEST(test_repeated_call_in_episode_changes_nothing);
    RUN_TEST(test_back_to_back_doubles_up_to_cap);
    RUN_TEST(test_quiet_run_resets_to_first_step);
    RUN_TEST(test_tick_wrap);
    RUN_TEST(test_failed_restart_doubles);
    RUN_TEST(test_episode_count_saturates);
    return UNITY_END();
}
