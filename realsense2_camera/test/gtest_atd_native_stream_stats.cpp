#include "atd_native_stream_stats.h"
#include <gtest/gtest.h>

using realsense2_camera::NativeStreamStats;
using namespace std::chrono_literals;

TEST(NativeStreamStatsTest, CountsForwardCounterGapsAndRebasesAfterWrap)
{
    const NativeStreamStats::Clock::time_point start{};
    NativeStreamStats stats(100, start);
    stats.observe(4294967292, 10000, start);
    stats.observe(4294967295, 40000, start + 30ms);
    stats.observe(0, 50000, start + 40ms);
    stats.observe(0, 60000, start + 50ms);
    stats.observe(1, 70000, start + 60ms);

    const auto result = stats.snapshot(start + 80ms);
    EXPECT_EQ(result.frames, 5u);
    EXPECT_EQ(result.counter_frames, 5u);
    EXPECT_EQ(result.counter_gaps, 1u);
    EXPECT_EQ(result.missing_counter_slots, 2u);
    EXPECT_EQ(result.counter_regressions, 1u);
    EXPECT_EQ(result.counter_repeats, 1u);
    EXPECT_EQ(result.timestamp_gaps, 1u);
    EXPECT_DOUBLE_EQ(result.max_device_interval_ms, 30.0);
    EXPECT_DOUBLE_EQ(result.callback_age_ms, 20.0);
}

TEST(NativeStreamStatsTest, CountsMotionTimestampGapsWithoutADeviceCounter)
{
    NativeStreamStats stats(400);
    stats.observe(-1, 10000);
    stats.observe(-1, 12400);
    stats.observe(-1, 17600);
    stats.observe(-1, 1300);
    stats.observe(-1, 3800);

    const auto result = stats.snapshot();
    EXPECT_EQ(result.frames, 5u);
    EXPECT_EQ(result.counter_frames, 0u);
    EXPECT_EQ(result.missing_counter_slots, 0u);
    EXPECT_EQ(result.timestamp_frames, 5u);
    EXPECT_EQ(result.timestamp_gaps, 1u);
    EXPECT_EQ(result.timestamp_regressions, 1u);
}

TEST(NativeStreamStatsTest, BreaksContinuityAcrossMissingMetadata)
{
    const NativeStreamStats::Clock::time_point start{};
    NativeStreamStats stats(30, start);
    EXPECT_DOUBLE_EQ(stats.snapshot(start + 1s).callback_age_ms, 1000.0);

    stats.observe(10, 100000, start + 1s);
    stats.observe(-1, -1, start + 2s);
    stats.observe(30, 750000, start + 3s);

    const auto result = stats.snapshot(start + 3s);
    EXPECT_EQ(result.frames, 3u);
    EXPECT_EQ(result.counter_frames, 2u);
    EXPECT_EQ(result.timestamp_frames, 2u);
    EXPECT_EQ(result.counter_gaps, 0u);
    EXPECT_EQ(result.timestamp_gaps, 0u);
    EXPECT_DOUBLE_EQ(result.callback_age_ms, 0.0);
}

TEST(NativeStreamStatsTest, CountsOnlyFramesExaminedForGpuMapping)
{
    const NativeStreamStats::Clock::time_point start{};
    NativeStreamStats stats(30, start);
    stats.observe(-1, -1, start);
    stats.observe(-1, -1, start, NativeStreamStats::GpuMapping::unmapped);
    stats.observe(-1, -1, start, NativeStreamStats::GpuMapping::mapped);

    const auto result = stats.snapshot(start);
    EXPECT_EQ(result.frames, 3u);
    EXPECT_EQ(result.gpu_pointer_checks, 2u);
    EXPECT_EQ(result.gpu_mapped_frames, 1u);
}
