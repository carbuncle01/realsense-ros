#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <mutex>

namespace realsense2_camera
{
    // At the SDK callback boundary. A negative metadata value means unavailable.
    // In particular, do not substitute an SDK-generated sequence for a device counter.
    class NativeStreamStats
    {
    public:
        using Clock = std::chrono::steady_clock;
        enum class GpuMapping { unchecked, unmapped, mapped };

        struct Snapshot
        {
            uint64_t frames = 0;
            uint64_t counter_frames = 0;
            uint64_t timestamp_frames = 0;
            uint64_t counter_gaps = 0;
            uint64_t missing_counter_slots = 0;
            uint64_t counter_repeats = 0;
            uint64_t counter_regressions = 0;
            uint64_t timestamp_regressions = 0;
            uint64_t timestamp_gaps = 0;
            uint64_t gpu_pointer_checks = 0;
            uint64_t gpu_mapped_frames = 0;
            double max_device_interval_ms = 0;
            double callback_age_ms = 0;
        };

        explicit NativeStreamStats(int fps, Clock::time_point start = Clock::now())
            : _gap_threshold_us(1.5e6 / fps), _last_arrival(start)
        {}

        void observe(int64_t counter, int64_t timestamp_us, Clock::time_point arrival = Clock::now(),
                     GpuMapping gpu_mapping = GpuMapping::unchecked)
        {
            std::lock_guard<std::mutex> lock(_mutex);
            ++_data.frames;
            if (gpu_mapping != GpuMapping::unchecked)
                ++_data.gpu_pointer_checks;
            if (gpu_mapping == GpuMapping::mapped)
                ++_data.gpu_mapped_frames;
            _last_arrival = std::max(_last_arrival, arrival);

            if (counter >= 0)
            {
                ++_data.counter_frames;
                if (_last_counter >= 0)
                {
                    const auto step = counter - _last_counter;
                    if (step > 1)
                    {
                        ++_data.counter_gaps;
                        _data.missing_counter_slots += step - 1;
                    }
                    else if (step == 0)
                        ++_data.counter_repeats;
                    else if (step < 0)
                        ++_data.counter_regressions;
                }
            }

            if (timestamp_us >= 0)
            {
                ++_data.timestamp_frames;
                if (_last_timestamp_us >= 0)
                {
                    const auto delta = timestamp_us - _last_timestamp_us;
                    if (delta < 0)
                        ++_data.timestamp_regressions;
                    else
                    {
                        if (delta >= _gap_threshold_us)
                            ++_data.timestamp_gaps;
                        _data.max_device_interval_ms = std::max(_data.max_device_interval_ms, delta / 1000.0);
                    }
                }
            }

            // Break continuity for missing metadata and rebase at wrap/reset.
            _last_counter = counter;
            _last_timestamp_us = timestamp_us;
        }

        Snapshot snapshot(Clock::time_point now = Clock::now()) const
        {
            std::lock_guard<std::mutex> lock(_mutex);
            auto result = _data;
            result.callback_age_ms = std::max(0.0,
                std::chrono::duration<double, std::milli>(now - _last_arrival).count());
            return result;
        }

    private:
        const double _gap_threshold_us;
        mutable std::mutex _mutex;
        Clock::time_point _last_arrival;
        Snapshot _data;
        int64_t _last_counter = -1;
        int64_t _last_timestamp_us = -1;
    };
}
