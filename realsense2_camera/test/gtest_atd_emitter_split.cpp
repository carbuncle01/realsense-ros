#include "atd_emitter_split.hpp"
#include <gtest/gtest.h>
#include <memory>
#include <vector>

using Split = realsense2_camera::EmitterSplit<std::unique_ptr<int>>;
using realsense2_camera::EmitterEvidence;

TEST(EmitterSplitTest, RoutesOnlyConfirmedTransitionsAndResynchronizesAfterLoss)
{
    Split split;
    std::vector<int> sent;
    const auto push = [&](int id, Split::Stream stream, int mode) {
        split.push(stream, id, mode, std::make_unique<int>(id * 10 + stream),
                   EmitterEvidence{1, uint64_t(stream + 1)}, [&](std::unique_ptr<int> value) {
            EXPECT_TRUE(split.snapshot().last == *value / 10);
            sent.push_back(*value);
        });
    };
    const auto group = [&](int id, int mode) {
        push(id, Split::Depth, mode);
        push(id, Split::Right, mode);
        push(id, Split::Left, mode);
    };
    for (int id = 0; id <= 90; ++id) group(id, id % 2);
    auto s = split.snapshot();
    EXPECT_TRUE(s.stereo == 45 && s.depth == 45 && s.checks == 90 && !s.repeats);
    EXPECT_TRUE(s.history == "10101010101010101010101010101010");
    EXPECT_TRUE(s.ir[0].sum == 46 && s.valid[1].sum == 45 * 3);
    ASSERT_EQ(sent.size(), 135u);
    for (int i = 0; i < 45; ++i)
    {
        EXPECT_TRUE(sent[3*i] == (2*i+1)*10 + Split::Depth);
        EXPECT_TRUE(sent[3*i+1] == (2*i+2)*10 + Split::Left);
        EXPECT_TRUE(sent[3*i+2] == (2*i+2)*10 + Split::Right);
    }
    sent.clear();
    group(91, 0); // Repeated phase.
    push(92, Split::Depth, 1);
    group(93, 0); // Same phase with missing frame. Not a repeat.
    push(92, Split::Left, 1);
    push(94, Split::Depth, 1);
    push(94, Split::Left, 0);
    push(94, Split::Right, 1);
    push(-1, Split::Left, 1);
    group(95, 2); // Auto isn't a phase.
    push(96, Split::Left, 1);
    group(96, 1); // Left already supplied; complete on Right.
    EXPECT_TRUE(sent.empty());
    s = split.snapshot();
    EXPECT_TRUE(s.repeats == 1 && s.gaps == 1 && s.incomplete == 1);
    EXPECT_TRUE(s.mismatch == 1 && s.unknown == 4 && s.late == 2);
    EXPECT_TRUE(s.missing_id == 1 && s.unknown_mode[0] == 1 && s.unknown_mode[1] == 1 && s.unknown_mode[2] == 1);
    EXPECT_TRUE(s.history.substr(26) == "0-0X?1");
    group(97, 0);
    group(98, 1);
    group(99, 0);
    EXPECT_TRUE((sent == std::vector<int>{970, 971, 982, 990, 991}));
    push(100, Split::Right, 1);
    push(100, Split::Right, 1);
    push(100, Split::Left, 1);
    push(100, Split::Depth, 1);
    EXPECT_TRUE(sent.size() == 5 && split.snapshot().history.back() == '?');
}

TEST(EmitterSplitTest, SamplesInfraredAndDepthWithPaddedStrides)
{
    uint8_t image[5*29]{};
    image[4*29 + 4] = 3;
    image[4*29 + 5] = 42;
    image[4*29 + 8] = 1;
    const auto ir = EmitterEvidence::measure(image, 12, 5, 29, false);
    const auto depth = EmitterEvidence::measure(image, 12, 5, 29, true);
    EXPECT_TRUE(ir.samples == 1 && ir.sum == 39 && depth.samples == 1 && depth.sum == 1);
    EXPECT_TRUE(!EmitterEvidence::measure(image, 12, 5, 23, true).samples);
}
