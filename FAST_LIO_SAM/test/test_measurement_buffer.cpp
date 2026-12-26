#include <gtest/gtest.h>

#include <optional>
#include <vector>

#include "fast_lio_sam/core/runtime/measurement_buffer.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

// Two points, the last one duration_ms [ms] after the scan start
ScanCloud::Ptr Scan(const float duration_ms) {
    ScanCloud::Ptr scan(new ScanCloud());
    scan->resize(2);
    scan->front().curvature = 0.0f;
    scan->back().curvature = duration_ms;
    return scan;
}

ImuSample Imu(const double time) {
    ImuSample sample;
    sample.time = time;
    return sample;
}

// Samples at first, first + step, ...; times are multiples of 1/1024 s and therefore exact
void AddImu(MeasurementBuffer &buffer, const double first, const double step, const int num) {
    for (int i = 0; i < num; i++) {
        EXPECT_TRUE(buffer.AddImu(Imu(first + i * step)));
    }
}

TEST(MeasurementBuffer, ScanWaitsForTheImuSampleAtItsEnd) {
    MeasurementBuffer buffer;
    EXPECT_FALSE(buffer.TakeGroup());
    const ScanCloud::Ptr scan = Scan(125.0f);
    EXPECT_TRUE(buffer.AddScan(10.0, scan));        // until 10.125 s
    EXPECT_FALSE(buffer.TakeGroup());
    AddImu(buffer, 10.0, 0.0625, 2);                // 10.0, 10.0625
    EXPECT_FALSE(buffer.TakeGroup());
    EXPECT_TRUE(buffer.AddImu(Imu(10.125)));
    const std::optional<MeasureGroup> group = buffer.TakeGroup();
    ASSERT_TRUE(group);
    EXPECT_EQ(group->lidar, scan);
    EXPECT_EQ(group->lidar_beg_time, 10.0);
    EXPECT_EQ(group->lidar_end_time, 10.125);
    ASSERT_EQ(group->imu.size(), 3u);               // the sample at the scan end belongs to it
    EXPECT_EQ(group->imu.back().time, 10.125);
    EXPECT_FALSE(buffer.TakeGroup());
}

TEST(MeasurementBuffer, LaterSamplesStayForTheNextScan) {
    MeasurementBuffer buffer;
    AddImu(buffer, 10.03125, 0.0625, 6);            // 10.03125 ... 10.34375, before the scans
    buffer.AddScan(10.0, Scan(125.0f));
    buffer.AddScan(10.125, Scan(125.0f));
    const std::optional<MeasureGroup> first = buffer.TakeGroup();
    const std::optional<MeasureGroup> second = buffer.TakeGroup();
    ASSERT_TRUE(first && second);
    ASSERT_EQ(first->imu.size(), 2u);
    EXPECT_EQ(first->imu.back().time, 10.09375);
    ASSERT_EQ(second->imu.size(), 2u);
    EXPECT_EQ(second->imu.front().time, 10.15625);
    EXPECT_FALSE(buffer.TakeGroup());
}

TEST(MeasurementBuffer, MeanDurationReplacesAMissingOne) {
    MeasurementBuffer buffer;
    AddImu(buffer, 10.0, 1.0, 11);
    const auto end_after = [&buffer](const double time, const ScanCloud::Ptr &scan) {
        buffer.AddScan(time, scan);
        const std::optional<MeasureGroup> group = buffer.TakeGroup();
        return group ? group->lidar_end_time - time : -1.0;
    };
    EXPECT_EQ(end_after(11.0, ScanCloud::Ptr(new ScanCloud())), 0.0);   // no mean yet
    EXPECT_EQ(end_after(12.0, Scan(125.0f)), 0.125);
    EXPECT_EQ(end_after(13.0, Scan(250.0f)), 0.25);
    EXPECT_EQ(end_after(14.0, Scan(0.0f)), 0.1875);                     // mean of the two
    EXPECT_EQ(end_after(15.0, ScanCloud::Ptr(new ScanCloud())), 0.1875);
    EXPECT_EQ(end_after(16.0, Scan(93.75f)), 0.09375);                  // half the mean is enough
}

// The duration of a waiting scan counts once, however often the buffer is asked
TEST(MeasurementBuffer, WaitingScanCountsOnceInTheMean) {
    MeasurementBuffer buffer;
    AddImu(buffer, 10.0, 1.0, 2);
    buffer.AddScan(10.0, Scan(125.0f));
    ASSERT_TRUE(buffer.TakeGroup());
    buffer.AddScan(11.0, Scan(250.0f));
    EXPECT_TRUE(buffer.AddImu(Imu(11.125)));
    for (int i = 0; i < 5; i++) {
        EXPECT_FALSE(buffer.TakeGroup());
    }
    AddImu(buffer, 11.5, 0.5, 4);
    ASSERT_TRUE(buffer.TakeGroup());
    buffer.AddScan(12.0, Scan(0.0f));
    EXPECT_EQ(buffer.TakeGroup()->lidar_end_time, 12.1875);
}

// The new scan keeps its own time and end, whether or not a waiting one was looked at before
TEST(MeasurementBuffer, ScanTimeGoingBackDropsWaitingScans) {
    for (const bool looked_at : {false, true}) {
        SCOPED_TRACE(looked_at);
        MeasurementBuffer buffer;
        AddImu(buffer, 20.0, 0.0625, 2);
        buffer.AddScan(20.0, Scan(250.0f));
        buffer.AddScan(20.25, Scan(250.0f));
        if (looked_at) {
            EXPECT_FALSE(buffer.TakeGroup());       // 250 ms are in the mean duration now
        }
        const ScanCloud::Ptr scan = Scan(62.5f);    // less than half of it
        EXPECT_FALSE(buffer.AddScan(5.0, scan));
        EXPECT_FALSE(buffer.AddImu(Imu(5.0)));
        AddImu(buffer, 5.0625, 0.0625, 4);          // 5.0625 ... 5.25
        const std::optional<MeasureGroup> group = buffer.TakeGroup();
        ASSERT_TRUE(group);
        EXPECT_EQ(group->lidar, scan);
        EXPECT_EQ(group->lidar_beg_time, 5.0);
        EXPECT_EQ(group->lidar_end_time, 5.0625);
        EXPECT_EQ(group->imu.size(), 2u);
        EXPECT_FALSE(buffer.TakeGroup());
        EXPECT_TRUE(buffer.AddScan(5.0625, Scan(62.5f)));
    }
}

TEST(MeasurementBuffer, ImuTimeGoingBackDropsWaitingSamples) {
    MeasurementBuffer buffer;
    AddImu(buffer, 10.0, 0.0625, 2);
    EXPECT_FALSE(buffer.AddImu(Imu(9.0)));
    AddImu(buffer, 9.0, 0.0625, 3);                 // an equal time is in order
    buffer.AddScan(9.0, Scan(125.0f));
    const std::optional<MeasureGroup> group = buffer.TakeGroup();
    ASSERT_TRUE(group);
    ASSERT_EQ(group->imu.size(), 4u);
    EXPECT_EQ(group->imu.front().time, 9.0);
}

TEST(MeasurementBuffer, GnssPositionsLeaveInTheOrderTheyCame) {
    MeasurementBuffer buffer;
    EXPECT_TRUE(buffer.TakeGnss().empty());
    for (const double time : {3.0, 1.0, 2.0}) {     // the estimator looks at the time
        GnssMeasurement measurement;
        measurement.time = time;
        buffer.AddGnss(measurement);
    }
    const std::vector<GnssMeasurement> gnss = buffer.TakeGnss();
    ASSERT_EQ(gnss.size(), 3u);
    EXPECT_EQ(gnss[0].time, 3.0);
    EXPECT_EQ(gnss[1].time, 1.0);
    EXPECT_EQ(gnss[2].time, 2.0);
    EXPECT_TRUE(buffer.TakeGnss().empty());
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
