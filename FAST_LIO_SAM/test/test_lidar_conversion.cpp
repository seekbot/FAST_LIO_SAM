#include <gtest/gtest.h>

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "fast_lio_sam/ros/lidar_conversion.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

// Builds a message field by field, as a driver would, independent of our point structs
class CloudBuilder {
public:
    explicit CloudBuilder(const uint32_t num_points) {
        msg_.height = 1;
        msg_.width = num_points;
    }

    template <typename T>
    CloudBuilder &Add(const std::string &name, const uint8_t datatype,
                      const std::vector<T> &values) {
        PointField field;
        field.name = name;
        field.offset = msg_.point_step;
        field.datatype = datatype;
        field.count = 1;
        msg_.fields.push_back(field);
        msg_.point_step += sizeof(T);
        std::vector<uint8_t> column(values.size() * sizeof(T));
        std::memcpy(column.data(), values.data(), column.size());
        columns_.push_back(column);
        sizes_.push_back(sizeof(T));
        return *this;
    }

    PointCloud2 Build() {
        msg_.row_step = msg_.point_step * msg_.width;
        for (std::size_t i = 0; i < msg_.width; i++) {
            for (std::size_t f = 0; f < columns_.size(); f++) {
                const auto begin = columns_[f].begin() + i * sizes_[f];
                msg_.data.insert(msg_.data.end(), begin, begin + sizes_[f]);
            }
        }
        return msg_;
    }

private:
    PointCloud2 msg_;
    std::vector<std::vector<uint8_t>> columns_;
    std::vector<std::size_t> sizes_;
};

CloudBuilder TwoPoints() {
    CloudBuilder builder(2);
    builder.Add<float>("x", PointField::FLOAT32, {2.0f, 3.0f});
    builder.Add<float>("y", PointField::FLOAT32, {4.0f, 5.0f});
    builder.Add<float>("z", PointField::FLOAT32, {6.0f, 7.0f});
    return builder;
}

core::LidarPreprocessor KeepAll() {
    core::LidarPreprocessorParams params;
    params.point_filter_num = 1;
    return core::LidarPreprocessor(params);
}

void ExpectSecondPoint(const core::ScanCloud &out, const float time_ms) {
    ASSERT_EQ(out.points.size(), 2u);
    EXPECT_FLOAT_EQ(out.points[1].x, 3.0f);
    EXPECT_FLOAT_EQ(out.points[1].y, 5.0f);
    EXPECT_FLOAT_EQ(out.points[1].z, 7.0f);
    EXPECT_FLOAT_EQ(out.points[1].intensity, 80.0f);
    EXPECT_FLOAT_EQ(out.points[1].curvature, time_ms);
}

TEST(LidarConversion, VelodyneFieldsAndMicroseconds) {
    const PointCloud2 msg = TwoPoints()
        .Add<float>("intensity", PointField::FLOAT32, {70.0f, 80.0f})
        .Add<uint16_t>("ring", PointField::UINT16, {0, 1})
        .Add<float>("time", PointField::FLOAT32, {500.0f, 2500.0f}).Build();
    core::ScanCloud out;
    PreprocessScan(msg, kVelodyne, KeepAll(), out);
    ExpectSecondPoint(out, 2.5f);
}

// Upstream reads RoboSense intensity from "curvature" and the time from "normal_x"
TEST(LidarConversion, RobosenseFieldsAndMicroseconds) {
    const PointCloud2 msg = TwoPoints()
        .Add<float>("curvature", PointField::FLOAT32, {70.0f, 80.0f})
        .Add<uint16_t>("ring", PointField::UINT16, {0, 1})
        .Add<float>("normal_x", PointField::FLOAT32, {500.0f, 2500.0f}).Build();
    core::ScanCloud out;
    PreprocessScan(msg, kRobosense, KeepAll(), out);
    ExpectSecondPoint(out, 2.5f);
}

TEST(LidarConversion, OusterFieldsAndNanoseconds) {
    const PointCloud2 msg = TwoPoints()
        .Add<float>("intensity", PointField::FLOAT32, {70.0f, 80.0f})
        .Add<uint32_t>("t", PointField::UINT32, {500000u, 2500000u})
        .Add<uint16_t>("reflectivity", PointField::UINT16, {1, 2})
        .Add<uint8_t>("ring", PointField::UINT8, {0, 127})
        .Add<uint16_t>("ambient", PointField::UINT16, {3, 4})
        .Add<uint32_t>("range", PointField::UINT32, {5u, 6u}).Build();
    core::ScanCloud out;
    PreprocessScan(msg, kOuster, KeepAll(), out);
    ExpectSecondPoint(out, 2.5f);
}

// Gazebo's fields; a time in the message is not read
TEST(LidarConversion, SnapshotHasOneTimeForAllPoints) {
    core::ScanCloud out;
    PreprocessScan(TwoPoints().Add<float>("intensity", PointField::FLOAT32, {70.0f, 80.0f})
                       .Add<uint16_t>("ring", PointField::UINT16, {0, 15}).Build(),
                   kSnapshot, KeepAll(), out);
    ExpectSecondPoint(out, 0.001f);
    PreprocessScan(TwoPoints().Add<float>("intensity", PointField::FLOAT32, {70.0f, 80.0f})
                       .Add<float>("time", PointField::FLOAT32, {500.0f, 2500.0f}).Build(),
                   kSnapshot, KeepAll(), out);
    ExpectSecondPoint(out, 0.001f);
}

// Without point times the first point of each ring is dropped, so two rings leave no point
TEST(LidarConversion, RingIsReadFromTheMessage) {
    const PointCloud2 msg = TwoPoints()
        .Add<uint16_t>("ring", PointField::UINT16, {0, 1}).Build();
    for (const int lidar_type : {kVelodyne, kRobosense}) {
        core::ScanCloud out;
        PreprocessScan(msg, lidar_type, KeepAll(), out);
        EXPECT_TRUE(out.points.empty()) << lidar_type;
    }
}

TEST(LidarConversion, EmptyMessagesGiveEmptyResults) {
    for (const int lidar_type : {kVelodyne, kOuster, kRobosense, kSnapshot}) {
        core::ScanCloud out;
        PreprocessScan(PointCloud2(), lidar_type, KeepAll(), out);
        EXPECT_TRUE(out.points.empty()) << lidar_type;
    }
}

TEST(LidarConversion, UnsupportedTypesAreRefused) {
    core::ScanCloud out;
    for (const int lidar_type : {0, 1, 6}) {
        EXPECT_FALSE(IsSupportedLidar(lidar_type));
        EXPECT_THROW(PreprocessScan(PointCloud2(), lidar_type, KeepAll(), out),
                     std::invalid_argument);
    }
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
