#include "fast_lio_sam/core/runtime/measurement_buffer.hpp"

#include <utility>

namespace fast_lio_sam {
namespace core {

bool MeasurementBuffer::AddScan(const double time, const ScanCloud::Ptr &scan) {
    const bool in_order = !(time < last_scan_time_);
    if (!in_order) {
        scans_.clear();
        end_time_.reset();
        mean_duration_ = 0.0;
        num_durations_ = 0;
    }
    scans_.push_back({time, scan});
    last_scan_time_ = time;
    return in_order;
}

bool MeasurementBuffer::AddImu(const ImuSample &sample) {
    const bool in_order = !(sample.time < last_imu_time_);
    if (!in_order) {
        imu_.clear();
    }
    imu_.push_back(sample);
    last_imu_time_ = sample.time;
    return in_order;
}

std::vector<GnssMeasurement> MeasurementBuffer::TakeGnss() {
    return std::exchange(gnss_, {});
}

std::optional<MeasureGroup> MeasurementBuffer::TakeGroup() {
    if (scans_.empty() || imu_.empty()) {
        return std::nullopt;
    }
    if (!end_time_) {
        end_time_ = EndTime_(scans_.front());
    }
    if (last_imu_time_ < *end_time_) {
        return std::nullopt;
    }

    MeasureGroup group;
    group.lidar_beg_time = scans_.front().time;
    group.lidar_end_time = *end_time_;
    group.lidar = scans_.front().cloud;
    double time = imu_.front().time;
    while (!imu_.empty() && time < group.lidar_end_time) {
        time = imu_.front().time;
        if (time > group.lidar_end_time) {
            break;      // for the next scan
        }
        group.imu.push_back(imu_.front());
        imu_.pop_front();
    }
    scans_.pop_front();
    end_time_.reset();
    return group;
}

// The mean duration replaces the time offset of the last point if that is missing or too small
double MeasurementBuffer::EndTime_(const TimedScan &scan) {
    if (scan.cloud->size() <= 1) {
        return scan.time + mean_duration_;
    }
    const double duration = scan.cloud->back().curvature / 1000.0;      // [ms] to [s]
    if (duration < 0.5 * mean_duration_) {
        return scan.time + mean_duration_;
    }
    num_durations_++;
    mean_duration_ += (duration - mean_duration_) / num_durations_;
    return scan.time + duration;
}

}  // namespace core
}  // namespace fast_lio_sam
