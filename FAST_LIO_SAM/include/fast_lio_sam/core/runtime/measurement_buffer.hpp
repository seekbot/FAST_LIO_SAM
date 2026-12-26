#ifndef FAST_LIO_SAM_CORE_RUNTIME_MEASUREMENT_BUFFER_HPP_
#define FAST_LIO_SAM_CORE_RUNTIME_MEASUREMENT_BUFFER_HPP_

#include <deque>
#include <optional>
#include <vector>

#include "fast_lio_sam/core/common/measurement.hpp"

namespace fast_lio_sam {
namespace core {

// Keeps the measurements until a scan and its IMU samples are complete.
// Not thread-safe: the owner locks it.
class MeasurementBuffer {
public:
    // Scan with the time [s] of its start; the last point has the largest time offset.
    // Returns false if the time went back: all scans that were waiting are dropped,
    // and the mean duration starts again.
    bool AddScan(double time, const ScanCloud::Ptr &scan);

    // Returns false if the time went back: all samples that were waiting are dropped
    bool AddImu(const ImuSample &sample);

    void AddGnss(const GnssMeasurement &measurement) { gnss_.push_back(measurement); }

    // All waiting GNSS positions, in the order they came
    std::vector<GnssMeasurement> TakeGnss();

    // The oldest scan with its IMU samples; nothing until a sample at or after the scan end came
    std::optional<MeasureGroup> TakeGroup();

private:
    struct TimedScan {
        double time;                    // [s] start
        ScanCloud::Ptr cloud;
    };

    double EndTime_(const TimedScan &scan);

    std::deque<TimedScan> scans_;
    std::optional<double> end_time_;    // [s] of the oldest scan, set when it is first looked at
    std::deque<ImuSample> imu_;
    std::vector<GnssMeasurement> gnss_;

    double last_scan_time_{0.0};        // [s]
    double last_imu_time_{-1.0};        // [s]
    double mean_duration_{0.0};         // [s] of the scans with usable point times
    int num_durations_{0};
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_RUNTIME_MEASUREMENT_BUFFER_HPP_
