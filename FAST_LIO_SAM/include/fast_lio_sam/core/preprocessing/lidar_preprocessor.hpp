#ifndef FAST_LIO_SAM_CORE_PREPROCESSING_LIDAR_PREPROCESSOR_HPP_
#define FAST_LIO_SAM_CORE_PREPROCESSING_LIDAR_PREPROCESSOR_HPP_

#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/preprocessing/raw_points.hpp"

namespace fast_lio_sam {
namespace core {

// [ms] point time of a snapshot; above 0, so that the scan end is after its stamp
constexpr float kSnapshotTime{0.001f};

struct LidarPreprocessorParams {
    int point_filter_num{2};   // [-] keep every n-th raw point, >= 1
    double blind{0.01};        // [m] drop points closer than this, >= 0
    int scan_line{16};         // [-] rings, >= 1; used only when the cloud has no point times
    int scan_rate{10};         // [Hz] >= 1; used only when the cloud has no point times
};

// Turns a raw scan into the cloud the filter uses: finite points, decimated, outside the blind
// range, each with its time since the scan stamp. An empty scan gives an empty result.
class LidarPreprocessor {
public:
    // Throws std::invalid_argument if a parameter is outside its range above
    explicit LidarPreprocessor(const LidarPreprocessorParams &params);

    void Process(const pcl::PointCloud<VelodynePoint> &scan, ScanCloud &out) const;
    void Process(const pcl::PointCloud<RobosensePoint> &scan, ScanCloud &out) const;
    void Process(const pcl::PointCloud<OusterPoint> &scan, ScanCloud &out) const;

    // All points measured at the scan stamp, as by a simulated LiDAR. Points that are not finite
    // are left out before the decimation.
    void Process(const pcl::PointCloud<pcl::PointXYZI> &scan, ScanCloud &out) const;

private:
    template<typename PointT>
    void ProcessSpinning_(const pcl::PointCloud<PointT> &scan, ScanCloud &out) const;

    LidarPreprocessorParams params_;
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_PREPROCESSING_LIDAR_PREPROCESSOR_HPP_
