#ifndef FAST_LIO_SAM_CORE_OPTIMIZATION_LOOP_CONSTRAINT_HPP_
#define FAST_LIO_SAM_CORE_OPTIMIZATION_LOOP_CONSTRAINT_HPP_

#include <cmath>

#include <gtsam/geometry/Pose3.h>

namespace fast_lio_sam {
namespace core {

// Measured pose of keyframe to in the frame of keyframe from; one variance for all 6 axes
struct LoopConstraint {
    int from{-1};               // newer keyframe
    int to{-1};                 // older keyframe
    gtsam::Pose3 rel;
    double var{0.0};            // [rad^2, m^2] ICP fitness
};

// The one rule for loop closer and pose graph.
// A variance of 0 would make the loop a hard constraint and is invalid.
inline bool IsValid(const LoopConstraint &loop) {
    return loop.from >= 0 && loop.to >= 0 && loop.from != loop.to &&
           loop.rel.matrix().allFinite() &&
           std::isfinite(loop.var) && loop.var > 0.0;
}

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_OPTIMIZATION_LOOP_CONSTRAINT_HPP_
