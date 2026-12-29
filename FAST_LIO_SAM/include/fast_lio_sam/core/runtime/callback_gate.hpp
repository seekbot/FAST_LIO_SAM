#ifndef FAST_LIO_SAM_CORE_RUNTIME_CALLBACK_GATE_HPP_
#define FAST_LIO_SAM_CORE_RUNTIME_CALLBACK_GATE_HPP_

#include <atomic>
#include <mutex>
#include <shared_mutex>

namespace fast_lio_sam {
namespace core {

// Lets callbacks of other threads into an object until it closes. The callbacks share the gate
// with the object: one that comes too late finds it closed, even if the object is gone.
class CallbackGate {
public:
    // Runs callback, also several at once. False, without a call, if the gate is closed.
    template <typename Callback>
    bool Run(const Callback &callback) {
        const std::shared_lock<std::shared_mutex> inside(mutex_);
        if (closed_) {
            return false;
        }
        callback();
        return true;
    }

    // No callback starts any more; waits for the running ones. Never call it from a callback.
    void Close() {
        closed_ = true;     // before the lock: new callbacks must not delay it
        const std::unique_lock<std::shared_mutex> all_left(mutex_);
    }

private:
    std::atomic<bool> closed_{false};
    std::shared_mutex mutex_;       // shared by the running callbacks
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_RUNTIME_CALLBACK_GATE_HPP_
