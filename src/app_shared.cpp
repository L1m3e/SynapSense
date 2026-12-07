#include "app_shared.h"

namespace app {

SampleStore sampleStore;
rtos::Semaphore hopReady(0, 1);
rtos::Mail<AlertMessage, 8> alertMail;
std::atomic<bool> acknowledgeRequested(false);
std::atomic<bool> imuFault(false);
Stats stats = {};

namespace {
rtos::Mutex latestMutex;
Latest latestResult = {};
}  // namespace

uint32_t SampleStore::push(const synapsense::RawSample &sample) {
    mutex_.lock();
    ring_.push(sample);
    const uint32_t total = ring_.totalCount();
    mutex_.unlock();
    return total;
}

bool SampleStore::copyLatest(synapsense::RawSample *out, uint32_t &totalCount) {
    mutex_.lock();
    const bool ok = ring_.copyLatest(out);
    totalCount = ring_.totalCount();
    mutex_.unlock();
    return ok;
}

void publishLatest(const Latest &latest) {
    latestMutex.lock();
    latestResult = latest;
    latestMutex.unlock();
}

void SampleStore::clear() {
    mutex_.lock();
    ring_.clear();
    mutex_.unlock();
}

Latest readLatest() {
    latestMutex.lock();
    const Latest copy = latestResult;
    latestMutex.unlock();
    return copy;
}

}  // namespace app
