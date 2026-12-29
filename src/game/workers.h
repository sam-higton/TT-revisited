#pragma once
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace tt::game {
// Standing helper threads for work that recurs every picture, where
// gt3r::parallel_for would start its threads again each time. run() calls
// work(k) once for every k < n, on this thread and the helpers, and returns
// when all are done. An exception does not stop the other indices: run()
// rethrows the first one afterwards. Each k must touch only its own data:
// the order and the threads are unspecified. One thread calls run().
class Workers {
    using Work=std::function<void(size_t)>;
    std::vector<std::thread> helpers;
    std::mutex mutex;
    std::condition_variable wake,idle;
    // A job is open from run()'s announcement until the caller has no index
    // left to take. job, count and next change only while no helper is active.
    const Work* job=nullptr;
    std::atomic<size_t> next{0};
    size_t count=0,round=0,active=0;
    std::exception_ptr error;
    bool open=false,quit=false;
    void share() {
        for(size_t k;(k=next.fetch_add(1))<count;) {
            try {
                (*job)(k);
            } catch(...) {
                std::lock_guard lock(mutex);
                if(!error)error=std::current_exception();
            }
        }
    }
    void serve() {
        size_t seen=0;
        std::unique_lock lock(mutex);
        for(;;) {
            wake.wait(lock,[&]{return quit || round!=seen;});
            if(quit)return;
            seen=round;
            // A helper that wakes after the job closed has nothing to do,
            // and the caller does not wait for it.
            if(!open)continue;
            ++active;
            lock.unlock();
            share();
            lock.lock();
            if(!--active)idle.notify_one();
        }
    }
public:
    // `threads` counts this thread. One, or a helper that cannot start,
    // leaves the work to the threads there are.
    explicit Workers(unsigned threads=std::clamp(std::thread::hardware_concurrency(),1u,8u)) {
        for(unsigned i=1;i<threads;++i) {
            try {
                helpers.emplace_back([this]{serve();});
            } catch(const std::exception&) {
                break;
            }
        }
    }
    ~Workers() {
        {
            std::lock_guard lock(mutex);
            quit=true;
        }
        wake.notify_all();
        for(auto& helper:helpers)helper.join();
    }
    Workers(const Workers&)=delete;
    Workers& operator=(const Workers&)=delete;
    size_t threads() const {return helpers.size()+1;}
    void run(size_t n,const Work& work) {
        const bool shared=n>1 && !helpers.empty();
        {
            std::lock_guard lock(mutex);
            job=&work;
            count=n;
            next=0;
            error=nullptr;
            open=shared;
            if(shared)++round;
        }
        if(shared)wake.notify_all();
        share();
        std::unique_lock lock(mutex);
        open=false;
        idle.wait(lock,[&]{return !active;});
        job=nullptr;
        if(error)std::rethrow_exception(std::exchange(error,nullptr));
    }
};
} // namespace tt::game
