// ---------------------------------------------------------------
// parallel.h - split a loop across all CPU threads.
//
// The 3D grid has 4x more cells than the 2D one, and every cell has 6
// neighbors instead of 4, so one CPU core is too slow. This machine has
// 4 hardware threads (2 cores x 2 "hyper-threads").
//
// Most simulation loops treat every cell independently: cell (x, y, z)
// only READS the old field and WRITES its own new value. So the slices
// of the box (z = 1..10, z = 11..20, ...) can be computed at the same
// time by different threads without getting in each other's way.
//
// Starting new threads costs time, and a frame runs ~200 loops. So the
// worker threads are started ONCE and wait. For each loop:
//   1. we hand them the job and wake them up,
//   2. every thread (including this one) does its share of the slices,
//   3. we wait until all are finished, so the next loop sees finished
//      results (e.g. the next Jacobi iteration needs the whole field).
// ---------------------------------------------------------------
#pragma once

#include <algorithm>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

class ThreadPool {
public:
    // Job for one thread: handle items begin .. end-1.
    using Job = std::function<void(int begin, int end)>;

    explicit ThreadPool(int threadCount = (int)std::thread::hardware_concurrency()) {
        // This thread works too, so start one fewer helper.
        int helpers = std::max(0, threadCount - 1);
        for (int i = 0; i < helpers; ++i) {
            workers.emplace_back([this, i] { workerLoop(i + 1); });
        }
    }

    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            quitting = true;
        }
        wake.notify_all();
        for (std::thread& t : workers) t.join();
    }

    int threadCount() const { return (int)workers.size() + 1; }

    // Run job over items 0 .. count-1, split into equal parts, one per
    // thread. Returns when every part is done.
    void parallelFor(int count, const Job& job) {
        if (workers.empty()) { job(0, count); return; }
        {
            std::lock_guard<std::mutex> lock(mutex);
            currentJob = &job;
            itemCount = count;
            unfinished = (int)workers.size();
            jobNumber++;              // tells the workers there is new work
        }
        wake.notify_all();

        runPart(0, job, count);       // part 0 is ours

        std::unique_lock<std::mutex> lock(mutex);
        allDone.wait(lock, [this] { return unfinished == 0; });
    }

private:
    // Items of part 'part' (out of threadCount() equal parts).
    void runPart(int part, const Job& job, int count) {
        int parts = threadCount();
        int begin = count * part / parts;
        int end = count * (part + 1) / parts;
        if (begin < end) job(begin, end);
    }

    void workerLoop(int part) {
        int jobsSeen = 0;
        while (true) {
            std::unique_lock<std::mutex> lock(mutex);
            wake.wait(lock, [&] { return quitting || jobNumber != jobsSeen; });
            if (quitting) return;
            jobsSeen = jobNumber;
            const Job* job = currentJob;
            int count = itemCount;
            lock.unlock();

            runPart(part, *job, count);

            lock.lock();
            if (--unfinished == 0) allDone.notify_one();
        }
    }

    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable wake;      // "new job" (or "quit")
    std::condition_variable allDone;   // "every worker finished"
    const Job* currentJob = nullptr;
    int itemCount = 0;
    int jobNumber = 0;
    int unfinished = 0;
    bool quitting = false;
};
