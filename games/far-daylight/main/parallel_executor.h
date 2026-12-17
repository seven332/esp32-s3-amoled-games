#pragma once

namespace far_daylight::scene {

struct ParallelExecutor {
    static constexpr int maxWorkers = 2;
    using TaskFn = void(*)(void* job, int index, int worker);
    using RunFn = void(*)(void* ctx, int count, TaskFn fn, void* job);
    using ForkTaskFn = void(*)(void* job);

    RunFn run = nullptr;
    void* ctx = nullptr;

    void dispatch(int count, TaskFn fn, void* job) const
    {
        if (run && count > 1) {
            run(ctx, count, fn, job);
            return;
        }
        for (int i = 0; i < count; ++i) fn(job, i, 0);
    }

    // Run two independent stages concurrently when a dual-core executor is installed,
    // falling back deterministically to A then B on single-core or host serial paths.
    void fork2(ForkTaskFn fnA, void* jobA, ForkTaskFn fnB, void* jobB) const
    {
        if (!run || !fnA || !fnB) {
            if (fnA) fnA(jobA);
            if (fnB) fnB(jobB);
            return;
        }
        struct ForkPair {
            ForkTaskFn fn[2];
            void* job[2];
        };
        ForkPair pair{{fnA, fnB}, {jobA, jobB}};
        run(ctx, 2, [](void* raw, int index, int) {
            const auto& p = *static_cast<const ForkPair*>(raw);
            p.fn[index](p.job[index]);
        }, &pair);
    }
};

} // namespace far_daylight::scene
