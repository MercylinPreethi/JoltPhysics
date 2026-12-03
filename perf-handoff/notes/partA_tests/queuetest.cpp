// Model of the body pair queue protocol of JobFindCollisions (master vs. batched release publish + power-of-2 mask).
// Checks that every pair is processed exactly once, for several thread counts / capacities. This is a model of the algorithm, not the Jolt code itself.
#include <atomic>
#include <thread>
#include <vector>
#include <random>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

using namespace std;
typedef uint32_t uint32;
typedef uint64_t uint64;

struct alignas(64) Queue
{
	atomic<uint32> mWriteIdx { 0 };
	char pad1[64 - sizeof(atomic<uint32>)];
	atomic<uint32> mReadIdx { 0 };
	char pad2[64 - sizeof(atomic<uint32>)];
};

struct Sim
{
	int mThreads;
	uint32 mCap;			// per queue capacity (master: any value, new: power of 2 or 0)
	bool mNew;				// false = master protocol (++mWriteIdx per pair, % cap), true = batched publish + mask
	vector<Queue> mQueues;
	vector<uint64> mBuf;
	atomic<uint32> mNextBatch { 0 };
	uint32 mNumBatches;
	vector<uint32> mBatchSize;
	vector<uint64> mBatchBase;
	vector<atomic<uint32>> mProcessed;

	void Process(uint64 inPair) { mProcessed[inPair].fetch_add(1); }

	void Job(int inJob)
	{
		mt19937 rng(inJob * 77 + 1);
		int read_queue_idx = (inJob + 1) % mThreads;
		Queue &myq = mQueues[inJob];
		for (;;)
		{
			uint32 b = mNextBatch.load();
			if (b < mNumBatches)
			{
				if (!mNextBatch.compare_exchange_strong(b, b + 1))
					continue;

				uint32 local_w = myq.mWriteIdx.load(memory_order_relaxed);
				uint32 published = local_w;
				auto flush = [&]() { myq.mWriteIdx.store(local_w, memory_order_release); published = local_w; };

				for (uint32 k = 0; k < mBatchSize[b]; ++k)
				{
					uint64 pair = mBatchBase[b] + k;
					if (!mNew)
					{
						uint32 in_queue = myq.mWriteIdx - myq.mReadIdx;
						if (in_queue >= mCap) Process(pair);
						else
						{
							mBuf[inJob * mCap + myq.mWriteIdx % mCap] = pair;
							++myq.mWriteIdx;
						}
					}
					else
					{
						uint32 in_queue = local_w - myq.mReadIdx;
						if (in_queue >= mCap) { flush(); Process(pair); }
						else
						{
							mBuf[inJob * mCap + (local_w & (mCap - 1))] = pair;
							++local_w;
							if (local_w - published >= 8) flush();
						}
					}
				}
				if (mNew) flush();
				if ((rng() & 7) == 0) this_thread::yield();
			}
			else
			{
				int first = read_queue_idx;
				for (;;)
				{
					Queue &q = mQueues[read_queue_idx];
					uint32 pair_idx = q.mReadIdx;
					if (pair_idx >= q.mWriteIdx)
					{
						read_queue_idx = (read_queue_idx + 1) % mThreads;
						if (read_queue_idx == first) return;
						continue;
					}
					uint64 bp = mBuf[read_queue_idx * mCap + (mNew? (pair_idx & (mCap - 1)) : pair_idx % mCap)];
					if (q.mReadIdx.compare_exchange_strong(pair_idx, pair_idx + 1))
					{
						Process(bp);
						break;
					}
				}
			}
		}
	}
};

static bool Run(int threads, uint32 cap, bool isnew, uint32 seed)
{
	Sim s;
	s.mThreads = threads; s.mCap = cap; s.mNew = isnew;
	s.mQueues = vector<Queue>(threads);
	s.mBuf.assign(size_t(threads) * (cap? cap : 1), 0);
	mt19937 rng(seed);
	s.mNumBatches = 2000;
	uint64 total = 0;
	for (uint32 i = 0; i < s.mNumBatches; ++i) { s.mBatchBase.push_back(total); uint32 n = rng() % 60; s.mBatchSize.push_back(n); total += n; }
	s.mProcessed = vector<atomic<uint32>>(total);
	for (auto &p : s.mProcessed) p = 0;
	vector<thread> ts;
	for (int i = 0; i < threads; ++i) ts.emplace_back([&s, i]() { s.Job(i); });
	for (auto &t : ts) t.join();
	for (uint64 i = 0; i < total; ++i)
		if (s.mProcessed[i] != 1) { printf("FAIL threads=%d cap=%u new=%d pair %llu processed %u times\n", threads, cap, int(isnew), (unsigned long long)i, s.mProcessed[i].load()); return false; }
	return true;
}

int main()
{
	int fails = 0, runs = 0;
	for (int threads : { 1, 2, 3, 8, 16 })
		for (uint32 cap : { 0u, 1u, 2u, 8u, 64u, 1024u })
			for (int isnew = 0; isnew < 2; ++isnew)
				for (uint32 seed = 0; seed < 25; ++seed)
				{
					if (!isnew && cap == 0) continue;
					++runs;
					if (!Run(threads, cap, isnew != 0, seed)) ++fails;
				}
	printf("runs=%d failures=%d\n%s\n", runs, fails, fails? "FAIL" : "PASS");
	return fails? 1 : 0;
}
