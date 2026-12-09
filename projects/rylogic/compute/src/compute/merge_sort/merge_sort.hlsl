// Stable GPU merge sort of 32-bit keys with optional 32-bit payloads.
//
// The sort runs in two phases:
//  1. TileSort: each thread group sorts one tile of 'TileSize' elements in group-shared memory.
//  2. MergePass: each pass merges pairs of neighbouring sorted runs, doubling the run width, until one run remains.
// Both phases place every element directly at its final position within the merged run ("rank merging"):
//  - an element of the left run moves forward by the number of right-run keys that are strictly less than its key.
//  - an element of the right run moves forward by the number of left-run keys that are less than or equal to its key.
// This keeps equal keys in input order, so the sort is stable.
//
// Keys are compared as unsigned integers after an order-preserving transform, so int, uint, and float keys sort exactly as the radix sort orders them.
// Payloads are copied as raw 32-bit values, so their type does not affect the shader.

// Sizes shared by the sort kernels and the indirect setup kernel.
static const uint TileSize = 4096U;            // Elements sorted by one TileSort thread group
static const uint TileThreads = 1024U;         // Threads in a TileSort thread group
static const uint ItemsPerThread = TileSize / TileThreads;
static const uint MergeThreads = 256U;         // Threads in a MergePass thread group; one element per thread
static const uint MaxDispatchDimension = 65535U;

#if !defined(MERGE_SORT_INDIRECT_SETUP)

// Type ID constants for preprocessor branching.
#define TYPE_ID_INT   0
#define TYPE_ID_UINT  1
#define TYPE_ID_FLOAT 2

#ifndef KEY_TYPE_ID
#define KEY_TYPE_ID TYPE_ID_UINT
#endif
#ifndef SORT_ASCENDING
#define SORT_ASCENDING 1
#endif
#ifndef SORT_PAIRS
#define SORT_PAIRS 1
#endif

// Constants for one dispatch. Bound as root constants for CPU-known sorts, or as a GPU-written constant buffer for GPU-counted sorts.
cbuffer cbMergeSort : register(b0)
{
	uint NumKeys;   // The number of active elements. Elements at or beyond this index are never read or written.
	uint RunWidth;  // MergePass: the width of the sorted runs being merged in pairs.
	uint OutSelect; // TileSort: 0 = write the sorted tiles to the first buffers, 1 = write them to the second buffers.
	uint GroupsX;   // The x dimension of the dispatch, used to flatten two-dimensional group ids.
};

// TileSort reads the first buffers and writes the buffers chosen by 'OutSelect'.
// MergePass reads the first buffers and writes the second buffers; the CPU swaps the bindings between passes.
RWStructuredBuffer<uint> m_sort0 : register(u0);
RWStructuredBuffer<uint> m_sort1 : register(u1);
#if SORT_PAIRS
RWStructuredBuffer<uint> m_payload0 : register(u2);
RWStructuredBuffer<uint> m_payload1 : register(u3);
#endif

// Convert raw key bits into an unsigned value whose integer order is the sort order.
uint OrderKey(uint bits)
{
	// Sign handling for int and float keys follows "Radix Tricks" by Michael Herf: http://stereopsis.com/radix.html
	#if KEY_TYPE_ID == TYPE_ID_UINT
		uint key = bits;
	#elif KEY_TYPE_ID == TYPE_ID_INT
		uint key = bits ^ 0x80000000U;
	#elif KEY_TYPE_ID == TYPE_ID_FLOAT
		uint key = bits ^ (uint(-int(bits >> 31)) | 0x80000000U);
	#else
		#error "Unsupported key type"
	#endif

	#if SORT_ASCENDING
		return key;
	#else
		return ~key;
	#endif
}

// Invert 'OrderKey', recovering the raw key bits.
uint RawKey(uint key)
{
	// Undo the direction first, then the sign handling.
	#if !SORT_ASCENDING
		key = ~key;
	#endif

	#if KEY_TYPE_ID == TYPE_ID_UINT
		return key;
	#elif KEY_TYPE_ID == TYPE_ID_INT
		return key ^ 0x80000000U;
	#elif KEY_TYPE_ID == TYPE_ID_FLOAT
		return key ^ (((key >> 31) - 1) | 0x80000000U);
	#else
		#error "Unsupported key type"
	#endif
}

// Each tile is sorted in place in group-shared memory. Keys are held in transformed order.
groupshared uint gs_key[TileSize];
#if SORT_PAIRS
groupshared uint gs_payload[TileSize];
#endif

// Count the keys in the shared run [begin, begin + count) that sort before 'key'.
// 'inclusive' counts equal keys as well, which places 'key' after them.
uint RankInTile(uint key, uint begin, uint count, bool inclusive)
{
	// Binary search for the first key that does not sort before 'key'. The run is sorted, so this is its insertion point.
	uint lo = 0, hi = count;
	while (lo < hi)
	{
		uint mid = (lo + hi) >> 1;
		uint k = gs_key[begin + mid];
		if (inclusive ? (k <= key) : (k < key))
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo;
}

// Count the keys in the run [begin, begin + count) of 'm_sort0' that sort before 'key'.
// 'inclusive' counts equal keys as well, which places 'key' after them.
uint RankInBuffer(uint key, uint begin, uint count, bool inclusive)
{
	// Binary search for the first key that does not sort before 'key'. The run is sorted, so this is its insertion point.
	uint lo = 0, hi = count;
	while (lo < hi)
	{
		uint mid = (lo + hi) >> 1;
		uint k = OrderKey(m_sort0[begin + mid]);
		if (inclusive ? (k <= key) : (k < key))
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo;
}

// Sort one tile of up to 'TileSize' active elements into a single sorted run.
[numthreads(TileThreads, 1, 1)]
void TileSort(uint3 gtid : SV_GroupThreadID, uint3 gid : SV_GroupID)
{
	// Out-of-range groups (from the last row of a two-dimensional dispatch) see an empty tile.
	// They still run every barrier, because the whole group must reach each barrier together.
	uint base = (gid.y * GroupsX + gid.x) * TileSize;
	uint count = base < NumKeys ? min(TileSize, NumKeys - base) : 0;

	// Load the tile. Unused slots get the largest key; they stay after every real element because the merge is stable and they come last.
	[unroll] for (uint i = 0; i != ItemsPerThread; ++i)
	{
		uint e = gtid.x + i * TileThreads;
		bool active = e < count;
		gs_key[e] = active ? OrderKey(m_sort0[base + e]) : 0xFFFFFFFFU;
		#if SORT_PAIRS
		gs_payload[e] = active ? m_payload0[base + e] : 0U;
		#endif
	}
	GroupMemoryBarrierWithGroupSync();

	// Merge neighbouring runs of width 'w' into runs of width '2w' until the whole tile is one run.
	for (uint w = 1; w != TileSize; w <<= 1)
	{
		// Find the merged position of each element. Every read completes before the barrier, so the tile can be rewritten in place.
		uint key[ItemsPerThread];
		uint dst[ItemsPerThread];
		#if SORT_PAIRS
		uint payload[ItemsPerThread];
		#endif
		[unroll] for (uint i = 0; i != ItemsPerThread; ++i)
		{
			// Left-run elements are placed before equal right-run keys; right-run elements are placed after equal left-run keys.
			uint e = gtid.x + i * TileThreads;
			uint run_base = e & ~(2 * w - 1);
			uint offset = e - run_base;
			bool left = offset < w;
			key[i] = gs_key[e];
			#if SORT_PAIRS
			payload[i] = gs_payload[e];
			#endif
			uint rank = RankInTile(key[i], left ? run_base + w : run_base, w, !left);
			dst[i] = run_base + (left ? offset : offset - w) + rank;
		}
		GroupMemoryBarrierWithGroupSync();

		// Move every element to its merged position.
		[unroll] for (uint j = 0; j != ItemsPerThread; ++j)
		{
			gs_key[dst[j]] = key[j];
			#if SORT_PAIRS
			gs_payload[dst[j]] = payload[j];
			#endif
		}
		GroupMemoryBarrierWithGroupSync();
	}

	// Write the active elements to the output buffers chosen by the caller, restoring the raw key bits.
	[unroll] for (uint k = 0; k != ItemsPerThread; ++k)
	{
		uint e = gtid.x + k * TileThreads;
		if (e >= count)
			continue;

		if (OutSelect != 0)
		{
			m_sort1[base + e] = RawKey(gs_key[e]);
			#if SORT_PAIRS
			m_payload1[base + e] = gs_payload[e];
			#endif
		}
		else
		{
			m_sort0[base + e] = RawKey(gs_key[e]);
			#if SORT_PAIRS
			m_payload0[base + e] = gs_payload[e];
			#endif
		}
	}
}

// Merge pairs of neighbouring sorted runs of width 'RunWidth' from the first buffers into the second buffers.
[numthreads(MergeThreads, 1, 1)]
void MergePass(uint3 gtid : SV_GroupThreadID, uint3 gid : SV_GroupID)
{
	// One thread per active element. Threads beyond the active prefix do nothing.
	uint g = (gid.y * GroupsX + gid.x) * MergeThreads + gtid.x;
	if (g >= NumKeys)
		return;

	// Find this element's run pair. The right run may be partial or empty at the end of the active prefix.
	// 'NumKeys' fits in a signed int, so '2 * RunWidth' cannot overflow.
	uint bits = m_sort0[g];
	uint key = OrderKey(bits);
	uint pair_base = g / (2 * RunWidth) * (2 * RunWidth);
	uint offset = g - pair_base;

	// Left-run elements are placed before equal right-run keys; right-run elements are placed after equal left-run keys.
	uint dst;
	if (offset < RunWidth)
	{
		uint right = pair_base + RunWidth;
		uint right_count = right < NumKeys ? min(RunWidth, NumKeys - right) : 0;
		dst = g + RankInBuffer(key, right, right_count, false);
	}
	else
	{
		dst = pair_base + (offset - RunWidth) + RankInBuffer(key, pair_base, RunWidth, true);
	}

	// Scatter the element to its merged position.
	m_sort1[dst] = bits;
	#if SORT_PAIRS
	m_payload1[dst] = m_payload0[g];
	#endif
}

#else

// This entry point has no dependency on the sort kernels' UAVs or group-shared storage.
cbuffer cbIndirectSort : register(b0)
{
	uint Capacity;
	uint CountMultiplier;
	uint MaxPasses;     // The number of merge-pass records, sized for the bound capacity.
	uint CounterOffset;
};
ByteAddressBuffer m_count : register(t0);
RWByteAddressBuffer m_arguments : register(u0);

// Each record holds the four sort constants followed by D3D12_DISPATCH_ARGUMENTS.
// Each record starts at a 256-byte boundary so its constants can be bound as a root CBV.
static const uint ArgumentStride = 256;

// Write one complete record, including zero dimensions for work that must not execute.
void WriteSortArgument(uint index, uint3 constants, uint3 dimensions)
{
	m_arguments.Store4(index * ArgumentStride, uint4(constants, dimensions.x));
	m_arguments.Store3(index * ArgumentStride + 16, dimensions);
}

// Return dispatch dimensions that cover 'groups' thread groups within the per-dimension limit.
uint3 DispatchGrid(uint groups)
{
	// Rows are filled first, so a two-dimensional grid can contain a few unused groups in its last row.
	uint x = min(groups, MaxDispatchDimension);
	return groups != 0 ? uint3(x, (groups + x - 1) / x, 1) : uint3(0, 1, 1);
}

// Capture the active length once and prepare the tile record and every merge-pass record.
[numthreads(1, 1, 1)]
void SetupIndirectSort()
{
	// Clamp before multiplying so a corrupt or overflowing counter cannot wrap into an unsafe length.
	uint num_keys = min(m_count.Load(CounterOffset), Capacity / CountMultiplier) * CountMultiplier;
	uint tiles = num_keys / TileSize + uint(num_keys % TileSize != 0);
	uint passes = tiles > 1 ? firstbithigh(tiles - 1) + 1 : 0;

	// The tile sort writes to the buffer that makes the last merge pass finish in the first buffers.
	uint3 tile_grid = DispatchGrid(tiles);
	WriteSortArgument(0, uint3(num_keys, 0, passes & 1), tile_grid);

	// Only the last 'passes' records do work. The CPU binds pass 'k' so that the final record always writes the first buffers.
	uint3 merge_grid = DispatchGrid(num_keys / MergeThreads + uint(num_keys % MergeThreads != 0));
	for (uint k = 0; k != MaxPasses; ++k)
	{
		bool active = k + passes >= MaxPasses;
		uint run_width = active ? TileSize << (k + passes - MaxPasses) : 0;
		WriteSortArgument(1 + k, uint3(num_keys, run_width, 0), active ? merge_grid : uint3(0, 1, 1));
	}
}

#endif
