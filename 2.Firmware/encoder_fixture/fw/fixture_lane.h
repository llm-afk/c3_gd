#pragma once
// Arm masks and frame identifiers must match the host image manifest.
#if defined(FIXTURE_AB)
#define FIX_MASK 3u
#define FIX_MAGIC 0x35434645u
#elif defined(FIXTURE_A)
#define FIX_MASK 1u
#define FIX_MAGIC 0x33434645u
#else
#define FIX_MASK 2u
#define FIX_MAGIC 0x31434645u
#endif
#define FIX_ENABLED(i) ((FIX_MASK & (1u << (i))) != 0u)
