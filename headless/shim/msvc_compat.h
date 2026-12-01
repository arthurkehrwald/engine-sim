// Force-included into every translation unit of the headless build to paper
// over MSVC-specific constructs in the original (Windows-only) sources.
#ifndef ENGINE_SIM_HEADLESS_MSVC_COMPAT_H
#define ENGINE_SIM_HEADLESS_MSVC_COMPAT_H

#if !defined(_MSC_VER)
#   ifndef __forceinline
#       define __forceinline inline __attribute__((always_inline))
#   endif
#   ifndef __int64
#       define __int64 long long
#   endif
#endif

#ifdef __cplusplus
#   include <cstring>
#   include <cstdlib>
#   include <cstdint>
#   include <cmath>
#   include <algorithm>
#   include <string>
#endif

#endif
