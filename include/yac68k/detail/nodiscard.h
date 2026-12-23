// yac68k: YAC68K_NODISCARD, for all public headers
//
// For functions whose result says whether they did anything (setModel(), setControlRegisters(), loadState()): a
// warning when it is ignored.
// [[nodiscard]] from C++17 (MSVC: with /std:c++17 or later), warn_unused_result with GCC and Clang before that.
// GCC's warn_unused_result is not silenced by a cast to void. Define YAC68K_NODISCARD to override.
#pragma once
#ifndef YAC68K_NODISCARD
#if __cplusplus >= 201703L || (defined(_MSVC_LANG) && _MSVC_LANG >= 201703L)
#define YAC68K_NODISCARD [[nodiscard]]
#elif defined(__GNUC__) || defined(__clang__)
#define YAC68K_NODISCARD __attribute__((warn_unused_result))
#else
#define YAC68K_NODISCARD
#endif
#endif
