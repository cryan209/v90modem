#if defined(__arm__) && !defined(__APPLE__)
#define GBA_ROM_SYMBOLS __attribute__((section(".romsymbols")))
#else
#define GBA_ROM_SYMBOLS
#endif
/* Select generated native reference metadata, not PCM recordings. */
#ifndef GBA_PROFILE
#define GBA_PROFILE 0
#endif
#if GBA_PROFILE == 0
#include "protocol_fixture_0.h"
#elif GBA_PROFILE == 1
#include "protocol_fixture_1.h"
#elif GBA_PROFILE == 2
#include "protocol_fixture_2.h"
#elif GBA_PROFILE == 3
#include "protocol_fixture_3.h"
#elif GBA_PROFILE == 4
#include "protocol_fixture_4.h"
#else
#error Unknown GBA DIL profile
#endif
