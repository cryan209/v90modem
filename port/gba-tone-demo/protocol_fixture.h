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
#else
#error Unknown GBA DIL profile
#endif
