#pragma once
// A build must be commissioned before any motion is accepted.
#ifndef CO_ARM
#define CO_ARM 0
#endif
#ifndef CO_PROFILE
#define CO_PROFILE 0
#endif
#ifndef CO_HOME_METHOD
#define CO_HOME_METHOD 0
#endif
// Raw object units. Zero locks profile modes until bench verified.
#ifndef CO_PP_SPEED
#define CO_PP_SPEED 0
#endif
#ifndef CO_RAMP
#define CO_RAMP 0
#endif
#ifndef CO_JOG_MAX
#define CO_JOG_MAX 0
#endif
#define CO_FOLLOW_COUNTS 512
#define CO_AUX 0
