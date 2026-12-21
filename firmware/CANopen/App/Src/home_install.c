#include "home_run.h"
#if CO_GROUP_BENCH == 3
/* T19 captures O_Dir, O_Vel and system Dir on the installed drivers.
 * J5 supplies the CANopen count scale and sign. The legacy signed offset
 * and the relative system Dir of J6 give the provisional sign mapping.
 * Travel is a gross guard from the legacy joint span, not a limit switch.
 * Setup checks the live homing objects before any axis is enabled. */
#ifndef CO_HOME_MASK
#define CO_HOME_MASK ALL_AXES
#endif
_Static_assert(CO_HOME_MASK > 0 && !(CO_HOME_MASK & ~ALL_AXES), "Invalid HOME axes");
#if CO_LOCAL_HOME
_Static_assert(CO_HOME_MASK == ALL_AXES, "Local HOME requires six enabled axes");
#endif
const uint8_t installed_mask=CO_HOME_MASK;

/* Round the full joint span up in motor counts. Allow two samples of
 * displacement at the measured motor search speed for TPDO quantization. */
#define PROFILE(search, sign, dir, system, rpm_, span, gear) { \
    search, sign, dir, system, ((span)*UINT64_C(51200)*(gear)+35999)/36000, \
    ((rpm_)*102400+5999)/6000, -50000, 50000, rpm_, 64, 4 }
const RunAxis installed_home[AXES]={
    PROFILE( 1, 1,0,1,50,18000,50),
    PROFILE(-1, 1,1,1,50,13500,50),
    PROFILE(-1, 1,1,1,50,16000,50),
    PROFILE( 1, 1,0,1,30,18500,30),
    PROFILE(-1, 1,1,1,15,24000,15),
    PROFILE(-1,-1,1,0,15,24500,15)
};
#endif
