#include "home_run.h"
#if CO_GROUP_BENCH == 3
/* No inferred installation limits. A zero mask rejects HOME before T09.
 * See HOME_v047_vi.md. No host writes and no synthetic fallback. */
const uint8_t installed_mask=0;
const RunAxis installed_home[AXES]={0};
#endif
