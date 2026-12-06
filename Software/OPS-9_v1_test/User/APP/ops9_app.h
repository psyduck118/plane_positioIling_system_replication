#ifndef OPS9_APP_H
#define OPS9_APP_H

#include <stdbool.h>

/* One task owns SPI, SSI, compensation and pose updates. The other streams snapshots. */
void OPS9_App_SampleTask(bool position_mode);
void OPS9_App_StreamTask(bool position_mode);

#endif
