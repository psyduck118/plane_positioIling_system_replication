#ifndef BSP_TEST_H
#define BSP_TEST_H

#include <stdbool.h>

void BSP_Test_UartTask(void);
void BSP_Test_ImuTask(bool dedicated);
void BSP_Test_EncoderTask(void);

#endif
