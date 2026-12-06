#include "imu_attitude_test.h"
#include "ops9_app.h"

void ImuAttitude_SampleTask(void)
{
  OPS9_App_SampleTask(false);
}

void ImuAttitude_StreamTask(void)
{
  OPS9_App_StreamTask(false);
}
