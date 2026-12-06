#include "as5045.h"

#define SSI_FRAME_BITS 18U
#define SSI_FRAME_MASK 0x3FFFFU
#define SSI_DELAY_US   2U
#define ANGLE_STEPS    4096U

bool AS5045_Read(const AS5045_Bus *bus, AS5045_Sample *sample)
{
  uint32_t frame = 0U;
  uint32_t parity = 0U;
  uint32_t bit;
  uint32_t i;

  if (!bus || !sample || !bus->set_cs || !bus->set_clk ||
      !bus->read_do || !bus->delay_us)
    return false;

  bus->set_cs(bus->context, true);
  bus->set_clk(bus->context, true);
  bus->delay_us(bus->context, SSI_DELAY_US);
  bus->set_cs(bus->context, false);
  bus->delay_us(bus->context, SSI_DELAY_US);

  for (i = 0U; i < SSI_FRAME_BITS; ++i)
  {
    /* The first falling edge latches the angle. Rising edges shift out D11..PAR. */
    bus->set_clk(bus->context, false);
    bus->delay_us(bus->context, SSI_DELAY_US);
    bus->set_clk(bus->context, true);
    bus->delay_us(bus->context, SSI_DELAY_US);
    bit = bus->read_do(bus->context) ? 1U : 0U;
    frame = (frame << 1) | bit;
    parity ^= bit;
  }
  bus->set_cs(bus->context, true);
  bus->delay_us(bus->context, SSI_DELAY_US);

  sample->frame = frame;
  sample->angle = (uint16_t)(frame >> 6);
  sample->ocf = (frame & (1U << 5)) != 0U;
  sample->cof = (frame & (1U << 4)) != 0U;
  sample->lin = (frame & (1U << 3)) != 0U;
  sample->mag_inc = (frame & (1U << 2)) != 0U;
  sample->mag_dec = (frame & (1U << 1)) != 0U;
  sample->parity_ok = parity == 0U;
  sample->flat_frame = (frame == 0U) || (frame == SSI_FRAME_MASK);
  sample->valid = sample->parity_ok && !sample->flat_frame &&
                  sample->ocf && !sample->cof && !sample->lin;
  return true;
}

uint32_t AS5045_AngleMilliDegrees(uint16_t angle)
{
  return (uint32_t)angle * 360000UL / ANGLE_STEPS;
}

bool AS5045_AngleDelta(uint16_t previous, uint16_t current, int16_t *delta)
{
  int32_t difference;
  if (!delta || previous >= ANGLE_STEPS || current >= ANGLE_STEPS)
    return false;

  difference = (int32_t)current - (int32_t)previous;
  if (difference == 2048 || difference == -2048)
    return false;
  if (difference > 2048)
    difference -= (int32_t)ANGLE_STEPS;
  else if (difference < -2048)
    difference += (int32_t)ANGLE_STEPS;
  *delta = (int16_t)difference;
  return true;
}
