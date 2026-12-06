#ifndef AS5045_H
#define AS5045_H

#include <stdbool.h>
#include <stdint.h>

/* GPIO callbacks use physical levels. Each reader owns one active-low CS.
 * The caller serializes access when readers share CLK or DO. */
typedef struct
{
  void *context;
  void (*set_cs)(void *context, bool high);
  void (*set_clk)(void *context, bool high);
  bool (*read_do)(void *context);
  void (*delay_us)(void *context, uint32_t us);
} AS5045_Bus;

typedef struct
{
  uint32_t frame;
  uint16_t angle;
  bool ocf;
  bool cof;
  bool lin;
  bool mag_inc;
  bool mag_dec;
  bool parity_ok;
  bool flat_frame;
  bool valid;
} AS5045_Sample;

/* True means a frame was acquired. Trust the angle only if sample.valid is true. */
bool AS5045_Read(const AS5045_Bus *bus, AS5045_Sample *sample);
uint32_t AS5045_AngleMilliDegrees(uint16_t angle);
/* Signed shortest change between two valid 12-bit codes. Half a turn is ambiguous. */
bool AS5045_AngleDelta(uint16_t previous, uint16_t current, int16_t *delta);

#endif
