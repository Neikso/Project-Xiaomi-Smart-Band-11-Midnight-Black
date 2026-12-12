#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>

const int ADDRESS = 0x22;

typedef struct {
  pin_t    pin_int;
  uint32_t counter;
  uint32_t beat_avg_attr;
} chip_state_t;

static bool    on_i2c_connect(void *user_data, uint32_t address, bool connect);
static uint8_t on_i2c_read(void *user_data);
static bool    on_i2c_write(void *user_data, uint8_t data);
static void    on_i2c_disconnect(void *user_data);

void chip_init() {
  chip_state_t *chip = malloc(sizeof(chip_state_t));
  chip->pin_int       = pin_init("INT", INPUT);
  chip->counter       = 0;
  chip->beat_avg_attr = attr_init("beatAvg", 60);

  const i2c_config_t i2c_config = {
    .user_data  = chip,
    .address    = ADDRESS,
    .scl        = pin_init("SCL", INPUT),
    .sda        = pin_init("SDA", INPUT),
    .connect    = on_i2c_connect,
    .read       = on_i2c_read,
    .write      = on_i2c_write,
    .disconnect = on_i2c_disconnect,
  };
  i2c_init(&i2c_config);

  printf("[PPG] MAX30102 emulator at 0x%02X\n", ADDRESS);
}

bool on_i2c_connect(void *user_data, uint32_t address, bool connect) {
  return true;
}

uint8_t on_i2c_read(void *user_data) {
  chip_state_t *chip = user_data;
  chip->counter++;

  uint32_t bpm = attr_read(chip->beat_avg_attr);
  if (bpm < 1)   bpm = 1;
  if (bpm > 180) bpm = 180;

  uint32_t rpb_x100 = 300000 / bpm;
  uint32_t phase    = (chip->counter * 100) % rpb_x100;

  if (phase < rpb_x100 / 8)  return 220;
  if (phase < rpb_x100 / 3)  return 160;
  return 50;
}

bool on_i2c_write(void *user_data, uint8_t data) {
  return true;
}

void on_i2c_disconnect(void *user_data) {
}