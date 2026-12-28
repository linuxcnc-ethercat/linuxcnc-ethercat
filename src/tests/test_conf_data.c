#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../lcec_conf.h"
#include "../lcec_conf_priv.h"
#include "tests.h"

TESTGLOBALSETUP;

static int check_data(const char *type, const char *value, const uint8_t *want, size_t want_length) {
  uint8_t got[8];
  size_t got_length;

  if (lcecSdoDataEncode(type, value, got, &got_length) != 0) return -1;
  if (got_length != want_length) return -1;
  return memcmp(got, want, want_length);
}

static int check_error(const char *type, const char *value, int want) {
  uint8_t data[8];
  size_t length;

  return lcecSdoDataEncode(type, value, data, &length) == want ? 0 : -1;
}

TESTFUNC(test_conf_data_notation) {
  TESTSETUP;

  TESTINT(check_data("bool", "true", (const uint8_t[]){0x01}, 1), 0);
  TESTINT(check_data("bool", "FALSE", (const uint8_t[]){0x00}, 1), 0);
  TESTINT(check_data("bool", "1", (const uint8_t[]){0x01}, 1), 0);
  TESTINT(check_data("bool", "0", (const uint8_t[]){0x00}, 1), 0);
  TESTINT(check_data("u32", "80000", (const uint8_t[]){0x80, 0x38, 0x01, 0x00}, 4), 0);
  TESTINT(check_data("u32", "0x00001f40", (const uint8_t[]){0x40, 0x1f, 0x00, 0x00}, 4), 0);
  TESTINT(check_data("u16", "0b0000000000000101", (const uint8_t[]){0x05, 0x00}, 2), 0);
  TESTINT(check_data("s32", "-2", (const uint8_t[]){0xfe, 0xff, 0xff, 0xff}, 4), 0);
  TESTINT(check_data("u16", "+0x1234", (const uint8_t[]){0x34, 0x12}, 2), 0);

  TESTRESULTS;
}

TESTFUNC(test_conf_data_boundaries) {
  TESTSETUP;

  TESTINT(check_data("u8", "255", (const uint8_t[]){0xff}, 1), 0);
  TESTINT(check_data("s8", "127", (const uint8_t[]){0x7f}, 1), 0);
  TESTINT(check_data("s8", "-128", (const uint8_t[]){0x80}, 1), 0);
  TESTINT(check_data("s64", "9223372036854775807", (const uint8_t[]){0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x7f}, 8), 0);
  TESTINT(check_data("s64", "-9223372036854775808", (const uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80}, 8), 0);
  TESTINT(check_data("u64", "18446744073709551615", (const uint8_t[]){0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff}, 8), 0);

  TESTRESULTS;
}

TESTFUNC(test_conf_data_invalid) {
  TESTSETUP;

  TESTINT(check_error("u7", "1", -EINVAL), 0);
  TESTINT(check_error("u8", "", -EINVAL), 0);
  TESTINT(check_error("u8", "0x", -EINVAL), 0);
  TESTINT(check_error("u8", "0b102", -EINVAL), 0);
  TESTINT(check_error("u8", "0x1g", -EINVAL), 0);
  TESTINT(check_error("u8", " 1", -EINVAL), 0);
  TESTINT(check_error("u8", "1 ", -EINVAL), 0);
  TESTINT(check_error("bool", "yes", -EINVAL), 0);
  TESTINT(check_error("bool", "2", -EINVAL), 0);

  TESTRESULTS;
}

TESTFUNC(test_conf_data_out_of_range) {
  TESTSETUP;

  TESTINT(check_error("u8", "256", -ERANGE), 0);
  TESTINT(check_error("u8", "-1", -ERANGE), 0);
  TESTINT(check_error("s8", "128", -ERANGE), 0);
  TESTINT(check_error("s8", "-129", -ERANGE), 0);
  TESTINT(check_error("u32", "4294967296", -ERANGE), 0);
  TESTINT(check_error("s32", "2147483648", -ERANGE), 0);
  TESTINT(check_error("s32", "-2147483649", -ERANGE), 0);
  TESTINT(check_error("u64", "18446744073709551616", -ERANGE), 0);
  TESTINT(check_error("s64", "9223372036854775808", -ERANGE), 0);
  TESTINT(check_error("s64", "-9223372036854775809", -ERANGE), 0);

  TESTRESULTS;
}

TESTMAIN
