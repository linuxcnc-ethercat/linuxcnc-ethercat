//
//  Copyright (C) 2018 Sascha Ittner <sascha.ittner@modusoft.de>
//
//  This program is free software; you can redistribute it and/or modify
//  it under the terms of the GNU General Public License as published by
//  the Free Software Foundation; either version 2 of the License, or
//  (at your option) any later version.
//
//  This program is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License
//  along with this program; if not, write to the Free Software
//  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301 USA
//

/// @file

#include <ctype.h>
#include <errno.h>
#include <expat.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>

#include "lcec_conf.h"
#include "lcec_conf_priv.h"

const char *modname = "lcec_conf";

static void xml_start_handler(void *data, const char *el, const char **attr);
static void xml_end_handler(void *data, const char *el);

void initOutputBuffer(LCEC_CONF_OUTBUF_T *buf) {
  buf->head = NULL;
  buf->tail = NULL;
  buf->len = 0;
}

void *addOutputBuffer(LCEC_CONF_OUTBUF_T *buf, size_t len) {
  LCEC_CONF_OUTBUF_T *p = (LCEC_CONF_OUTBUF_T *)calloc(1, sizeof(LCEC_CONF_OUTBUF_ITEM_T) + len);
  if (p == NULL) {
    fprintf(stderr, "%s: ERROR: Couldn't allocate memory for config token\n", modname);
    return NULL;
  }

  // setup header
  LCEC_CONF_OUTBUF_ITEM_T *header = (LCEC_CONF_OUTBUF_ITEM_T *)p;
  p = (LCEC_CONF_OUTBUF_T *)((char *)p + sizeof(LCEC_CONF_OUTBUF_ITEM_T));
  header->len = len;
  buf->len += len;

  // update list
  if (buf->head == NULL) {
    buf->head = header;
  }
  if (buf->tail != NULL) {
    buf->tail->next = header;
  }
  buf->tail = header;

  return p;
}

void copyFreeOutputBuffer(LCEC_CONF_OUTBUF_T *buf, char *dest) {
  char *p;

  while (buf->head != NULL) {
    p = (char *)buf->head;
    if (dest != NULL) {
      memcpy(dest, p + sizeof(LCEC_CONF_OUTBUF_ITEM_T), buf->head->len);
      dest += buf->head->len;
    }
    buf->head = buf->head->next;
    free(p);
  }
}

int initXmlInst(LCEC_CONF_XML_INST_T *inst, const LCEC_CONF_XML_HANLDER_T *states) {
  // create xml parser
  inst->parser = XML_ParserCreate(NULL);
  if (inst->parser == NULL) {
    return 1;
  }

  // setup data
  inst->states = states;
  inst->state = 0;
  XML_SetUserData(inst->parser, inst);

  // setup handlers
  XML_SetElementHandler(inst->parser, xml_start_handler, xml_end_handler);

  return 0;
}

static void xml_start_handler(void *data, const char *el, const char **attr) {
  LCEC_CONF_XML_INST_T *inst = (LCEC_CONF_XML_INST_T *)data;
  const LCEC_CONF_XML_HANLDER_T *state;

  for (state = inst->states; state->el != NULL; state++) {
    if (inst->state == state->state_from && (strcmp(el, state->el) == 0)) {
      if (state->start_handler != NULL) {
        state->start_handler(inst, state->state_to, attr);
      }
      inst->state = state->state_to;
      return;
    }
  }

  fprintf(stderr, "%s: ERROR: unexpected node %s found\n", modname, el);
  XML_StopParser(inst->parser, 0);
}

static void xml_end_handler(void *data, const char *el) {
  LCEC_CONF_XML_INST_T *inst = (LCEC_CONF_XML_INST_T *)data;
  const LCEC_CONF_XML_HANLDER_T *state;

  for (state = inst->states; state->el != NULL; state++) {
    if (inst->state == state->state_to && (strcmp(el, state->el) == 0)) {
      if (state->end_handler != NULL) {
        state->end_handler(inst, state->state_from);
      }
      inst->state = state->state_from;
      return;
    }
  }

  fprintf(stderr, "%s: ERROR: unexpected close tag %s found\n", modname, el);
  XML_StopParser(inst->parser, 0);
}

int parseHex(const char *s, int slen, uint8_t *buf) {
  char c;
  int len;
  int nib;
  uint8_t tmp;

  for (len = 0, nib = 0, tmp = 0; (slen == -1 || slen > 0) && (c = *s) != 0; s++) {
    // update remaining length
    if (slen > 0) {
      slen--;
    }

    // skip blanks if no current nibble
    if (!nib && strchr(" \t\r\n", c)) {
      continue;
    }

    // get nibble value
    if (c >= '0' && c <= '9') {
      c = c - '0';
    } else if (c >= 'a' && c <= 'f') {
      c = c - 'a' + 10;
    } else if (c >= 'A' && c <= 'F') {
      c = c - 'A' + 10;
    } else {
      return -1;
    }

    // store nibble
    if (nib) {
      tmp |= c & 0x0f;
      if (buf) {
        *(buf++) = tmp;
      }
      len++;
    } else {
      tmp = c << 4;
    }
    nib = !nib;
  }

  // nibble must not be active
  if (nib) {
    return -1;
  }

  return len;
}

typedef struct {
  const char *name;
  size_t length;
  bool is_signed;
} LCEC_SDO_DATA_TYPE_T;

static const LCEC_SDO_DATA_TYPE_T sdoDataTypes[] = {
    {"u8", 1, false},
    {"u16", 2, false},
    {"u32", 4, false},
    {"u64", 8, false},
    {"s8", 1, true},
    {"s16", 2, true},
    {"s32", 4, true},
    {"s64", 8, true},
    {NULL, 0, false},
};

static int parseMagnitude(const char *text, uint64_t *result) {
  unsigned int base = 10;
  uint64_t value = 0;

  if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
    base = 16;
    text += 2;
  } else if (text[0] == '0' && (text[1] == 'b' || text[1] == 'B')) {
    base = 2;
    text += 2;
  }

  if (*text == '\0') return -EINVAL;

  for (; *text != '\0'; text++) {
    unsigned int digit;

    if (*text >= '0' && *text <= '9') {
      digit = *text - '0';
    } else if (*text >= 'a' && *text <= 'f') {
      digit = *text - 'a' + 10;
    } else if (*text >= 'A' && *text <= 'F') {
      digit = *text - 'A' + 10;
    } else {
      return -EINVAL;
    }

    if (digit >= base) return -EINVAL;
    if (value > (UINT64_MAX - digit) / base) return -ERANGE;
    value = value * base + digit;
  }

  *result = value;
  return 0;
}

int lcecSdoDataEncode(const char *type, const char *value, uint8_t *data, size_t *length) {
  const LCEC_SDO_DATA_TYPE_T *dataType;
  uint64_t magnitude;
  uint64_t encoded;
  unsigned int bits;
  bool negative;
  int ret;
  size_t i;

  if (length == NULL) return -EINVAL;
  *length = 0;
  if (type == NULL || value == NULL || data == NULL) return -EINVAL;

  if (strcmp(type, "bool") == 0) {
    if (strcasecmp(value, "true") == 0 || strcmp(value, "1") == 0) {
      data[0] = 1;
    } else if (strcasecmp(value, "false") == 0 || strcmp(value, "0") == 0) {
      data[0] = 0;
    } else {
      return -EINVAL;
    }
    *length = 1;
    return 0;
  }

  for (dataType = sdoDataTypes; dataType->name != NULL; dataType++) {
    if (strcmp(type, dataType->name) == 0) break;
  }
  if (dataType->name == NULL) return -EINVAL;

  negative = *value == '-';
  if (negative || *value == '+') value++;
  ret = parseMagnitude(value, &magnitude);
  if (ret < 0) return ret;

  bits = dataType->length * 8;
  if (dataType->is_signed) {
    uint64_t negativeLimit = UINT64_C(1) << (bits - 1);

    if (negative) {
      if (magnitude > negativeLimit) return -ERANGE;
      encoded = UINT64_C(0) - magnitude;
    } else {
      if (magnitude >= negativeLimit) return -ERANGE;
      encoded = magnitude;
    }
  } else {
    if (negative) return -ERANGE;
    if (bits < 64 && magnitude > (UINT64_C(1) << bits) - 1) return -ERANGE;
    encoded = magnitude;
  }

  for (i = 0; i < dataType->length; i++) {
    data[i] = (encoded >> (i * 8)) & 0xff;
  }
  *length = dataType->length;
  return 0;
}
