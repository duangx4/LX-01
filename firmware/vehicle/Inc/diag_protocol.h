#ifndef DIAG_PROTOCOL_H
#define DIAG_PROTOCOL_H
#include <stdint.h>
typedef struct { const char *name; uint8_t code; uint8_t length; } DiagRead;
typedef struct { int64_t value; uint32_t aux; } DiagValue;
const DiagRead *diag_read_find(const char *name);
int diag_decode(const DiagRead *field, const uint8_t *data, uint32_t length, DiagValue *out);
int diag_protocol_selftest(void);
#endif
