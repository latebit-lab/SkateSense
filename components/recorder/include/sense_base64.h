/*
 * sense_base64.h
 *
 * Standard base64 (RFC 4648, with padding) used for the compact sample
 * payload in dataset.jsonl ("data_b64") and decoded again by the export.
 */

#ifndef RECORDER_SENSE_BASE64_H_
#define RECORDER_SENSE_BASE64_H_

#include <stddef.h>
#include <stdint.h>

#define SENSE_BASE64_ENCODED_LEN(n)	((((n) + 2) / 3) * 4)

/** Encodes @p len bytes; writes a NUL-terminated string. @return chars written (excl. NUL) or 0 if out_cap is too small. */
size_t sense_base64_encode(const uint8_t *in, size_t len, char *out, size_t out_cap);

/** Decodes @p len chars. @return bytes written, or -1 on invalid input / too small out_cap. */
int sense_base64_decode(const char *in, size_t len, uint8_t *out, size_t out_cap);

#endif /* RECORDER_SENSE_BASE64_H_ */
