/*
 * sense_base64.c
 */

#include "sense_base64.h"

#include <stdbool.h>

static const char ALPHABET[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

size_t sense_base64_encode(const uint8_t *in, size_t len, char *out, size_t out_cap)
{
	const size_t need = SENSE_BASE64_ENCODED_LEN(len);
	if (out_cap < need + 1)
	{
		return 0;
	}
	size_t o = 0;
	size_t i = 0;
	for (; i + 2 < len; i += 3)
	{
		const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
		out[o++] = ALPHABET[(v >> 18) & 0x3F];
		out[o++] = ALPHABET[(v >> 12) & 0x3F];
		out[o++] = ALPHABET[(v >> 6) & 0x3F];
		out[o++] = ALPHABET[v & 0x3F];
	}
	if (i < len)
	{
		uint32_t v = (uint32_t)in[i] << 16;
		if (i + 1 < len)
		{
			v |= (uint32_t)in[i + 1] << 8;
		}
		out[o++] = ALPHABET[(v >> 18) & 0x3F];
		out[o++] = ALPHABET[(v >> 12) & 0x3F];
		out[o++] = (i + 1 < len) ? ALPHABET[(v >> 6) & 0x3F] : '=';
		out[o++] = '=';
	}
	out[o] = '\0';
	return o;
}

static int decode_char(char c)
{
	if (c >= 'A' && c <= 'Z') return c - 'A';
	if (c >= 'a' && c <= 'z') return c - 'a' + 26;
	if (c >= '0' && c <= '9') return c - '0' + 52;
	if (c == '+') return 62;
	if (c == '/') return 63;
	return -1;
}

int sense_base64_decode(const char *in, size_t len, uint8_t *out, size_t out_cap)
{
	if ((len % 4) != 0)
	{
		return -1;
	}
	size_t o = 0;
	for (size_t i = 0; i < len; i += 4)
	{
		const int a = decode_char(in[i]);
		const int b = decode_char(in[i + 1]);
		const bool pad2 = (in[i + 2] == '=');
		const bool pad3 = (in[i + 3] == '=');
		const int c = pad2 ? 0 : decode_char(in[i + 2]);
		const int d = pad3 ? 0 : decode_char(in[i + 3]);
		if (a < 0 || b < 0 || c < 0 || d < 0 || (pad2 && !pad3) || ((pad2 || pad3) && i + 4 != len))
		{
			return -1;
		}
		const uint32_t v = ((uint32_t)a << 18) | ((uint32_t)b << 12) | ((uint32_t)c << 6) | (uint32_t)d;
		const size_t n = pad2 ? 1 : (pad3 ? 2 : 3);
		if (o + n > out_cap)
		{
			return -1;
		}
		out[o++] = (uint8_t)(v >> 16);
		if (n > 1) out[o++] = (uint8_t)(v >> 8);
		if (n > 2) out[o++] = (uint8_t)v;
	}
	return (int)o;
}
