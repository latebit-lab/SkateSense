/*
 * dataset_store.c
 *
 * Binary record store on LittleFS. See dataset_store.h for the format.
 */

#include "dataset_store.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_rom_crc.h"

static const char TAG[] = "store";

#define STDIO_BUF_SIZE		4096
#define RESYNC_CHUNK		512
#define HDR_SIZE			sizeof(store_rec_hdr_t)

esp_err_t store_mount(void)
{
	const esp_vfs_littlefs_conf_t conf = {
		.base_path = STORE_BASE_PATH,
		.partition_label = STORE_PARTITION_LABEL,
		.format_if_mount_failed = true,
		.dont_mount = false,
	};
	esp_err_t err = esp_vfs_littlefs_register(&conf);
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "Mounting LittleFS partition '%s' failed: %s", STORE_PARTITION_LABEL, esp_err_to_name(err));
		return err;
	}
	size_t total = 0, used = 0;
	err = store_info(&total, &used);
	if (err == ESP_OK)
	{
		ESP_LOGI(TAG, "LittleFS mounted at %s: %u KB used of %u KB", STORE_BASE_PATH,
				(unsigned)(used / 1024), (unsigned)(total / 1024));
	}
	return err;
}

esp_err_t store_info(size_t *total_bytes, size_t *used_bytes)
{
	return esp_littlefs_info(STORE_PARTITION_LABEL, total_bytes, used_bytes);
}

size_t store_path_size(const char *path)
{
	struct stat st;
	if (stat(path, &st) != 0)
	{
		return 0;
	}
	return (size_t)st.st_size;
}

size_t store_file_size(void)
{
	return store_path_size(STORE_DATASET_PATH);
}

static uint32_t record_crc(const void *meta, size_t meta_len, const void *data, size_t data_len)
{
	uint32_t crc = 0;
	if (meta_len > 0)
	{
		crc = esp_rom_crc32_le(crc, meta, meta_len);
	}
	if (data_len > 0)
	{
		crc = esp_rom_crc32_le(crc, data, data_len);
	}
	return crc;
}

/** Header sanity: magic, version, type and lengths within the limits. */
static bool hdr_plausible(const store_rec_hdr_t *h)
{
	if (h->magic != STORE_REC_MAGIC || h->version != STORE_REC_VERSION ||
		h->meta_len > STORE_META_MAX || h->data_len > STORE_DATA_MAX)
	{
		return false;
	}
	if (h->type == STORE_REC_TOMBSTONE)
	{
		return h->meta_len == 0 && h->data_len == 0;
	}
	return h->type == STORE_REC_SAMPLE && h->meta_len > 0;
}

/**
 * Reads and fully verifies the record at @p off of an open file.
 * @return ESP_OK, ESP_ERR_INVALID_SIZE (bad header / does not fit the file),
 *         ESP_ERR_INVALID_CRC, or ESP_FAIL (I/O).
 */
static esp_err_t read_record_f(FILE *f, uint32_t off, size_t file_size, store_rec_hdr_t *h,
							   char *meta, size_t meta_cap, uint8_t *data, size_t data_cap)
{
	if ((size_t)off + HDR_SIZE > file_size || fseek(f, (long)off, SEEK_SET) != 0 || fread(h, 1, HDR_SIZE, f) != HDR_SIZE)
	{
		return ESP_ERR_INVALID_SIZE;
	}
	if (!hdr_plausible(h) || (size_t)off + HDR_SIZE + h->meta_len + h->data_len > file_size ||
		(size_t)h->meta_len + 1 > meta_cap || h->data_len > data_cap)
	{
		return ESP_ERR_INVALID_SIZE;
	}
	if ((h->meta_len > 0 && fread(meta, 1, h->meta_len, f) != h->meta_len) ||
		(h->data_len > 0 && fread(data, 1, h->data_len, f) != h->data_len))
	{
		return ESP_FAIL;
	}
	meta[h->meta_len] = '\0';
	if (record_crc(meta, h->meta_len, data, h->data_len) != h->crc32)
	{
		return ESP_ERR_INVALID_CRC;
	}
	return ESP_OK;
}

/**
 * Searches from @p from for the next offset holding a fully valid record.
 * @return that offset, or -1 if there is none.
 */
static long resync(FILE *f, uint32_t from, size_t file_size, char *meta, size_t meta_cap,
				   uint8_t *data, size_t data_cap)
{
	static const uint8_t magic[4] = { 0x53, 0x53, 0x4B, 0x31 };	// STORE_REC_MAGIC, little-endian
	uint8_t chunk[RESYNC_CHUNK];
	size_t pos = from;
	while (pos + HDR_SIZE <= file_size)
	{
		if (fseek(f, (long)pos, SEEK_SET) != 0)
		{
			return -1;
		}
		const size_t n = fread(chunk, 1, sizeof(chunk), f);
		if (n < sizeof(magic))
		{
			return -1;
		}
		for (size_t i = 0; i + sizeof(magic) <= n; i++)
		{
			if (memcmp(&chunk[i], magic, sizeof(magic)) != 0)
			{
				continue;
			}
			store_rec_hdr_t h;
			if (read_record_f(f, (uint32_t)(pos + i), file_size, &h, meta, meta_cap, data, data_cap) == ESP_OK)
			{
				return (long)(pos + i);
			}
		}
		pos += n - (sizeof(magic) - 1);	// overlap so a magic split across chunks is found
	}
	return -1;
}

esp_err_t store_append_record(store_rec_type_t type, uint32_t id, const char *meta, size_t meta_len,
							  const void *data, size_t data_len, size_t expected_size, size_t *rec_len)
{
	if (meta_len > STORE_META_MAX || data_len > STORE_DATA_MAX)
	{
		return ESP_ERR_INVALID_SIZE;
	}
	const store_rec_hdr_t h = {
		.magic = STORE_REC_MAGIC,
		.type = (uint8_t)type,
		.version = STORE_REC_VERSION,
		.meta_len = (uint16_t)meta_len,
		.id = id,
		.data_len = (uint32_t)data_len,
		.crc32 = record_crc(meta, meta_len, data, data_len),
	};

	FILE *f = fopen(STORE_DATASET_PATH, "a");
	if (f == NULL)
	{
		ESP_LOGE(TAG, "fopen(%s, a): errno %d", STORE_DATASET_PATH, errno);
		return ESP_FAIL;
	}
	bool ok = fwrite(&h, 1, HDR_SIZE, f) == HDR_SIZE &&
			  (meta_len == 0 || fwrite(meta, 1, meta_len, f) == meta_len) &&
			  (data_len == 0 || fwrite(data, 1, data_len, f) == data_len);
	ok = ok && fflush(f) == 0 && fsync(fileno(f)) == 0;
	ok = (fclose(f) == 0) && ok;

	if (!ok)
	{
		ESP_LOGE(TAG, "Append of record %u (%u bytes) failed, errno %d - filesystem full?",
				(unsigned)id, (unsigned)(HDR_SIZE + meta_len + data_len), errno);
		// Do not leave a torn record behind.
		if (store_file_size() != expected_size)
		{
			store_truncate(expected_size);
		}
		return ESP_ERR_NO_MEM;
	}
	if (rec_len != NULL)
	{
		*rec_len = HDR_SIZE + meta_len + data_len;
	}
	return ESP_OK;
}

esp_err_t store_truncate(size_t len)
{
	if (truncate(STORE_DATASET_PATH, (off_t)len) != 0)
	{
		ESP_LOGE(TAG, "truncate(%u): errno %d", (unsigned)len, errno);
		return ESP_FAIL;
	}
	return ESP_OK;
}

esp_err_t store_read_record(uint32_t offset, store_rec_hdr_t *hdr, char *meta, size_t meta_cap,
							uint8_t *data, size_t data_cap)
{
	const size_t size = store_file_size();
	FILE *f = fopen(STORE_DATASET_PATH, "r");
	if (f == NULL)
	{
		return ESP_ERR_NOT_FOUND;
	}
	esp_err_t err = read_record_f(f, offset, size, hdr, meta, meta_cap, data, data_cap);
	fclose(f);
	return err;
}

esp_err_t store_scan(char *meta, size_t meta_cap, uint8_t *data, size_t data_cap,
					 store_rec_cb_t cb, void *ctx, store_scan_result_t *res)
{
	memset(res, 0, sizeof(*res));
	const size_t size = store_file_size();
	FILE *f = fopen(STORE_DATASET_PATH, "r");
	if (f == NULL)
	{
		return ESP_OK;	// no dataset yet
	}
	setvbuf(f, NULL, _IOFBF, STDIO_BUF_SIZE);

	uint32_t off = 0;
	while ((size_t)off + HDR_SIZE <= size)
	{
		store_rec_hdr_t h;
		const esp_err_t err = read_record_f(f, off, size, &h, meta, meta_cap, data, data_cap);
		if (err == ESP_OK)
		{
			const uint32_t rec_len = (uint32_t)(HDR_SIZE + h.meta_len + h.data_len);
			res->records++;
			res->valid_end = off + rec_len;
			if (!cb(&h, meta, data, off, rec_len, ctx))
			{
				break;
			}
			off += rec_len;
			continue;
		}
		if (err == ESP_ERR_INVALID_CRC)
		{
			// Header intact, content damaged: skip exactly this record.
			ESP_LOGW(TAG, "CRC error in record %u at offset %u - skipped", (unsigned)h.id, (unsigned)off);
			res->bad_records++;
			off += (uint32_t)(HDR_SIZE + h.meta_len + h.data_len);
			continue;
		}
		// Corrupt header or a record that does not fit: torn tail, or garbage
		// in the middle. Look for the next valid record.
		const long next = resync(f, off + 1, size, meta, meta_cap, data, data_cap);
		if (next < 0)
		{
			ESP_LOGW(TAG, "No valid record after offset %u (%u bytes left: torn tail?)",
					(unsigned)off, (unsigned)(size - off));
			break;
		}
		ESP_LOGW(TAG, "Skipped %u corrupt bytes at offset %u", (unsigned)(next - off), (unsigned)off);
		res->skipped_bytes += (uint32_t)(next - off);
		off = (uint32_t)next;
	}
	fclose(f);
	return ESP_OK;
}

typedef struct {
	FILE *out;
	store_keep_cb_t keep;
	void *ctx;
	bool failed;
	uint32_t kept;
	uint32_t dropped;
} rewrite_ctx_t;

static bool rewrite_cb(const store_rec_hdr_t *h, const char *meta, const uint8_t *data,
					   uint32_t offset, uint32_t rec_len, void *arg)
{
	(void)offset;
	(void)rec_len;
	rewrite_ctx_t *rc = arg;
	if (!rc->keep(h, meta, rc->ctx))
	{
		rc->dropped++;
		return true;
	}
	if (fwrite(h, 1, HDR_SIZE, rc->out) != HDR_SIZE ||
		(h->meta_len > 0 && fwrite(meta, 1, h->meta_len, rc->out) != h->meta_len) ||
		(h->data_len > 0 && fwrite(data, 1, h->data_len, rc->out) != h->data_len))
	{
		ESP_LOGE(TAG, "Rewrite: write failed (errno %d)", errno);
		rc->failed = true;
		return false;
	}
	rc->kept++;
	return true;
}

esp_err_t store_rewrite(char *meta, size_t meta_cap, uint8_t *data, size_t data_cap,
						store_keep_cb_t keep, void *ctx)
{
	rewrite_ctx_t rc = { .keep = keep, .ctx = ctx };
	rc.out = fopen(STORE_TMP_PATH, "w");
	if (rc.out == NULL)
	{
		return ESP_FAIL;
	}
	store_scan_result_t res;
	esp_err_t err = store_scan(meta, meta_cap, data, data_cap, rewrite_cb, &rc, &res);
	if (fflush(rc.out) != 0 || fsync(fileno(rc.out)) != 0)
	{
		rc.failed = true;
	}
	fclose(rc.out);

	if (err != ESP_OK || rc.failed)
	{
		unlink(STORE_TMP_PATH);
		return (err != ESP_OK) ? err : ESP_ERR_NO_MEM;
	}
	// LittleFS rename replaces the destination atomically.
	if (rename(STORE_TMP_PATH, STORE_DATASET_PATH) != 0)
	{
		ESP_LOGE(TAG, "Rewrite: rename failed (errno %d)", errno);
		unlink(STORE_TMP_PATH);
		return ESP_FAIL;
	}
	ESP_LOGI(TAG, "Rewrite done: %u records kept, %u dropped, %u CRC errors, %u garbage bytes",
			(unsigned)rc.kept, (unsigned)rc.dropped, (unsigned)res.bad_records, (unsigned)res.skipped_bytes);
	return ESP_OK;
}

esp_err_t store_remove(const char *path)
{
	if (unlink(path) != 0 && errno != ENOENT)
	{
		ESP_LOGE(TAG, "unlink(%s): errno %d", path, errno);
		return ESP_FAIL;
	}
	return ESP_OK;
}

esp_err_t store_clear(void)
{
	return store_remove(STORE_DATASET_PATH);
}

esp_err_t store_legacy_scan(char *buf, size_t cap, store_line_cb_t cb, void *ctx)
{
	FILE *f = fopen(STORE_LEGACY_PATH, "r");
	if (f == NULL)
	{
		return ESP_ERR_NOT_FOUND;
	}
	setvbuf(f, NULL, _IOFBF, STDIO_BUF_SIZE);
	while (fgets(buf, (int)cap, f) != NULL)
	{
		const size_t len = strlen(buf);
		if (len == 0 || buf[len - 1] != '\n')
		{
			// Torn last line or a line longer than the buffer: skip to its end.
			int c;
			while ((c = fgetc(f)) != EOF && c != '\n') { }
			ESP_LOGW(TAG, "Legacy file: skipping a torn or oversized line");
			continue;
		}
		if (!cb(buf, len, ctx))
		{
			break;
		}
	}
	fclose(f);
	return ESP_OK;
}
