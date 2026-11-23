/*
 * dataset_store.c
 *
 * See dataset_store.h.
 */

#include "dataset_store.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_littlefs.h"
#include "esp_log.h"

static const char TAG[] = "store";

#define STDIO_BUF_SIZE	4096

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

size_t store_file_size(void)
{
	struct stat st;
	if (stat(STORE_DATASET_PATH, &st) != 0)
	{
		return 0;
	}
	return (size_t)st.st_size;
}

esp_err_t store_append(const char *data, size_t len, size_t expected_size)
{
	FILE *f = fopen(STORE_DATASET_PATH, "a");
	if (f == NULL)
	{
		ESP_LOGE(TAG, "fopen(%s, a): errno %d", STORE_DATASET_PATH, errno);
		return ESP_FAIL;
	}
	const size_t written = fwrite(data, 1, len, f);
	int rc = fflush(f);
	if (rc == 0)
	{
		rc = fsync(fileno(f));
	}
	const int close_rc = fclose(f);

	if (written != len || rc != 0 || close_rc != 0)
	{
		ESP_LOGE(TAG, "Append of %u bytes failed (wrote %u, errno %d) - filesystem full?",
				(unsigned)len, (unsigned)written, errno);
		// Do not leave a torn line behind.
		if (store_file_size() != expected_size)
		{
			store_truncate(expected_size);
		}
		return ESP_ERR_NO_MEM;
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

esp_err_t store_read_at(uint32_t offset, char *buf, size_t len)
{
	FILE *f = fopen(STORE_DATASET_PATH, "r");
	if (f == NULL)
	{
		return ESP_ERR_NOT_FOUND;
	}
	esp_err_t err = ESP_OK;
	if (fseek(f, (long)offset, SEEK_SET) != 0 || fread(buf, 1, len, f) != len)
	{
		err = ESP_ERR_INVALID_SIZE;
	}
	fclose(f);
	return err;
}

esp_err_t store_scan(char *buf, size_t cap, store_line_cb_t cb, void *ctx, size_t *valid_end)
{
	*valid_end = 0;
	FILE *f = fopen(STORE_DATASET_PATH, "r");
	if (f == NULL)
	{
		return ESP_OK;	// no dataset yet
	}
	setvbuf(f, NULL, _IOFBF, STDIO_BUF_SIZE);

	uint32_t offset = 0;
	while (fgets(buf, (int)cap, f) != NULL)
	{
		size_t len = strlen(buf);
		if (len > 0 && buf[len - 1] == '\n')
		{
			const uint32_t line_off = offset;
			offset += (uint32_t)len;
			*valid_end = offset;
			if (!cb(buf, len, line_off, ctx))
			{
				break;
			}
			continue;
		}
		if (feof(f))
		{
			ESP_LOGW(TAG, "Torn last line at offset %u (%u bytes, no newline)", (unsigned)offset, (unsigned)len);
			break;
		}
		// Line longer than the buffer: skip to its end.
		int c;
		while ((c = fgetc(f)) != EOF && c != '\n')
		{
			len++;
		}
		if (c == EOF)
		{
			ESP_LOGW(TAG, "Torn oversized last line at offset %u", (unsigned)offset);
			break;
		}
		len++;	// the newline
		ESP_LOGW(TAG, "Skipping oversized line at offset %u (%u bytes)", (unsigned)offset, (unsigned)len);
		offset += (uint32_t)len;
		*valid_end = offset;
	}
	fclose(f);
	return ESP_OK;
}

esp_err_t store_rewrite(char *buf, size_t cap, store_keep_cb_t keep, void *ctx)
{
	FILE *in = fopen(STORE_DATASET_PATH, "r");
	if (in == NULL)
	{
		return ESP_ERR_NOT_FOUND;
	}
	FILE *out = fopen(STORE_TMP_PATH, "w");
	if (out == NULL)
	{
		fclose(in);
		return ESP_FAIL;
	}
	setvbuf(in, NULL, _IOFBF, STDIO_BUF_SIZE);

	esp_err_t err = ESP_OK;
	size_t kept = 0, dropped = 0;
	while (fgets(buf, (int)cap, in) != NULL)
	{
		const size_t len = strlen(buf);
		if (len == 0 || buf[len - 1] != '\n')
		{
			dropped++;	// torn or oversized: never copied
			if (!feof(in))
			{
				int c;
				while ((c = fgetc(in)) != EOF && c != '\n') { }
			}
			continue;
		}
		if (!keep(buf, len, ctx))
		{
			dropped++;
			continue;
		}
		if (fwrite(buf, 1, len, out) != len)
		{
			ESP_LOGE(TAG, "Rewrite: write failed (errno %d)", errno);
			err = ESP_ERR_NO_MEM;
			break;
		}
		kept++;
	}
	fclose(in);
	if (fflush(out) != 0 || fsync(fileno(out)) != 0)
	{
		err = ESP_FAIL;
	}
	fclose(out);

	if (err != ESP_OK)
	{
		unlink(STORE_TMP_PATH);
		return err;
	}
	// LittleFS rename replaces the destination atomically.
	if (rename(STORE_TMP_PATH, STORE_DATASET_PATH) != 0)
	{
		ESP_LOGE(TAG, "Rewrite: rename failed (errno %d)", errno);
		unlink(STORE_TMP_PATH);
		return ESP_FAIL;
	}
	ESP_LOGI(TAG, "Rewrite done: %u lines kept, %u dropped", (unsigned)kept, (unsigned)dropped);
	return ESP_OK;
}

esp_err_t store_clear(void)
{
	if (unlink(STORE_DATASET_PATH) != 0 && errno != ENOENT)
	{
		ESP_LOGE(TAG, "unlink: errno %d", errno);
		return ESP_FAIL;
	}
	return ESP_OK;
}
