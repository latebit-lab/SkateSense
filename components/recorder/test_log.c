/*
 * test_log.c
 *
 * Model test log on LittleFS. See test_log.h.
 */

#include "test_log.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "esp_log.h"

static const char TAG[] = "test_log";

esp_err_t test_log_prepare(const char *header, bool *rotated)
{
	*rotated = false;
	FILE *f = fopen(TEST_LOG_PATH, "r");
	if (f == NULL)
	{
		return ESP_OK;	// no log yet: created with this header on the first row
	}
	char first[TEST_LOG_LINE_MAX];
	const bool have = fgets(first, sizeof(first), f) != NULL;
	fclose(f);
	if (have)
	{
		first[strcspn(first, "\r\n")] = '\0';
		if (strcmp(first, header) == 0)
		{
			return ESP_OK;
		}
	}
	// Another model (or a damaged first line): keep the old log aside.
	remove(TEST_LOG_PREV_PATH);
	if (rename(TEST_LOG_PATH, TEST_LOG_PREV_PATH) != 0)
	{
		ESP_LOGE(TAG, "Renaming the old log failed: errno %d", errno);
		return ESP_FAIL;
	}
	*rotated = true;
	ESP_LOGW(TAG, "Test log header changed (new model) - old log kept as %s", TEST_LOG_PREV_PATH);
	return ESP_OK;
}

FILE *test_log_open(const char *header)
{
	FILE *f = fopen(TEST_LOG_PATH, "a");
	if (f == NULL)
	{
		ESP_LOGE(TAG, "Opening %s failed: errno %d", TEST_LOG_PATH, errno);
		return NULL;
	}
	if (ftell(f) == 0 && fprintf(f, "%s\n", header) <= 0)
	{
		ESP_LOGE(TAG, "Writing the test log header failed: errno %d", errno);
		fclose(f);
		return NULL;
	}
	return f;
}

esp_err_t test_log_close(FILE *f)
{
	bool ok = !ferror(f) && fflush(f) == 0 && fsync(fileno(f)) == 0;
	if (fclose(f) != 0)
	{
		ok = false;
	}
	if (!ok)
	{
		ESP_LOGE(TAG, "Writing the test log failed: errno %d", errno);
		return ESP_FAIL;
	}
	return ESP_OK;
}

void test_log_stats(size_t *rows, size_t *bytes)
{
	*rows = 0;
	*bytes = 0;
	FILE *f = fopen(TEST_LOG_PATH, "r");
	if (f == NULL)
	{
		return;
	}
	char buf[256];
	size_t lines = 0, n;
	while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
	{
		for (size_t i = 0; i < n; i++)
		{
			lines += (buf[i] == '\n');
		}
		*bytes += n;
	}
	fclose(f);
	*rows = (lines > 0) ? lines - 1 : 0;	// minus the header
}

esp_err_t test_log_clear(void)
{
	if (remove(TEST_LOG_PATH) != 0 && errno != ENOENT)
	{
		ESP_LOGE(TAG, "Removing %s failed: errno %d", TEST_LOG_PATH, errno);
		return ESP_FAIL;
	}
	remove(TEST_LOG_PREV_PATH);
	return ESP_OK;
}
