/*
 * labels.c
 *
 * Runtime label catalog persisted in NVS (one blob per category, via the
 * flash_storage component). See labels.h.
 */

#include "labels.h"

#include <ctype.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

#include "nvs_utils.h"

static const char TAG[] = "labels";

#define LABEL_LIST_VERSION	1

typedef struct {
	uint8_t version;
	uint8_t count;
	label_name_t names[LABELS_MAX_PER_CAT];
} label_list_t;

static const char *const CAT_NAMES[LABEL_CAT_COUNT] = { "trick", "quality", "obstacle" };
static const char *const NVS_KEYS[LABEL_CAT_COUNT] = { "lbl_trick", "lbl_quality", "lbl_obstacle" };
static const char *const SEEDS[LABEL_CAT_COUNT] = {
	CONFIG_RECORDER_DEFAULT_TRICKS,
	CONFIG_RECORDER_DEFAULT_QUALITIES,
	CONFIG_RECORDER_DEFAULT_OBSTACLES,
};

static SemaphoreHandle_t s_mutex;
static label_list_t s_lists[LABEL_CAT_COUNT];	// guarded by s_mutex

static bool cat_valid(label_cat_t cat)
{
	return (int)cat >= 0 && cat < LABEL_CAT_COUNT;
}

bool labels_name_valid(const char *name)
{
	if (name == NULL)
	{
		return false;
	}
	const size_t len = strnlen(name, LABEL_NAME_MAX);
	if (len == 0 || len >= LABEL_NAME_MAX)
	{
		return false;
	}
	for (size_t i = 0; i < len; i++)
	{
		const char c = name[i];
		if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_'))
		{
			return false;
		}
	}
	return true;
}

static int find_locked(const label_list_t *list, const char *name)
{
	for (int i = 0; i < list->count; i++)
	{
		if (strcmp(list->names[i], name) == 0)
		{
			return i;
		}
	}
	return -1;
}

/** Fills @p list from a comma-separated Kconfig seed (spaces trimmed, lower-cased). */
static void seed_list(label_cat_t cat, label_list_t *list)
{
	memset(list, 0, sizeof(*list));
	list->version = LABEL_LIST_VERSION;

	const char *p = SEEDS[cat];
	while (*p != '\0' && list->count < LABELS_MAX_PER_CAT)
	{
		while (*p == ' ' || *p == ',') p++;
		label_name_t name = { 0 };
		size_t n = 0;
		while (*p != '\0' && *p != ',')
		{
			if (*p != ' ' && n < LABEL_NAME_MAX - 1)
			{
				name[n++] = (char)tolower((unsigned char)*p);
			}
			p++;
		}
		if (n == 0)
		{
			continue;
		}
		if (!labels_name_valid(name) || find_locked(list, name) >= 0)
		{
			ESP_LOGW(TAG, "Ignoring invalid/duplicate %s seed '%s'", CAT_NAMES[cat], name);
			continue;
		}
		strcpy(list->names[list->count++], name);
	}
	if (list->count == 0)
	{
		strcpy(list->names[0], "default");
		list->count = 1;
	}
}

static bool list_valid(const label_list_t *list)
{
	if (list->version != LABEL_LIST_VERSION || list->count == 0 || list->count > LABELS_MAX_PER_CAT)
	{
		return false;
	}
	for (int i = 0; i < list->count; i++)
	{
		if (memchr(list->names[i], '\0', LABEL_NAME_MAX) == NULL || !labels_name_valid(list->names[i]))
		{
			return false;
		}
	}
	return true;
}

static esp_err_t persist_locked(label_cat_t cat)
{
	esp_err_t err = nvs_save_data(NVS_KEYS[cat], &s_lists[cat], sizeof(s_lists[cat]));
	if (err != ESP_OK)
	{
		ESP_LOGE(TAG, "Saving %s labels to NVS failed: %s", CAT_NAMES[cat], esp_err_to_name(err));
	}
	return err;
}

esp_err_t labels_init(void)
{
	s_mutex = xSemaphoreCreateMutex();
	if (s_mutex == NULL)
	{
		return ESP_ERR_NO_MEM;
	}

	for (int c = 0; c < LABEL_CAT_COUNT; c++)
	{
		label_list_t *list = &s_lists[c];
		esp_err_t err = nvs_load_data(NVS_KEYS[c], list, sizeof(*list));
		if (err != ESP_OK || !list_valid(list))
		{
			ESP_LOGI(TAG, "Seeding %s labels from Kconfig (NVS: %s)", CAT_NAMES[c], esp_err_to_name(err));
			seed_list((label_cat_t)c, list);
			persist_locked((label_cat_t)c);	// failure is logged; the RAM copy still works
		}
		ESP_LOGI(TAG, "%u %s labels", list->count, CAT_NAMES[c]);
	}
	return ESP_OK;
}

const char *labels_cat_str(label_cat_t cat)
{
	return cat_valid(cat) ? CAT_NAMES[cat] : "?";
}

int labels_cat_parse(const char *name)
{
	if (name == NULL)
	{
		return -1;
	}
	for (int c = 0; c < LABEL_CAT_COUNT; c++)
	{
		if (strcmp(CAT_NAMES[c], name) == 0)
		{
			return c;
		}
	}
	return -1;
}

bool labels_contains(label_cat_t cat, const char *name)
{
	if (!cat_valid(cat) || name == NULL)
	{
		return false;
	}
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	const bool found = find_locked(&s_lists[cat], name) >= 0;
	xSemaphoreGive(s_mutex);
	return found;
}

size_t labels_get(label_cat_t cat, label_name_t *out, size_t max)
{
	if (!cat_valid(cat) || out == NULL)
	{
		return 0;
	}
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	size_t n = s_lists[cat].count;
	if (n > max)
	{
		n = max;
	}
	memcpy(out, s_lists[cat].names, n * sizeof(label_name_t));
	xSemaphoreGive(s_mutex);
	return n;
}

void labels_first(label_cat_t cat, label_name_t out)
{
	out[0] = '\0';
	if (!cat_valid(cat))
	{
		return;
	}
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	if (s_lists[cat].count > 0)
	{
		strcpy(out, s_lists[cat].names[0]);
	}
	xSemaphoreGive(s_mutex);
}

esp_err_t labels_add(label_cat_t cat, const char *name)
{
	if (!cat_valid(cat) || !labels_name_valid(name))
	{
		return ESP_ERR_INVALID_ARG;
	}
	esp_err_t err;
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	label_list_t *list = &s_lists[cat];
	if (find_locked(list, name) >= 0)
	{
		err = ESP_ERR_INVALID_STATE;
	}
	else if (list->count >= LABELS_MAX_PER_CAT)
	{
		err = ESP_ERR_NO_MEM;
	}
	else
	{
		strcpy(list->names[list->count++], name);
		err = persist_locked(cat);
	}
	xSemaphoreGive(s_mutex);
	if (err == ESP_OK)
	{
		ESP_LOGI(TAG, "Added %s '%s'", CAT_NAMES[cat], name);
	}
	return err;
}

esp_err_t labels_remove(label_cat_t cat, const char *name)
{
	if (!cat_valid(cat) || name == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	esp_err_t err;
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	label_list_t *list = &s_lists[cat];
	const int idx = find_locked(list, name);
	if (idx < 0)
	{
		err = ESP_ERR_NOT_FOUND;
	}
	else if (list->count <= 1)
	{
		err = ESP_ERR_INVALID_STATE;
	}
	else
	{
		memmove(&list->names[idx], &list->names[idx + 1], (size_t)(list->count - idx - 1) * sizeof(label_name_t));
		list->count--;
		memset(list->names[list->count], 0, sizeof(label_name_t));
		err = persist_locked(cat);
	}
	xSemaphoreGive(s_mutex);
	if (err == ESP_OK)
	{
		ESP_LOGI(TAG, "Removed %s '%s'", CAT_NAMES[cat], name);
	}
	return err;
}

esp_err_t labels_set_order(label_cat_t cat, const label_name_t *names, size_t count)
{
	if (!cat_valid(cat) || names == NULL)
	{
		return ESP_ERR_INVALID_ARG;
	}
	esp_err_t err = ESP_OK;
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	label_list_t *list = &s_lists[cat];

	// Must be a permutation of the current list: same size, every name
	// present, no duplicates (the list itself has none).
	bool used[LABELS_MAX_PER_CAT] = { false };
	if (count != list->count)
	{
		err = ESP_ERR_INVALID_STATE;
	}
	for (size_t i = 0; err == ESP_OK && i < count; i++)
	{
		const int idx = (memchr(names[i], '\0', LABEL_NAME_MAX) != NULL) ? find_locked(list, names[i]) : -1;
		if (idx < 0 || used[idx])
		{
			err = ESP_ERR_INVALID_STATE;
		}
		else
		{
			used[idx] = true;
		}
	}
	if (err == ESP_OK)
	{
		memcpy(list->names, names, count * sizeof(label_name_t));
		err = persist_locked(cat);
	}
	xSemaphoreGive(s_mutex);
	return err;
}

esp_err_t labels_reset(label_cat_t cat)
{
	if (!cat_valid(cat))
	{
		return ESP_ERR_INVALID_ARG;
	}
	xSemaphoreTake(s_mutex, portMAX_DELAY);
	seed_list(cat, &s_lists[cat]);
	esp_err_t err = persist_locked(cat);
	xSemaphoreGive(s_mutex);
	ESP_LOGI(TAG, "Reset %s labels to Kconfig defaults", CAT_NAMES[cat]);
	return err;
}
