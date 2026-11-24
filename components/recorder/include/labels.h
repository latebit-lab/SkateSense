/*
 * labels.h
 *
 * Label catalog: the vocabularies offered by the web app (trick dropdown,
 * quality buttons, obstacle select). Nothing is hardcoded in
 * C: each category is a runtime list, edited from the web app
 * (Settings -> Labels) and persisted in NVS. The Kconfig strings
 * RECORDER_DEFAULT_* only seed a category the first time (or on "reset
 * to defaults").
 *
 * Riding variants are part of the trick name (e.g. "fakie_kickflip",
 * "nollie_ollie"). The rider's stance (regular / goofy) is not a label
 * category but a fixed session field (recorder.h). Obstacles
 * start as just "flat"; riders add their own (pyramid, quarter, ...).
 *
 * Samples store label *names*, never catalog positions, so removing or
 * re-ordering a label never changes existing data; a name that is no
 * longer in the catalog still shows up in counters and exports.
 *
 * Names are identifiers: 1..LABEL_NAME_MAX-1 chars of [a-z0-9_], because
 * they end up in Edge Impulse file names ("<trick>.<id>.csv").
 *
 * Thread safety: all functions are safe to call from any task (internal
 * mutex). Mutations are expected to come from recorder_task only (HTTP
 * handlers post recorder commands), so they are serialized with dataset
 * changes.
 */

#ifndef RECORDER_LABELS_H_
#define RECORDER_LABELS_H_

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LABEL_NAME_MAX			24		// including the terminating NUL
#define LABELS_MAX_PER_CAT		32

typedef enum {
	LABEL_CAT_TRICK = 0,	// Edge Impulse class
	LABEL_CAT_QUALITY,		// landing quality, metadata
	LABEL_CAT_OBSTACLE,		// where the trick was done, metadata
	LABEL_CAT_COUNT
} label_cat_t;

typedef char label_name_t[LABEL_NAME_MAX];

/** Loads every category from NVS, seeding missing ones from Kconfig. */
esp_err_t labels_init(void);

/** "trick", "quality", "obstacle". */
const char *labels_cat_str(label_cat_t cat);

/** Category for a name as returned by labels_cat_str(), or -1. */
int labels_cat_parse(const char *name);

/** true if @p name is a syntactically valid label name. */
bool labels_name_valid(const char *name);

/** true if @p name is currently in the category. */
bool labels_contains(label_cat_t cat, const char *name);

/** Copies the category (in display order). @return number of names. */
size_t labels_get(label_cat_t cat, label_name_t *out, size_t max);

/** Copies the first name of the category into @p out ("" if empty). */
void labels_first(label_cat_t cat, label_name_t out);

/**
 * Appends a name and persists the category.
 * @return ESP_ERR_INVALID_ARG (bad name), ESP_ERR_INVALID_STATE (duplicate),
 *         ESP_ERR_NO_MEM (category full), or the NVS error.
 */
esp_err_t labels_add(label_cat_t cat, const char *name);

/**
 * Removes a name and persists the category. A category always keeps at
 * least one name (ESP_ERR_INVALID_STATE otherwise); ESP_ERR_NOT_FOUND if absent.
 */
esp_err_t labels_remove(label_cat_t cat, const char *name);

/**
 * Replaces the order of a category (e.g. after drag & drop in the web app)
 * and persists it. @p names must be a permutation of the current list,
 * otherwise ESP_ERR_INVALID_STATE (e.g. the list changed meanwhile).
 */
esp_err_t labels_set_order(label_cat_t cat, const label_name_t *names, size_t count);

/** Replaces the category with its Kconfig seed and persists it. */
esp_err_t labels_reset(label_cat_t cat);

#ifdef __cplusplus
}
#endif

#endif /* RECORDER_LABELS_H_ */
