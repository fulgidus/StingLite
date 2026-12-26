/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdbool.h>

#include "board_xtal.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char space[] = "board", key[] = "xtal_ppb";

/* NVS up; may_erase: a full or old-format NVS is wiped first (only when storing). Never on the Cardputer: M5Launcher and
 * its other programs keep their values in the same one. */
static bool ready(bool may_erase)
{
	esp_err_t err = nvs_flash_init();
#if CONFIG_CELL_SCAN_BOARD_CARDPUTER
	may_erase = false;
#endif
	if (may_erase && (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
		if (nvs_flash_erase() != ESP_OK) return false;
		err = nvs_flash_init();
	}
	return err == ESP_OK;
}

int board_value_load(const char *name, int32_t *v)
{
	nvs_handle_t h;
	if (!ready(false) || nvs_open(space, NVS_READONLY, &h) != ESP_OK) return -1;
	const esp_err_t err = nvs_get_i32(h, name, v);
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

int board_text_load(const char *name, char *out, size_t size)
{
	nvs_handle_t h;
	if (!ready(false) || nvs_open(space, NVS_READONLY, &h) != ESP_OK) return -1;
	const esp_err_t err = nvs_get_str(h, name, out, &size);
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

static int change(const char *name, const int32_t *v, const char *text)
{
	nvs_handle_t h;
	if (!ready(true) || nvs_open(space, NVS_READWRITE, &h) != ESP_OK) return -1;
	esp_err_t err = v ? nvs_set_i32(h, name, *v) : text ? nvs_set_str(h, name, text) : nvs_erase_key(h, name);
	if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
	if (err == ESP_OK) err = nvs_commit(h);
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

int board_value_store(const char *name, int32_t v) { return change(name, &v, NULL); }
int board_text_store(const char *name, const char *text) { return change(name, NULL, text); }
int board_value_clear(const char *name) { return change(name, NULL, NULL); }
int board_xtal_load(int32_t *ppb) { return board_value_load(key, ppb); }
int board_xtal_store(int32_t ppb) { return change(key, &ppb, NULL); }
int board_xtal_clear(void) { return change(key, NULL, NULL); }

int board_flash_use(size_t *used, size_t *total, size_t *ours)
{
	static const char *const mine[] = {space, "scan"};
	nvs_stats_t st;
	if (!ready(false) || nvs_get_stats(NULL, &st) != ESP_OK) return -1;
	*used = st.used_entries;
	*total = st.total_entries;
	*ours = 0;
	for (int i = 0; i < 2; i++) {
		nvs_handle_t h;
		size_t n = 0;
		if (nvs_open(mine[i], NVS_READONLY, &h) != ESP_OK) continue;
		if (nvs_get_used_entry_count(h, &n) == ESP_OK) *ours += n;
		nvs_close(h);
	}
	return 0;
}
