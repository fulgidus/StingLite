/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include "scan_saved.h"

#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "nvs.h"

static const char space[] = "scan";

struct kept {
	struct scan_place place;
	uint8_t build[8];	/* the image's hash: another build may lay out struct cell in another way */
	uint16_t cell_bytes;
};

static void key_of(int i, char key[8]) { (void)snprintf(key, 8, "c%d", i); }

static bool full; /* no room for this scan: it is not kept, the crystal value and the settings need the space */

/* board_xtal_load() has started the NVS. NVS skips a value that is already there. */
static int put(const char *key, const void *p, size_t n)
{
	nvs_handle_t h;
	if (full || nvs_open(space, NVS_READWRITE, &h) != ESP_OK) return -1;
	esp_err_t err = nvs_set_blob(h, key, p, n);
	if (err == ESP_OK) err = nvs_commit(h);
	if (err == ESP_ERR_NVS_NOT_ENOUGH_SPACE) {
		full = true;
		printf("scan: no SD card and no room in the flash: a restart will lose this scan\n");
		if (nvs_erase_all(h) == ESP_OK) (void)nvs_commit(h);
	}
	nvs_close(h);
	return err == ESP_OK ? 0 : -1;
}

int scan_saved_cell(int i, const struct cell *c)
{
	char key[8];
	key_of(i, key);
	return put(key, c, sizeof(*c));
}

static void stamp(struct kept *k)
{
	memcpy(k->build, esp_app_get_description()->app_elf_sha256, sizeof(k->build));
	k->cell_bytes = sizeof(struct cell);
}

int scan_saved_place(const struct scan_place *p)
{
	struct kept k;
	memset(&k, 0, sizeof(k));
	k.place = *p;
	stamp(&k);
	return put("place", &k, sizeof(k));
}

static bool ours(const struct kept *k, int max)
{
	struct kept now;
	stamp(&now);
	return !memcmp(k->build, now.build, sizeof(k->build)) && k->cell_bytes == now.cell_bytes && k->place.n >= 0 && k->place.n <= max &&
	       (k->place.next_khz > 0 || k->place.pass > 0);
}

bool scan_saved_write(FILE *f, const struct cell *cells, const struct scan_place *p)
{
	struct kept k;
	memset(&k, 0, sizeof(k));
	k.place = *p;
	stamp(&k);
	return fwrite(&k, sizeof(k), 1, f) == 1 && (p->n == 0 || fwrite(cells, sizeof(*cells), (size_t)p->n, f) == (size_t)p->n);
}

bool scan_saved_read(FILE *f, struct cell *out, int max, struct scan_place *p)
{
	struct kept k;
	if (fread(&k, sizeof(k), 1, f) != 1 || !ours(&k, max) || fread(out, sizeof(*out), (size_t)k.place.n, f) != (size_t)k.place.n) return false;
	*p = k.place;
	return true;
}

bool scan_saved_load(struct cell *out, int max, struct scan_place *p)
{
	struct kept k;
	nvs_handle_t h;
	size_t n = sizeof(k);
	if (nvs_open(space, NVS_READONLY, &h) != ESP_OK) return false;
	bool ok = nvs_get_blob(h, "place", &k, &n) == ESP_OK && n == sizeof(k) && ours(&k, max);
	for (int i = 0; ok && i < k.place.n; i++) {
		char key[8];
		key_of(i, key);
		n = sizeof(*out);
		ok = nvs_get_blob(h, key, &out[i], &n) == ESP_OK && n == sizeof(*out);
	}
	nvs_close(h);
	if (ok) *p = k.place;
	return ok;
}

void scan_saved_clear(void)
{
	nvs_handle_t h;
	full = false;
	if (nvs_open(space, NVS_READWRITE, &h) != ESP_OK) return;
	if (nvs_erase_all(h) == ESP_OK) (void)nvs_commit(h);
	nvs_close(h);
}
