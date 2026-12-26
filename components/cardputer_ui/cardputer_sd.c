/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The Cardputer ADV's microSD card (SPI3): lines added to files in the logs' folder (stinglite unless set). Each write opens and closes its file, so
 * switching off loses nothing. The card is never formatted. */
#include "cardputer_internal.h"
#include "cardputer_pins.h"

#if defined(ESP_PLATFORM)

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

static const char mount[] = "/sd";
static sdmmc_card_t *s_card;
static bool s_bus;
static char s_folder[UI_FOLDER_MAX + 1] = "stinglite";

void cp_sd_folder(const char *name) { (void)snprintf(s_folder, sizeof(s_folder), "%s", name); }

/* The folder, made when it is missing. */
static enum ui_sd folder(void)
{
	char path[8 + UI_FOLDER_MAX];
	struct stat st;

	(void)snprintf(path, sizeof(path), "/sd/%s", s_folder);
	(void)mkdir(path, 0775);
	return stat(path, &st) == 0 && S_ISDIR(st.st_mode) ? UI_SD_OK : UI_SD_FOLDER;
}

static void unmount(void)
{
	if (s_card) (void)esp_vfs_fat_sdcard_unmount(mount, s_card);
	s_card = NULL;
}

enum ui_sd cp_sd_open(void)
{
	if (s_card) {
		if (sdmmc_get_status(s_card) == ESP_OK) return folder();
		unmount();
	}
	if (!s_bus) {
		const spi_bus_config_t bus = {.mosi_io_num = CP_SD_MOSI, .miso_io_num = CP_SD_MISO, .sclk_io_num = CP_SD_SCK,
					      .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 4096};
		if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return UI_SD_ERROR;
		s_bus = true;
	}
	sdmmc_host_t host = SDSPI_HOST_DEFAULT();
	sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
	const esp_vfs_fat_mount_config_t cfg = {.format_if_mount_failed = false, .max_files = 1};

	host.slot = SPI3_HOST;
	slot.host_id = SPI3_HOST;
	slot.gpio_cs = CP_SD_CS;
	const esp_err_t err = esp_vfs_fat_sdspi_mount(mount, &host, &slot, &cfg, &s_card);

	if (err != ESP_OK) {
		s_card = NULL;
		return err == ESP_ERR_NO_MEM ? UI_SD_MEMORY : err == ESP_FAIL ? UI_SD_ERROR : UI_SD_NONE; /* ESP_FAIL: no FAT on it */
	}
	return folder();
}

void cp_sd_close(void) { unmount(); }

bool cp_sd_add(const char *name, const char *head, const char *line)
{
	char path[24 + UI_FOLDER_MAX];

	if (!s_card) return false;
	(void)snprintf(path, sizeof(path), "/sd/%s/%s", s_folder, name);
	FILE *f = fopen(path, "a");
	bool ok = f != NULL;

	if (f) {
		(void)fseek(f, 0, SEEK_END);
		if (ftell(f) == 0) ok = fputs(head, f) >= 0;
		ok = fputs(line, f) >= 0 && ok;
		ok = fclose(f) == 0 && ok;
	}
	if (!ok) unmount(); /* taken out, or full */
	return ok;
}

enum { PATH = 44 + UI_FOLDER_MAX };

static void path_of(char path[PATH], const char *name, const char *more)
{
	(void)snprintf(path, PATH, "/sd/%s/%s%s", s_folder, name, more);
}

/* Written beside the old one first: whenever the power goes, one of the two is whole. */
bool cp_sd_save(const char *name, bool (*write)(FILE *f, void *arg), void *arg)
{
	char path[PATH], fresh[PATH];

	if (!s_card) return false;
	path_of(path, name, "");
	path_of(fresh, name, ".new");
	FILE *f = fopen(fresh, "w");
	if (!f && strchr(name, '/')) { /* the first one in its folder */
		path_of(path, name, "");
		*strrchr(path, '/') = '\0';
		(void)mkdir(path, 0775);
		path_of(path, name, "");
		f = fopen(fresh, "w");
	}
	bool ok = f != NULL;

	if (f) {
		ok = write(f, arg);
		ok = fclose(f) == 0 && ok;
	}
	if (ok) {
		(void)unlink(path);
		ok = rename(fresh, path) == 0;
	}
	if (!ok) unmount();
	return ok;
}

FILE *cp_sd_read(const char *name)
{
	char path[PATH];

	if (!s_card) return NULL;
	path_of(path, name, "");
	FILE *f = fopen(path, "r");
	if (f) return f;
	path_of(path, name, ".new"); /* cut between the two steps of a save */
	return fopen(path, "r");
}

void cp_sd_remove(const char *name)
{
	char path[PATH];

	if (!s_card) return;
	path_of(path, name, "");
	(void)unlink(path);
	path_of(path, name, ".new");
	(void)unlink(path);
}

void cp_sd_list(const char *sub, void (*each)(const char *name, long bytes))
{
	char path[PATH + 256];
	const struct dirent *e;
	struct stat st;

	if (!s_card) return;
	const int at = snprintf(path, PATH, "/sd/%s%s%s", s_folder, sub ? "/" : "", sub ? sub : "");
	DIR *d = opendir(path);
	while (d && (e = readdir(d)) != NULL) {
		(void)snprintf(path + at, sizeof(path) - (size_t)at, "/%s", e->d_name);
		if (e->d_type == DT_REG) each(e->d_name, stat(path, &st) == 0 ? (long)st.st_size : 0);
	}
	if (d) (void)closedir(d);
}

#endif
