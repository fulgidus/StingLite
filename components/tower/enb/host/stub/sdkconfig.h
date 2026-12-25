/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Host build of the UE downlink decoder: the one Kconfig macro lte_phy reads, as apps/cell_scan
 * sets it (.build/cell_scan/config/sdkconfig.h). */
#ifndef HOST_SDKCONFIG_H_
#define HOST_SDKCONFIG_H_
#define CONFIG_LTE_PHY_ANY_CELL 1
#endif
