/* Minimal host stub for the ESP-IDF sdkconfig.h: the parsers only need CONFIG_LTE_PHY_ANY_CELL and the few
 * CONFIG_* macros dl_decode.h checks. Keep in sync if the parser set starts depending on more. */
#ifndef SDKCONFIG_HOST_STUB_H
#define SDKCONFIG_HOST_STUB_H
#define CONFIG_LTE_PHY_ANY_CELL 1
#endif
