#ifndef OC_FETCH_STRESS_H
#define OC_FETCH_STRESS_H

#include <stdint.h>

/* Number of generated functions and how many passes the firmware runs. */
#define OC_FS_FUNCS    256U
#define OC_FS_PASSES   20U

/* Expected checksum, computed by the generator from the same arithmetic.
 * Any instruction fetched incorrectly changes it, so a mismatch means the
 * flash latency (FLASH_ACR.LATENCY) is too low for the current HCLK. */
#define OC_FS_EXPECT   0x7F8A6CDDU

uint32_t OC_FetchStress(uint32_t passes);

#endif
