/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _DPCD_H
#define _DPCD_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define DEV_FIFO_TYPE 'x'

#define DP_READ_DPCD _IOR(DEV_FIFO_TYPE, 0, struct dp_ioctl_data*)
#define DP_WRITE_DPCD _IOW(DEV_FIFO_TYPE, 1, struct dp_ioctl_data*)

struct dp_ioctl_data {
	size_t address;
	char *r_buffer;
	size_t size;
	int w_data;
};

#endif
