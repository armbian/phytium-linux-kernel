/* SPDX-License-Identifier: GPL-2.0 */
/* Phytium display drm driver
 *
 * Copyright (C) 2021-2025 Phytium Technology Co., Ltd.
 */
#ifndef __PHYTIUM_FBDEV__H__
#define __PHYTIUM_FBDEV__H__
#include "ftd330_drv.h"

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
struct drm_fb_helper;
struct drm_fb_helper_surface_size;

int phytium_drm_fbdev_probe(struct drm_fb_helper *helper,
			    struct drm_fb_helper_surface_size *sizes);
#endif

void phytium_drm_fbdev_init(struct ftd330_drm_private *priv);
void phytium_drm_fbdev_fini(struct drm_device *dev);


#endif
