/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __PANFROST_WA_H__
#define __PANFROST_WA_H__

struct panfrost_device;
int panfrost_wa_init(struct panfrost_device *pfdev);
int panfrost_wa_run(struct panfrost_device *pfdev);
void panfrost_wa_fini(struct panfrost_device *pfdev);

#endif
