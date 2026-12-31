// SPDX-License-Identifier: GPL-2.0-only
/*
 * ares_pd_auth.c - Xiaomi 67W Mi Turbo Charge USB-PD UVDM authentication bridge
 * for Redmi K40 Gaming (ares / MT6893) on mainline Linux 6.18 + tcpm.
 *
 * Implements the /sys/class/Charging_Adapter/pd_adapter/ ABI consumed by the
 * stock /vendor/bin/batterysecret daemon (ported from the 4.14
 * charger_ares/adapter_class.c + mtk_pd_adapter.c + mtk_charger.c trio) on top
 * of the tcpm_uvdm_* helpers exported by the patched tcpm module.
 *
 * Also provides the /sys/class/power_supply/usb power supply (online,
 * present, usb_type + custom real_type / pd_authentication attributes) that
 * batterysecret reads and writes through the mainline power_supply class, and
 * exports ares_pd_is_verified() / ares_pd_get_apdo_cap() for Track 3.
 */

#define pr_fmt(fmt) "ares_pd_auth: " fmt

#include <linux/device/class.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/usb/pd.h>
#include <linux/usb/pd_vdo.h>
#include <linux/workqueue.h>

#include "ares_pd_auth_iface.h"

/* -------------------------------------------------------------------------
 * Patched drivers/usb/typec/tcpm/tcpm.c exported API (tcpm_xiaomi_uvdm.patch)
 * ------------------------------------------------------------------------- */

struct tcpm_port;

struct tcpm_uvdm_status {
	u8 attached;
	u8 pd_capable;
	u8 explicit_contract;
	u8 state;		/* 0: not ready, 1: SNK_READY, 2: SRC_READY, 3: other */
	u8 pwr_role;		/* 0: sink, 1: source */
	u8 data_role;		/* 0: device, 1: host */
	u8 negotiated_rev;	/* 0: rev1, 1: rev2, 2: rev3 */
	u8 nr_source_caps;
	u8 pps_supported;
	u8 pps_active;
	u16 nsvids;
	u32 id_header;
	u32 product;
	u32 source_caps[7];
	u16 svids[16];
};

struct tcpm_port *tcpm_get_port_by_name(const char *name);
int tcpm_uvdm_register_rx(struct tcpm_port *port, u16 svid,
			  void (*cb)(void *context, u16 svid,
				     const u32 *vdos, int cnt),
			  void *context);
void tcpm_uvdm_unregister_rx(struct tcpm_port *port, void *context);
int tcpm_uvdm_send(struct tcpm_port *port, u16 svid, u8 cmd,
		   const u32 *vdos, int cnt);
int tcpm_uvdm_get_status(struct tcpm_port *port, struct tcpm_uvdm_status *st);
int tcpm_uvdm_request_source_caps(struct tcpm_port *port);

/* -------------------------------------------------------------------------
 * 4.14 Xiaomi pd_adapter constants (adapter_class.h / tcpm.h)
 * ------------------------------------------------------------------------- */

#define ARES_PD_MI_SVID		0x2717
#define ARES_PD_UVDM_SS_LEN	4

enum ares_uvdm_state {
	USBPD_UVDM_DISCONNECT = 0,
	USBPD_UVDM_CHARGER_VERSION,
	USBPD_UVDM_CHARGER_VOLTAGE,
	USBPD_UVDM_CHARGER_TEMP,
	USBPD_UVDM_SESSION_SEED,
	USBPD_UVDM_AUTHENTICATION,
	USBPD_UVDM_VERIFIED,
	USBPD_UVDM_REMOVE_COMPENSATION,
	USBPD_UVDM_CONNECT,
	USBPD_UVDM_NAN_ACK,
};

#define ARES_VDM_REQUEST	0x01

/* Matches the enum typec_data_role layout in case an include is missing. */
#define ARES_PD_PDO_NR		7

struct ares_pd_auth {
	struct mutex lock;

	/* UVDM response capture from tcpm RX path (port->lock held, atomic) */
	spinlock_t rx_lock;
	struct completion uvdm_done;
	bool rx_have;
	int rx_cnt;
	u32 rx_vdos[ARES_PD_PDO_NR];

	/* 4.14 adapter_device state */
	int uvdm_state;
	int ta_version;
	int ta_temp;
	int ta_voltage;
	u32 s_secret[ARES_PD_UVDM_SS_LEN];
	u32 digest[ARES_PD_UVDM_SS_LEN];
	bool verify_process;
	bool verified;

	/* tcpm port tracking */
	struct tcpm_port *rx_port;
	bool connected;

	/* devices */
	struct class *adapter_class;
	struct device *adapter_dev;
	struct device *root_dev;
	struct power_supply *usb_psy;
	bool usb_psy_owned;
	bool usb_attrs_added;

	struct delayed_work monitor_work;
};

static struct ares_pd_auth *g_bridge;

/* -------------------------------------------------------------------------
 * tcpm helpers
 * ------------------------------------------------------------------------- */

static bool ares_pd_status_ready(const struct tcpm_uvdm_status *st)
{
	/* PD_CONNECT_PE_READY_SNK_PD30 / APDO in 4.14 terms */
	return st->attached && st->pd_capable && st->explicit_contract &&
	       st->state == 1 && st->negotiated_rev >= 2;
}

static void ares_pd_sync_state(struct ares_pd_auth *b,
			       const struct tcpm_uvdm_status *st)
{
	bool conn = ares_pd_status_ready(st);

	if (!conn) {
		if (b->connected || b->uvdm_state != USBPD_UVDM_DISCONNECT) {
			b->connected = false;
			b->uvdm_state = USBPD_UVDM_DISCONNECT;
			b->verified = false;
			b->verify_process = false;
			memset(b->digest, 0, sizeof(b->digest));
			memset(b->s_secret, 0, sizeof(b->s_secret));
		}
		return;
	}

	b->connected = true;
	if (b->uvdm_state == USBPD_UVDM_DISCONNECT)
		b->uvdm_state = USBPD_UVDM_CONNECT;
}

static int ares_pd_get_status_locked(struct ares_pd_auth *b,
				     struct tcpm_uvdm_status *st)
{
	struct tcpm_port *port = tcpm_get_port_by_name(NULL);

	if (!port) {
		memset(st, 0, sizeof(*st));
		return -ENODEV;
	}
	return tcpm_uvdm_get_status(port, st);
}

/* -------------------------------------------------------------------------
 * UVDM RX callback (called from tcpm RX work with port->lock held)
 * ------------------------------------------------------------------------- */

static void ares_pd_uvdm_rx(void *context, u16 svid, const u32 *vdos, int cnt)
{
	struct ares_pd_auth *b = context;
	unsigned long flags;
	bool have = false;

	if (svid != ARES_PD_MI_SVID || cnt <= 0)
		return;

	spin_lock_irqsave(&b->rx_lock, flags);
	b->rx_cnt = min_t(int, cnt, ARES_PD_PDO_NR);
	memcpy(b->rx_vdos, vdos, sizeof(u32) * b->rx_cnt);
	b->rx_have = true;
	have = true;
	spin_unlock_irqrestore(&b->rx_lock, flags);

	if (have)
		complete(&b->uvdm_done);
}

/* -------------------------------------------------------------------------
 * request_vdm_cmd <-> 4.14 pd_request_vdm_cmd / usbpd_mi_vdm_received_cb
 * ------------------------------------------------------------------------- */

static int hex_nibble(char c)
{
	int v;

	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	v = (c - 48) & 0x0f;
	return v;
}

/* Mirrors 4.14 adapter_class.c StringToHex() byte stream decoding. */
static int ares_pd_string_to_hex(const char *str, u8 *out, int maxout)
{
	int len = strlen(str);
	int cnt = 0;
	int i;

	for (i = 0; i + 1 < len && cnt < maxout; i += 2) {
		int hi = hex_nibble(str[i]);
		int lo = hex_nibble(str[i + 1]);

		out[cnt++] = (u8)((hi << 4) | lo);
	}
	return cnt;
}

/*
 * Mirrors 4.14 mtk_pd_adapter.c pd_request_vdm_cmd() payload construction.
 * Returns the number of extra VDOs after the UVDM header, -1 to skip.
 */
static int ares_pd_build_request(int cmd, const u8 *data, int dlen, u32 *vdos)
{
	u32 hdr = ((u32)ARES_PD_MI_SVID << 16) |
		  (0 << 15) |
		  (ARES_VDM_REQUEST << 8) |
		  (cmd & 0xff);
	int i;

	vdos[0] = hdr;

	switch (cmd) {
	case USBPD_UVDM_CHARGER_VERSION:
	case USBPD_UVDM_CHARGER_VOLTAGE:
	case USBPD_UVDM_CHARGER_TEMP:
		return 0;

	case USBPD_UVDM_VERIFIED:
	case USBPD_UVDM_REMOVE_COMPENSATION: {
		u32 word = 0;

		/* charToint(): little-endian packing of the first 4 bytes */
		for (i = 0; i < 4 && i < dlen; i++)
			word |= (u32)data[i] << (8 * i);
		vdos[1] = word;
		return 1;
	}

	case USBPD_UVDM_SESSION_SEED:
	case USBPD_UVDM_AUTHENTICATION:
		/* usbpd_sha256_bitswap32(): big-endian word of every 4 bytes */
		for (i = 0; i < ARES_PD_UVDM_SS_LEN; i++) {
			u32 word = 0;
			int j;

			for (j = 0; j < 4; j++) {
				u8 byte = (4 * i + j < dlen) ?
					  data[4 * i + j] : 0;

				word = (word << 8) | byte;
			}
			vdos[1 + i] = word;
		}
		return ARES_PD_UVDM_SS_LEN;

	default:
		return -1;
	}
}

static ssize_t request_vdm_cmd_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t size)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	char str[64 + 1] = { };
	u8 data[40] = { };
	u32 vdos[ARES_PD_PDO_NR];
	struct tcpm_port *port;
	int cmd = -1, dlen, extra, i, ret;
	bool rx_have;
	int rx_cnt;
	u32 rx_vdos[ARES_PD_PDO_NR];

	if (sscanf(buf, "%d,%64s", &cmd, str) < 1)
		return size;

	dlen = ares_pd_string_to_hex(str, data, sizeof(data));
	extra = ares_pd_build_request(cmd, data, dlen, vdos);
	if (extra < 0)
		return size;

	port = tcpm_get_port_by_name(NULL);
	if (!port)
		return size;

	spin_lock_irq(&b->rx_lock);
	b->rx_have = false;
	b->rx_cnt = 0;
	spin_unlock_irq(&b->rx_lock);
	reinit_completion(&b->uvdm_done);

	ret = -ENODEV;
	for (i = 0; i < 200; i++) {
		ret = tcpm_uvdm_send(port, ARES_PD_MI_SVID, cmd,
				     extra ? &vdos[1] : NULL, extra);
		if (ret != -EBUSY)
			break;
		msleep(5);
	}

	if (ret)
		return size;

	/* PD_T_VDM_UNSTRUCTURED is 500 ms in tcpm */
	if (!wait_for_completion_timeout(&b->uvdm_done,
					 msecs_to_jiffies(500)))
		return size;

	spin_lock_irq(&b->rx_lock);
	rx_have = b->rx_have;
	rx_cnt = b->rx_cnt;
	memcpy(rx_vdos, b->rx_vdos, sizeof(rx_vdos));
	b->rx_have = false;
	spin_unlock_irq(&b->rx_lock);

	if (!rx_have || rx_cnt <= 0)
		return size;

	if (PD_VDO_VID(rx_vdos[0]) != ARES_PD_MI_SVID)
		return size;

	{
		int rcmd = rx_vdos[0] & 0xff;

		mutex_lock(&b->lock);
		switch (rcmd) {
		case USBPD_UVDM_CHARGER_VERSION:
			if (rx_cnt >= 2)
				b->ta_version = rx_vdos[1];
			break;
		case USBPD_UVDM_CHARGER_VOLTAGE:
			if (rx_cnt >= 2) {
				b->ta_voltage = (rx_vdos[1] & 0xffff) * 10;
				b->ta_voltage *= 1000; /* V -> mV */
			}
			break;
		case USBPD_UVDM_CHARGER_TEMP:
			if (rx_cnt >= 2)
				b->ta_temp = (rx_vdos[1] & 0xffff) * 10;
			break;
		case USBPD_UVDM_SESSION_SEED:
			for (i = 0; i < ARES_PD_UVDM_SS_LEN &&
				    i + 1 < rx_cnt; i++)
				b->s_secret[i] = rx_vdos[i + 1];
			break;
		case USBPD_UVDM_AUTHENTICATION:
			for (i = 0; i < ARES_PD_UVDM_SS_LEN &&
				    i + 1 < rx_cnt; i++)
				b->digest[i] = rx_vdos[i + 1];
			break;
		default:
			break;
		}
		b->uvdm_state = rcmd;
		mutex_unlock(&b->lock);
	}

	return size;
}

static ssize_t request_vdm_cmd_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	char hexbuf[ARES_PD_UVDM_SS_LEN * 8 + 1];
	int cmd, i;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	cmd = b->uvdm_state;

	switch (cmd) {
	case USBPD_UVDM_CHARGER_VERSION:
		i = sysfs_emit(buf, "%d,%x\n", cmd, b->ta_version);
		break;
	case USBPD_UVDM_CHARGER_TEMP:
		i = sysfs_emit(buf, "%d,%d\n", cmd, b->ta_temp);
		break;
	case USBPD_UVDM_CHARGER_VOLTAGE:
		i = sysfs_emit(buf, "%d,%d\n", cmd, b->ta_voltage);
		break;
	case USBPD_UVDM_SESSION_SEED:
	case USBPD_UVDM_CONNECT:
	case USBPD_UVDM_DISCONNECT:
	case USBPD_UVDM_VERIFIED:
	case USBPD_UVDM_REMOVE_COMPENSATION:
	case USBPD_UVDM_NAN_ACK:
		i = sysfs_emit(buf, "%d,Null\n", cmd);
		break;
	case USBPD_UVDM_AUTHENTICATION:
		hexbuf[0] = '\0';
		for (i = 0; i < ARES_PD_UVDM_SS_LEN; i++) {
			char tmp[9];

			snprintf(tmp, sizeof(tmp), "%08x", b->digest[i]);
			strlcat(hexbuf, tmp, sizeof(hexbuf));
		}
		i = sysfs_emit(buf, "%d,%s\n", cmd, hexbuf);
		break;
	default:
		i = sysfs_emit(buf, "%d,%s\n", cmd, "");
		break;
	}
	mutex_unlock(&b->lock);
	return i;
}
static DEVICE_ATTR_RW(request_vdm_cmd);

static ssize_t verify_process_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t size)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	int val;

	if (sscanf(buf, "%d\n", &val) != 1) {
		mutex_lock(&b->lock);
		b->verify_process = false;
		mutex_unlock(&b->lock);
		return -EINVAL;
	}

	mutex_lock(&b->lock);
	b->verify_process = !!val;
	mutex_unlock(&b->lock);
	return size;
}

static ssize_t verify_process_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	bool val;

	mutex_lock(&b->lock);
	val = b->verify_process;
	mutex_unlock(&b->lock);
	return sysfs_emit(buf, "%d\n", val ? 1 : 0);
}
static DEVICE_ATTR_RW(verify_process);

static int ares_pd_refresh_source_caps(struct ares_pd_auth *b)
{
	struct tcpm_uvdm_status before, now;
	struct tcpm_port *port;
	int i, ret;

	port = tcpm_get_port_by_name(NULL);
	if (!port)
		return -ENODEV;

	memset(&before, 0, sizeof(before));
	tcpm_uvdm_get_status(port, &before);

	ret = -ENODEV;
	for (i = 0; i < 100; i++) {
		ret = tcpm_uvdm_request_source_caps(port);
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		msleep(20);
	}
	if (ret)
		return ret;

	/* Wait up to 1 s for the new Source_Capabilities to be consumed */
	for (i = 0; i < 50; i++) {
		msleep(20);
		memset(&now, 0, sizeof(now));
		if (tcpm_uvdm_get_status(port, &now))
			break;
		if (now.nr_source_caps != before.nr_source_caps ||
		    memcmp(now.source_caps, before.source_caps,
			   sizeof(now.source_caps)) != 0 ||
		    now.pps_supported)
			break;
	}

	if (b->usb_psy)
		power_supply_changed(b->usb_psy);
	return 0;
}

static ssize_t usbpd_verifed_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t size)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	int val = 0;

	if (sscanf(buf, "%d\n", &val) != 1) {
		mutex_lock(&b->lock);
		b->verified = false;
		mutex_unlock(&b->lock);
		return -EINVAL;
	}

	val = !!val;
	mutex_lock(&b->lock);
	b->verified = val;
	mutex_unlock(&b->lock);

	if (val)
		ares_pd_refresh_source_caps(b);

	return size;
}

static ssize_t usbpd_verifed_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	bool val;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	val = b->verified;
	mutex_unlock(&b->lock);
	return sysfs_emit(buf, "%d\n", val ? 1 : 0);
}
static DEVICE_ATTR_RW(usbpd_verifed);

static ssize_t adapter_name_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "pd_adapter\n");
}
static DEVICE_ATTR(name, 0444, adapter_name_show, NULL);

static ssize_t adapter_id_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	u32 adapter_id = 0;

	memset(&st, 0, sizeof(st));
	if (!ares_pd_get_status_locked(b, &st))
		adapter_id = st.product & 0xffff;	/* Product VDO PID */

	return sysfs_emit(buf, "%08x\n", adapter_id);
}
static DEVICE_ATTR_RO(adapter_id);

static ssize_t adapter_svid_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	u32 svid = 0;
	int i;

	memset(&st, 0, sizeof(st));
	if (!ares_pd_get_status_locked(b, &st)) {
		svid = st.id_header & 0xffff;
		for (i = 0; i < st.nsvids; i++) {
			if (st.svids[i] == ARES_PD_MI_SVID) {
				svid = ARES_PD_MI_SVID;
				break;
			}
		}
	}

	return sysfs_emit(buf, "%04x\n", svid);
}
static DEVICE_ATTR_RO(adapter_svid);

static ssize_t current_state_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	const char *name;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	mutex_unlock(&b->lock);

	switch (st.state) {
	case 1:
		name = "SNK_Ready";
		break;
	case 2:
		name = "SRC_Ready";
		break;
	case 3:
		name = "NOT_READY";
		break;
	default:
		name = "UNKNOWN";
		break;
	}
	return sysfs_emit(buf, "%s\n", name);
}
static DEVICE_ATTR_RO(current_state);

static ssize_t current_pr_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	const char *pr = "none";

	memset(&st, 0, sizeof(st));
	if (!ares_pd_get_status_locked(b, &st) && st.attached) {
		if (st.pwr_role == 0)
			pr = "sink";
		else if (st.pwr_role == 1)
			pr = "source";
	}
	return sysfs_emit(buf, "%s\n", pr);
}
static DEVICE_ATTR_RO(current_pr);

static ssize_t pdo_n_show(struct device *dev, struct device_attribute *attr,
			  char *buf);
static struct device_attribute pd_pdo_attrs[ARES_PD_PDO_NR] = {
	__ATTR(pdo1, 0444, pdo_n_show, NULL),
	__ATTR(pdo2, 0444, pdo_n_show, NULL),
	__ATTR(pdo3, 0444, pdo_n_show, NULL),
	__ATTR(pdo4, 0444, pdo_n_show, NULL),
	__ATTR(pdo5, 0444, pdo_n_show, NULL),
	__ATTR(pdo6, 0444, pdo_n_show, NULL),
	__ATTR(pdo7, 0444, pdo_n_show, NULL),
};

static ssize_t pdo_n_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct ares_pd_auth *b = dev_get_drvdata(dev);
	struct tcpm_uvdm_status st;
	u32 pdo = 0;
	int i;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	for (i = 0; i < ARES_PD_PDO_NR; i++) {
		if (attr == &pd_pdo_attrs[i]) {
			if (i < st.nr_source_caps)
				pdo = st.source_caps[i];
			break;
		}
	}
	return sysfs_emit(buf, "%08x\n", pdo);
}

static struct attribute *pd_adapter_attr_list[] = {
	&dev_attr_name.attr,
	&dev_attr_adapter_id.attr,
	&dev_attr_adapter_svid.attr,
	&dev_attr_request_vdm_cmd.attr,
	&dev_attr_verify_process.attr,
	&dev_attr_usbpd_verifed.attr,
	&dev_attr_current_pr.attr,
	&dev_attr_current_state.attr,
	&pd_pdo_attrs[0].attr,
	&pd_pdo_attrs[1].attr,
	&pd_pdo_attrs[2].attr,
	&pd_pdo_attrs[3].attr,
	&pd_pdo_attrs[4].attr,
	&pd_pdo_attrs[5].attr,
	&pd_pdo_attrs[6].attr,
	NULL,
};

static const struct attribute_group pd_adapter_group = {
	.attrs = pd_adapter_attr_list,
};

static const struct attribute_group *pd_adapter_groups[] = {
	&pd_adapter_group,
	NULL,
};

/* -------------------------------------------------------------------------
 * /sys/class/power_supply/usb (online, present, usb_type + custom attrs)
 * ------------------------------------------------------------------------- */

static ssize_t real_type_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = g_bridge;
	struct tcpm_uvdm_status st;
	const char *type;

	if (!b)
		return sysfs_emit(buf, "Unknown\n");

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	if (st.attached && st.pd_capable && st.explicit_contract)
		type = "USB_PD";
	else if (st.attached)
		type = "USB_DCP";
	else
		type = "Unknown";

	return sysfs_emit(buf, "%s\n", type);
}
static DEVICE_ATTR_RO(real_type);

static ssize_t pd_authentication_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct ares_pd_auth *b = g_bridge;
	struct tcpm_uvdm_status st;
	bool val;

	if (!b)
		return sysfs_emit(buf, "0\n");

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	val = b->verified;
	mutex_unlock(&b->lock);
	return sysfs_emit(buf, "%d\n", val ? 1 : 0);
}

static ssize_t pd_authentication_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	struct ares_pd_auth *b = g_bridge;
	int val = 0;

	if (!b)
		return -ENODEV;
	if (sscanf(buf, "%d\n", &val) != 1)
		return -EINVAL;

	mutex_lock(&b->lock);
	b->verified = !!val;
	mutex_unlock(&b->lock);
	return size;
}
static DEVICE_ATTR_RW(pd_authentication);

static struct attribute *usb_auth_attr_list[] = {
	&dev_attr_real_type.attr,
	&dev_attr_pd_authentication.attr,
	NULL,
};

static const struct attribute_group usb_auth_attr_group = {
	.attrs = usb_auth_attr_list,
};

static enum power_supply_property ares_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int ares_usb_psy_get_prop(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct tcpm_uvdm_status st;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(g_bridge, &st);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = st.attached ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (st.attached && st.pd_capable && st.explicit_contract)
			val->intval = (st.pps_supported || st.pps_active) ?
				      POWER_SUPPLY_USB_TYPE_PD_PPS :
				      POWER_SUPPLY_USB_TYPE_PD;
		else
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc ares_usb_psy_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = ares_usb_props,
	.num_properties = ARRAY_SIZE(ares_usb_props),
	.get_property = ares_usb_psy_get_prop,
};

/* -------------------------------------------------------------------------
 * Monitor work: bind RX callback to the tcpm port, track connect/disconnect
 * and emit power_supply uevents for batterysecret.
 * ------------------------------------------------------------------------- */

static void ares_pd_monitor_work(struct work_struct *work)
{
	struct ares_pd_auth *b = container_of(work, struct ares_pd_auth,
					      monitor_work.work);
	struct tcpm_uvdm_status st;
	struct tcpm_port *port;
	bool was_connected, changed = false;

	port = tcpm_get_port_by_name(NULL);
	if (port != b->rx_port) {
		if (b->rx_port)
			tcpm_uvdm_unregister_rx(b->rx_port, b);
		b->rx_port = NULL;
		if (port &&
		    tcpm_uvdm_register_rx(port, ARES_PD_MI_SVID,
					  ares_pd_uvdm_rx, b) == 0)
			b->rx_port = port;
	}

	memset(&st, 0, sizeof(st));
	if (port)
		tcpm_uvdm_get_status(port, &st);

	mutex_lock(&b->lock);
	was_connected = b->connected;
	ares_pd_sync_state(b, &st);
	if (was_connected != b->connected)
		changed = true;
	mutex_unlock(&b->lock);

	if (changed && b->usb_psy)
		power_supply_changed(b->usb_psy);

	schedule_delayed_work(&b->monitor_work,
			      msecs_to_jiffies(b->connected ? 500 : 2000));
}

/* -------------------------------------------------------------------------
 * Exported API for Track 3
 * ------------------------------------------------------------------------- */

bool ares_pd_is_verified(void)
{
	struct ares_pd_auth *b = g_bridge;
	struct tcpm_uvdm_status st;
	bool ret;

	if (!b)
		return false;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	ret = b->connected && b->verified;
	mutex_unlock(&b->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_pd_is_verified);

bool ares_pd_is_verifying(void)
{
	struct ares_pd_auth *b = g_bridge;
	struct tcpm_uvdm_status st;
	bool ret;

	if (!b)
		return false;

	memset(&st, 0, sizeof(st));
	ares_pd_get_status_locked(b, &st);

	mutex_lock(&b->lock);
	ares_pd_sync_state(b, &st);
	ret = b->connected && b->verify_process;
	mutex_unlock(&b->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(ares_pd_is_verifying);

int ares_pd_get_apdo_cap(int *max_mv, int *max_ma, int *min_mv)
{
	struct tcpm_uvdm_status st;
	struct tcpm_port *port;
	u32 best_pdo = 0, best_mw = 0;
	int i;

	if (!max_mv || !max_ma || !min_mv)
		return -EINVAL;

	port = tcpm_get_port_by_name(NULL);
	if (!port)
		return -ENODEV;
	if (tcpm_uvdm_get_status(port, &st))
		return -ENODEV;

	for (i = 0; i < st.nr_source_caps; i++) {
		u32 pdo = st.source_caps[i];
		u32 mv, ma;

		if (pdo_type(pdo) != PDO_TYPE_APDO ||
		    pdo_apdo_type(pdo) != APDO_TYPE_PPS)
			continue;
		mv = pdo_pps_apdo_max_voltage(pdo);
		ma = pdo_pps_apdo_max_current(pdo);
		if (mv * ma > best_mw) {
			best_mw = mv * ma;
			best_pdo = pdo;
		}
	}

	if (!best_pdo)
		return -ENOENT;

	*max_mv = pdo_pps_apdo_max_voltage(best_pdo);
	*max_ma = pdo_pps_apdo_max_current(best_pdo);
	*min_mv = pdo_pps_apdo_min_voltage(best_pdo);
	return 0;
}
EXPORT_SYMBOL_GPL(ares_pd_get_apdo_cap);

/* -------------------------------------------------------------------------
 * Module init / exit
 * ------------------------------------------------------------------------- */

static int __init ares_pd_auth_init(void)
{
	struct ares_pd_auth *b;
	struct power_supply *existing;
	int ret;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	mutex_init(&b->lock);
	spin_lock_init(&b->rx_lock);
	init_completion(&b->uvdm_done);
	INIT_DELAYED_WORK(&b->monitor_work, ares_pd_monitor_work);
	b->uvdm_state = USBPD_UVDM_DISCONNECT;
	g_bridge = b;

	b->adapter_class = class_create("Charging_Adapter");
	if (IS_ERR(b->adapter_class)) {
		ret = PTR_ERR(b->adapter_class);
		goto err_free;
	}

	b->adapter_dev = device_create_with_groups(b->adapter_class, NULL,
						   MKDEV(0, 0), b,
						   pd_adapter_groups,
						   "pd_adapter");
	if (IS_ERR(b->adapter_dev)) {
		ret = PTR_ERR(b->adapter_dev);
		goto err_class;
	}

	b->root_dev = root_device_register("ares_pd_auth");
	if (IS_ERR(b->root_dev)) {
		ret = PTR_ERR(b->root_dev);
		b->root_dev = NULL;
		goto err_dev;
	}

	existing = power_supply_get_by_name("usb");
	if (existing) {
		b->usb_psy = existing;
		b->usb_psy_owned = false;
	} else {
		struct power_supply_config cfg = { };

		cfg.drv_data = b;
		b->usb_psy = power_supply_register(b->root_dev,
						   &ares_usb_psy_desc, &cfg);
		if (IS_ERR(b->usb_psy)) {
			ret = PTR_ERR(b->usb_psy);
			b->usb_psy = NULL;
			goto err_root;
		}
		b->usb_psy_owned = true;
	}

	ret = sysfs_create_group(&b->usb_psy->dev.kobj,
				 &usb_auth_attr_group);
	if (ret) {
		pr_warn("failed to add usb real_type/pd_authentication attrs: %d\n",
			ret);
	} else {
		b->usb_attrs_added = true;
	}

	schedule_delayed_work(&b->monitor_work, 0);
	pr_info("registered Charging_Adapter/pd_adapter bridge\n");
	return 0;

err_root:
	root_device_unregister(b->root_dev);
err_dev:
	device_destroy(b->adapter_class, MKDEV(0, 0));
err_class:
	class_destroy(b->adapter_class);
err_free:
	g_bridge = NULL;
	kfree(b);
	return ret;
}

static void __exit ares_pd_auth_exit(void)
{
	struct ares_pd_auth *b = g_bridge;

	if (!b)
		return;

	cancel_delayed_work_sync(&b->monitor_work);

	if (b->rx_port)
		tcpm_uvdm_unregister_rx(b->rx_port, b);

	if (b->usb_psy) {
		if (b->usb_attrs_added)
			sysfs_remove_group(&b->usb_psy->dev.kobj,
					   &usb_auth_attr_group);
		if (b->usb_psy_owned)
			power_supply_unregister(b->usb_psy);
		else
			power_supply_put(b->usb_psy);
	}

	if (b->root_dev)
		root_device_unregister(b->root_dev);

	device_destroy(b->adapter_class, MKDEV(0, 0));
	class_destroy(b->adapter_class);
	g_bridge = NULL;
	kfree(b);
}

module_init(ares_pd_auth_init);
module_exit(ares_pd_auth_exit);

MODULE_DESCRIPTION("Xiaomi 67W UVDM PD authentication bridge for ares");
MODULE_LICENSE("GPL");
