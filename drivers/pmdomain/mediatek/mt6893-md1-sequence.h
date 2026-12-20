/* SPDX-License-Identifier: GPL-2.0-only */

static int scpsys_mt6893_md1_adopt(struct scpsys_domain *pd, bool *is_off)
{
	struct regmap *base = pd->scpsys->base;
	unsigned int status, control, isolation;
	bool on;
	int ret;

	ret = regmap_read(base, pd->data->pwr_sta_offs, &status);
	if (ret)
		return ret;
	ret = regmap_read(base, pd->data->ctl_offs, &control);
	if (ret)
		return ret;
	ret = regmap_read(base, pd->data->ext_buck_iso_offs, &isolation);
	if (ret)
		return ret;
	on = (status & pd->data->sta_mask) == pd->data->sta_mask;
	control &= PWR_ON_BIT | PWR_RST_B_BIT;
	isolation &= pd->data->ext_buck_iso_mask;
	if ((on && (control != (PWR_ON_BIT | PWR_RST_B_BIT) || isolation)) ||
	    (!on && (control || isolation != pd->data->ext_buck_iso_mask)))
		return -EBUSY;
	pd->md1_inherited_on = on;
	pd->md1_handoff_ready = false;
	*is_off = !on;
	return 0;
}

static int scpsys_mt6893_md1_initialize(struct scpsys_domain *pd, bool *is_off)
{
	int ret = scpsys_mt6893_md1_adopt(pd, is_off);

	if (ret) {
		pd->md1_fault = true;
		*is_off = false;
	}
	return ret;
}

static int scpsys_mt6893_md1_attach_allowed(struct scpsys_domain *pd)
{
	return pd->md1_fault ? -EIO : 0;
}

static int scpsys_mt6893_md1_allow_off(struct scpsys_domain *pd)
{
	if (pd->md1_fault)
		return -EIO;
	if (!pd->md1_inherited_on)
		return -EALREADY;
	pd->md1_handoff_ready = true;
	return 0;
}

static int scpsys_mt6893_md1_check_off(struct scpsys_domain *pd)
{
	struct regmap *base = pd->scpsys->base;
	unsigned int status, control, isolation;
	int ret;

	if (pd->md1_fault)
		return -EIO;
	ret = regmap_read(base, pd->data->pwr_sta_offs, &status);
	if (ret)
		return ret;
	ret = regmap_read(base, pd->data->ctl_offs, &control);
	if (ret)
		return ret;
	ret = regmap_read(base, pd->data->ext_buck_iso_offs, &isolation);
	if (ret)
		return ret;
	if ((status & pd->data->sta_mask) ||
	    (control & (PWR_ON_BIT | PWR_RST_B_BIT)) ||
	    (isolation & pd->data->ext_buck_iso_mask) != pd->data->ext_buck_iso_mask)
		return -EBUSY;
	return 0;
}

static int scpsys_mt6893_md1_sources(struct scpsys_domain *pd,
				    struct regmap *infra, bool enable)
{
	unsigned int value;
	int ret;

	ret = scpsys_mt6893_md1_check_off(pd);
	if (ret)
		return ret;
	ret = regmap_read(infra, 0xf0c, &value);
	if (ret)
		return ret;
	if ((value & 0xff) != 0 && (value & 0xff) != 0x21)
		return -EBUSY;
	pd->md1_fault = true;
	ret = regmap_update_bits(infra, 0xf0c, 0xff, enable ? 0x21 : 0);
	if (ret)
		return ret;
	ret = regmap_read(infra, 0xf0c, &value);
	if (ret)
		return ret;
	if ((value & 0xff) != (enable ? 0x21 : 0))
		return -EIO;
	if (enable) {
		ret = regmap_write(pd->scpsys->base, 0, 0x0b160001);
		if (ret)
			return ret;
		ret = regmap_set_bits(pd->scpsys->base, 8, BIT(21));
		if (ret)
			return ret;
		ret = regmap_read(pd->scpsys->base, 8, &value);
		if (ret)
			return ret;
		if (!(value & BIT(21)))
			return -EIO;
	}
	pd->md1_fault = false;
	return 0;
}

static int scpsys_mt6893_md1_on(struct scpsys_domain *pd)
{
	struct regmap *base = pd->scpsys->base;
	const unsigned int release_order[] = { 1, 2, 0 };
	unsigned int i, status;
	int ret;

	ret = regmap_write(base, 0, 0x0b160001);
	if (ret)
		return ret;
	ret = regmap_clear_bits(base, pd->data->ext_buck_iso_offs,
				pd->data->ext_buck_iso_mask);
	if (ret)
		return ret;
	ret = regmap_set_bits(base, pd->data->ctl_offs, PWR_RST_B_BIT);
	if (ret)
		return ret;
	ret = regmap_set_bits(base, pd->data->ctl_offs, PWR_ON_BIT);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(base, pd->data->pwr_sta_offs, status,
				      (status & pd->data->sta_mask) == pd->data->sta_mask,
				      MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(release_order); i++) {
		ret = scpsys_bus_protect_clear(pd, &pd->data->bp_cfg[release_order[i]]);
		if (ret)
			return ret;
	}
	return 0;
}

static int scpsys_mt6893_md1_off(struct scpsys_domain *pd)
{
	struct regmap *base = pd->scpsys->base;
	unsigned int status;
	int ret;

	ret = regmap_write(base, 0, 0x0b160001);
	if (ret)
		return ret;
	ret = scpsys_bus_protect_enable(pd);
	if (ret)
		return ret;
	ret = regmap_clear_bits(base, pd->data->ctl_offs, PWR_ON_BIT);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(base, pd->data->pwr_sta_offs, status,
				      !(status & pd->data->sta_mask),
				      MTK_POLL_DELAY_US, MTK_POLL_TIMEOUT);
	if (ret)
		return ret;
	ret = regmap_set_bits(base, pd->data->ext_buck_iso_offs,
			      pd->data->ext_buck_iso_mask);
	if (ret)
		return ret;
	return regmap_clear_bits(base, pd->data->ctl_offs, PWR_RST_B_BIT);
}

static int scpsys_mt6893_md1_power(struct scpsys_domain *pd, bool on)
{
	int ret;

	if (pd->md1_fault)
		return -EIO;
	if (!on && pd->md1_inherited_on && !pd->md1_handoff_ready)
		return -EBUSY;
	pd->md1_fault = true;
	ret = on ? scpsys_mt6893_md1_on(pd) : scpsys_mt6893_md1_off(pd);
	if (!ret) {
		pd->md1_fault = false;
		if (!on) {
			pd->md1_inherited_on = false;
			pd->md1_handoff_ready = false;
		}
	}
	return ret;
}
