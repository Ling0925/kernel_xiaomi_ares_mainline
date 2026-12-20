/* SPDX-License-Identifier: GPL-2.0-only */

enum ares_bt_saved_index {
	BT_LP18, BT_LP13, BT_VOTER, BT_SLEEP, BT_VOCAL,
	BT_33_CTL, BT_33_EN, BT_33_CFG, BT_33_VOLT,
};

static const u16 ares_bt_registers[] = {
	0x1c2e, 0x1c1c, 0x18aa, 0x188e, 0x202e,
	0x1be2, 0x1be8, 0x1bee, 0x1f98,
};

static int ares_radio_lp_locked(struct ares_vusb *vusb, u16 lp18, u16 lp13)
{
	int ret;

	ret = ares_vcn_update_locked(vusb, ares_bt_registers[BT_LP18], BIT(1), lp18);
	if (ret)
		return ret;
	return ares_vcn_update_locked(vusb, ares_bt_registers[BT_LP13], BIT(1), lp13);
}

static int ares_bt_vote_locked(struct ares_vusb *vusb, bool enable)
{
	u16 value;
	int ret;

	ret = ares_vusb_write_locked(vusb, enable ? 0x18ac : 0x18ae, BIT(4));
	if (ret)
		return ret;
	ret = ares_vusb_read_locked(vusb, 0x18aa, &value);
	if (ret)
		return ret;
	return !!(value & BIT(4)) == enable ? 0 : -EIO;
}

static int ares_bt_prepare_locked(struct ares_vusb *vusb)
{
	struct ares_radio_state *state = &vusb->radio;
	u16 snapshot[ARRAY_SIZE(ares_bt_registers)], value;
	unsigned int i;
	int ret;

	if (state->fault[ARES_PMIC_BT] || state->fault[ARES_PMIC_WIFI] ||
	    state->orphaned[ARES_PMIC_WIFI] || vusb->failed)
		return -EIO;
	if (state->active[ARES_PMIC_BT])
		return 0;
	for (i = 0; i < ARRAY_SIZE(ares_bt_registers); i++) {
		ret = ares_vusb_read_locked(vusb, ares_bt_registers[i], &snapshot[i]);
		if (ret)
			return ret;
	}
	if (!(snapshot[BT_LP18] & BIT(0)) || !(snapshot[BT_LP13] & BIT(0)))
		return -EHOSTDOWN;
	if ((snapshot[BT_VOTER] & BIT(4)) ||
	    (snapshot[BT_SLEEP] & 0x7f) != 0x2c ||
	    (snapshot[BT_VOCAL] & 0xf) ||
	    (snapshot[BT_VOCAL] & 0xf00) != 0x400)
		return -EBUSY;
	ret = ares_vusb_read_locked(vusb, ARES_VS2_VOSEL, &value);
	if (ret)
		return ret;
	if ((value & 0x7f) != 0x35 || !vusb->vs2_saved_valid)
		return -EBUSY;
	if ((snapshot[BT_33_VOLT] & 0xf00) != 0xd00) {
		if (snapshot[BT_33_CTL] & BIT(0))
			return -EBUSY;
		ret = ares_vusb_read_locked(vusb, 0x1bf4, &value);
		if (ret)
			return ret;
		if (value & BIT(15))
			return -EBUSY;
		ret = ares_vusb_read_locked(vusb, 0x1be6, &value);
		if (ret)
			return ret;
		if (value & BIT(0))
			return -EBUSY;
	}
	memcpy(state->bt_saved, snapshot, sizeof(snapshot));
	state->active[ARES_PMIC_BT] = true;
	ret = ares_radio_lp_locked(vusb, 0, 0);
	if (ret)
		goto fault;
	udelay(50);
	ret = ares_bt_vote_locked(vusb, true);
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x188e, 0x7f, 0x2e);
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x202e, 0xf, 7);
	if (ret)
		goto fault;
	udelay(50);
	ret = ares_radio_lp_locked(vusb, BIT(1), BIT(1));
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x1be8, BIT(5) | BIT(6), BIT(5) | BIT(6));
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x1bee, BIT(5) | BIT(6), 0);
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x1be2, BIT(1), 0);
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x1f98, 0xf00, 0xd00);
	if (!ret)
		return 0;
fault:
	state->fault[ARES_PMIC_BT] = true;
	return ret;
}

static int ares_bt_release_locked(struct ares_vusb *vusb)
{
	struct ares_radio_state *state = &vusb->radio;
	u16 value;
	unsigned int i;
	int ret;
	static const u16 registers[] = { 0x18aa, 0x188e, 0x202e };
	static const u16 masks[] = { BIT(4), 0x7f, 0xf };
	static const u16 expected[] = { BIT(4), 0x2e, 7 };

	if (state->fault[ARES_PMIC_BT] || state->fault[ARES_PMIC_WIFI] ||
	    state->orphaned[ARES_PMIC_WIFI] || vusb->failed)
		return -EIO;
	if (!state->active[ARES_PMIC_BT])
		return 0;
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ares_vusb_read_locked(vusb, registers[i], &value);
		if (ret)
			goto fault;
		if ((value & masks[i]) != expected[i]) {
			ret = -EBUSY;
			goto fault;
		}
	}
	ret = ares_radio_lp_locked(vusb, 0, 0);
	if (ret)
		goto fault;
	udelay(50);
	ret = ares_vcn_update_locked(vusb, 0x202e, 0xf, state->bt_saved[BT_VOCAL]);
	if (ret)
		goto fault;
	ret = ares_vcn_update_locked(vusb, 0x188e, 0x7f, state->bt_saved[BT_SLEEP]);
	if (ret)
		goto fault;
	ret = ares_bt_vote_locked(vusb, false);
	if (ret)
		goto fault;
	udelay(50);
	ret = ares_radio_lp_locked(vusb,
		state->active[ARES_PMIC_WIFI] ? BIT(1) : state->bt_saved[BT_LP18],
		state->active[ARES_PMIC_WIFI] ? BIT(1) : state->bt_saved[BT_LP13]);
	if (ret)
		goto fault;
	state->active[ARES_PMIC_BT] = false;
	return 0;
fault:
	state->fault[ARES_PMIC_BT] = true;
	return ret;
}

static int ares_md1_prepare_locked(struct ares_vusb *vusb, struct spmi_device *spmi)
{
	static const u16 actual[] = { 0x1499, 0x1599, 0x1619 };
	static const u16 normal[] = { 0x1449, 0x144d, 0x144f };
	struct ares_radio_state *state = &vusb->radio;
	u8 selectors[3], verify;
	u16 vpu;
	unsigned int i;
	int ret;

	if (state->fault[ARES_PMIC_MD1] || vusb->failed)
		return -EIO;
	if (state->active[ARES_PMIC_MD1])
		return 0;
	if (!state->md_snapshot_valid) {
		for (i = 0; i < ARRAY_SIZE(actual); i++) {
			ret = spmi_ext_register_readl(spmi, actual[i], &selectors[i], 1);
			if (ret)
				return ret;
		}
		ret = ares_vusb_read_locked(vusb, 0x14ac, &vpu);
		if (ret)
			return ret;
		memcpy(state->md_selectors, selectors, sizeof(selectors));
		state->md_vpu = vpu & 0x7f;
		state->md_snapshot_valid = true;
		state->active[ARES_PMIC_MD1] = true;
		return 0;
	}
	state->active[ARES_PMIC_MD1] = true;
	for (i = 0; i < ARRAY_SIZE(normal); i++) {
		ret = spmi_ext_register_writel(spmi, normal[i], &state->md_selectors[i], 1);
		if (ret)
			goto fault;
		ret = spmi_ext_register_readl(spmi, normal[i], &verify, 1);
		if (ret)
			goto fault;
		if (verify != state->md_selectors[i]) {
			ret = -EIO;
			goto fault;
		}
	}
	ret = ares_vcn_update_locked(vusb, 0x14ac, 0x7f, state->md_vpu);
	if (!ret)
		return 0;
fault:
	state->fault[ARES_PMIC_MD1] = true;
	return ret;
}

static int ares_md1_release_locked(struct ares_vusb *vusb)
{
	if (vusb->radio.fault[ARES_PMIC_MD1])
		return -EIO;
	vusb->radio.active[ARES_PMIC_MD1] = false;
	return 0;
}

struct ares_wifi_vcn33 {
	u16 control, monitor, multi_sw, op_enable, op_config, voltage, pmrc;
};

static const struct ares_wifi_vcn33 ares_wifi_rails[] = {
	{ 0x1be2, 0x1be6, 0x1bf4, 0x1be8, 0x1bee, 0x1f98, BIT(5) | BIT(6) },
	{ 0x1c08, 0x1c0c, 0x1c1a, 0x1c0e, 0x1c14, 0x1f9c, BIT(6) },
};

static int ares_wifi_check_common_locked(struct ares_vusb *vusb)
{
	static const u16 registers[] = {
		0x1c2e, 0x1c32, 0x1c1c, 0x1c20,
		0x1c34, 0x1c3a, 0x1c22, 0x1c28, 0x18b4,
	};
	static const u16 masks[] = { 1, 1, 1, 1, 0xf0, 0xf0, 0xf0, 0xf0, 0x7f };
	static const u16 expected[] = { 1, 1, 1, 1, 0xf0, 0, 0xf0, 0, 0x35 };
	u16 value;
	unsigned int i;
	int ret;

	if (!vusb->vs2_saved_valid)
		return -EHOSTDOWN;
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ares_vusb_read_locked(vusb, registers[i], &value);
		if (ret)
			return ret;
		if ((value & masks[i]) != expected[i])
			return i < 4 ? -EHOSTDOWN : -EBUSY;
	}
	return 0;
}

static int ares_wifi_check_voltage_locked(struct ares_vusb *vusb,
					const struct ares_wifi_vcn33 *rail)
{
	u16 value;
	int ret;

	ret = ares_vusb_read_locked(vusb, rail->voltage, &value);
	if (ret || (value & 0xf00) == 0xd00)
		return ret;
	ret = ares_vusb_read_locked(vusb, rail->control, &value);
	if (ret)
		return ret;
	if (value & BIT(0))
		return -EBUSY;
	ret = ares_vusb_read_locked(vusb, rail->multi_sw, &value);
	if (ret)
		return ret;
	if (value & BIT(15))
		return -EBUSY;
	ret = ares_vusb_read_locked(vusb, rail->monitor, &value);
	if (ret)
		return ret;
	return value & BIT(0) ? -EBUSY : 0;
}

static int ares_wifi_prepare_locked(struct ares_vusb *vusb)
{
	struct ares_radio_state *state = &vusb->radio;
	const struct ares_wifi_vcn33 *rail;
	unsigned int i;
	int ret;

	if (state->fault[ARES_PMIC_WIFI] || state->fault[ARES_PMIC_BT] ||
	    state->orphaned[ARES_PMIC_BT] || vusb->failed)
		return -EIO;
	if (state->active[ARES_PMIC_WIFI])
		return 0;
	ret = ares_wifi_check_common_locked(vusb);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(ares_wifi_rails); i++) {
		ret = ares_wifi_check_voltage_locked(vusb, &ares_wifi_rails[i]);
		if (ret)
			return ret;
	}
	state->active[ARES_PMIC_WIFI] = true;
	ret = ares_radio_lp_locked(vusb, BIT(1), BIT(1));
	if (ret)
		goto fault;
	for (i = 0; i < ARRAY_SIZE(ares_wifi_rails); i++) {
		rail = &ares_wifi_rails[i];
		ret = ares_vcn_update_locked(vusb, rail->op_enable, rail->pmrc, rail->pmrc);
		if (ret)
			goto fault;
		ret = ares_vcn_update_locked(vusb, rail->op_config, rail->pmrc, 0);
		if (ret)
			goto fault;
		ret = ares_vcn_update_locked(vusb, rail->control, BIT(1), 0);
		if (ret)
			goto fault;
		ret = ares_vcn_update_locked(vusb, rail->voltage, 0xf00, 0xd00);
		if (ret)
			goto fault;
	}
	return 0;
fault:
	state->fault[ARES_PMIC_WIFI] = true;
	return ret;
}

static int ares_wifi_release_locked(struct ares_vusb *vusb)
{
	if (vusb->radio.fault[ARES_PMIC_WIFI] || vusb->failed)
		return -EIO;
	vusb->radio.active[ARES_PMIC_WIFI] = false;
	return 0;
}
