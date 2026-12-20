/* SPDX-License-Identifier: GPL-2.0-only */

static int ares_conn_rails_active_locked(struct ares_vusb *vusb)
{
	static const u32 registers[] = {
		MT6359P_LDO_VCN18_CON0, MT6359P_LDO_VCN18_MON,
		MT6359P_LDO_VCN13_CON0, MT6359P_LDO_VCN13_MON,
	};
	u16 value;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ares_vusb_read_locked(vusb, registers[i], &value);
		if (ret)
			return ret;
		if (value & ARES_VCN_ENABLE)
			return 1;
	}
	return 0;
}

static int ares_conn_vs2_prepare_locked(struct ares_vusb *vusb)
{
	u16 value, status;
	unsigned int i;
	int ret;

	ret = ares_vusb_read_locked(vusb, ARES_VS2_VOSEL, &value);
	if (ret)
		return ret;
	if (vusb->vs2_saved_valid) {
		if ((value & 0x7f) != 0x35)
			return -EBUSY;
	} else {
		if ((value & 0x7f) != 0x30 && (value & 0x7f) != 0x35)
			return -ERANGE;
		ret = ares_conn_rails_active_locked(vusb);
		if (ret)
			return ret < 0 ? ret : -EBUSY;
		vusb->vs2_saved = value & 0x7f;
		vusb->vs2_saved_valid = true;
		ret = ares_vcn_update_locked(vusb, ARES_VS2_VOSEL, 0x7f, 0x35);
		if (ret)
			return ret;
	}
	for (i = 0; i < 20; i++) {
		ret = ares_vusb_read_locked(vusb, MT6359_BUCK_VS2_DBG1, &status);
		if (ret)
			return ret;
		if (status & BIT(0))
			return 0;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

static int ares_conn_vs2_restore_locked(struct ares_vusb *vusb)
{
	u16 value;
	unsigned int i;
	int ret;

	if (!vusb->vs2_saved_valid)
		return 0;
	ret = ares_vusb_read_locked(vusb, MT6359P_LDO_VCN18_CON0, &value);
	if (ret || (value & ARES_VCN_ENABLE))
		return ret;
	ret = ares_vusb_read_locked(vusb, MT6359P_LDO_VCN13_CON0, &value);
	if (ret || (value & ARES_VCN_ENABLE))
		return ret;
	for (i = 0; i < 20; i++) {
		ret = ares_conn_rails_active_locked(vusb);
		if (ret < 0)
			return ret;
		if (!ret)
			break;
		usleep_range(50, 100);
	}
	if (ret)
		return -EBUSY;
	ret = ares_vusb_read_locked(vusb, ARES_VS2_VOSEL, &value);
	if (ret)
		return ret;
	if ((value & 0x7f) != 0x35)
		return -EBUSY;
	ret = ares_vcn_update_locked(vusb, ARES_VS2_VOSEL, 0x7f, vusb->vs2_saved);
	if (!ret)
		vusb->vs2_saved_valid = false;
	return ret;
}
