/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6893 legacy-DT dependency and manual-RCK protocol, sourced from Xiaomi's
 * mt6893/{mtk_lvts_tc.c,tscpu_lvts_config.h}. No synthetic calibration/temperature.
 */
static int lvts_write_config(struct lvts_ctrl *ctrl, const u32 *cmds, int n);

struct mt6893_therm_gate {
 struct clk_hw hw;
 struct regmap *map;
 bool was_enabled;
};
#define to_mt6893_gate(hw) container_of(hw, struct mt6893_therm_gate, hw)
static int mt6893_gate_enable(struct clk_hw *hw)
{
 return regmap_write(to_mt6893_gate(hw)->map, 0x84, BIT(10));
}
static void mt6893_gate_disable(struct clk_hw *hw)
{
 struct mt6893_therm_gate *g = to_mt6893_gate(hw);
 /* Preserve an existing boot/firmware clock owner across removal/failure. */
 if (!g->was_enabled)
  regmap_write(g->map, 0x80, BIT(10));
}
static int mt6893_gate_is_enabled(struct clk_hw *hw)
{
 unsigned int v;
 int ret = regmap_read(to_mt6893_gate(hw)->map, 0x90, &v);
 return ret ? ret : !(v & BIT(10));
}
static const struct clk_ops mt6893_therm_gate_ops = {
 .enable = mt6893_gate_enable,
 .disable = mt6893_gate_disable,
 .is_enabled = mt6893_gate_is_enabled,
};
static void mt6893_thermal_clk_put(void *p) { clk_put(p); }
static void mt6893_thermal_clk_disable(void *p) { clk_disable_unprepare(p); }
static struct clk *mt6893_get_thermal_clock(struct device *dev)
{
 struct of_phandle_args args;
 struct resource res;
 struct mt6893_therm_gate *gate;
 struct clk_init_data init = { .name = "mt6893-lvts-thermal-infra",
                              .ops = &mt6893_therm_gate_ops };
 struct clk *clk;
 unsigned int value;
 int ret;
 if (!of_machine_is_compatible("mediatek,MT6893"))
  return ERR_PTR(-ENODEV);
 ret = of_parse_phandle_with_args(dev_of_node(dev), "clocks", "#clock-cells", 0, &args);
 if (ret)
  return ERR_PTR(ret);
 /* Native binding IDs differ. Own only the legacy thermal gate; do not
  * register/reinterpret the original shared provider's other clock IDs.
  */
 if (args.args_count != 1 || args.args[0] != 12 ||
     !of_device_is_compatible(args.np,"mediatek,infracfg_ao") ||
     of_address_to_resource(args.np,0,&res) || res.start != 0x10001000) {
  of_node_put(args.np);
  return ERR_PTR(-EINVAL);
 }
 gate = devm_kzalloc(dev,sizeof(*gate),GFP_KERNEL);
 if (!gate) { of_node_put(args.np); return ERR_PTR(-ENOMEM); }
 gate->map = syscon_node_to_regmap(args.np);
 of_node_put(args.np);
 if (IS_ERR(gate->map))
  return ERR_CAST(gate->map);
 ret = regmap_read(gate->map,0x90,&value);
 if (ret)
  return ERR_PTR(ret);
 gate->was_enabled = !(value & BIT(10));
 gate->hw.init = &init;
 ret = devm_clk_hw_register(dev,&gate->hw);
 if (ret)
  return ERR_PTR(ret);
 clk = clk_hw_get_clk(&gate->hw,NULL);
 if (IS_ERR(clk))
  return clk;
 ret = devm_add_action_or_reset(dev,mt6893_thermal_clk_put,clk);
 if (ret)
  return ERR_PTR(ret);
 ret = clk_prepare_enable(clk);
 if (ret)
  return ERR_PTR(ret);
 ret = devm_add_action_or_reset(dev,mt6893_thermal_clk_disable,clk);
 return ret ? ERR_PTR(ret) : clk;
}

static int mt6893_read_calibration(struct device *dev, struct lvts_domain *td)
{
 static const u16 index[] = {
  116,117,118,119,190,191,192,193,194,195,196,
  197,198,199,200,201,202,203,204,205,206,207
 };
 struct device_node *chosen = of_find_node_by_path("/chosen");
 const u8 *tag;
 u32 *words, count, gt;
 int len, i;
 if (!chosen)
  chosen = of_find_node_by_path("/chosen@0");
 tag = of_get_property(chosen,"atag,devinfo",&len);
 if (!tag || len < 4) { of_node_put(chosen); return -ENODATA; }
 count = get_unaligned_le32(tag);
 if (count <= 207 || count > 300 || len < (count+1)*4) {
  of_node_put(chosen);
  return -EINVAL;
 }
 words = devm_kcalloc(dev,ARRAY_SIZE(index),sizeof(*words),GFP_KERNEL);
 if (!words) { of_node_put(chosen); return -ENOMEM; }
 for (i=0; i<ARRAY_SIZE(index); i++)
  words[i] = get_unaligned_le32(tag+4+4*index[i]);
 of_node_put(chosen);
 gt = words[0] >> 24;
 if (!gt || gt >= 62)
  return -ENODATA;
 for (i=1; i<=17; i++)
  if (!(words[i]&0xffffff) || (words[i]&0xffffff) > GENMASK(20,0))
   return -ENODATA;
 td->calib = (u8 *)words;
 td->calib_len = ARRAY_SIZE(index)*sizeof(*words);
 dev_info(dev,"MT6893 factory calibration validated for 17 sensors\n");
 return 0;
}

static int mt6893_dev_write(struct lvts_ctrl *c,u8 reg,u8 value)
{
 u32 cmd = 0x81030000 | ((u32)reg << 8) | value;
 return lvts_write_config(c,&cmd,1);
}
static int mt6893_dev_read(struct lvts_ctrl *c,u8 reg,u32 *out)
{
 u32 cmd = 0x81020000 | ((u32)reg << 8);
 int ret = lvts_write_config(c,&cmd,1);
 if (ret)
  return ret;
 udelay(5);
 *out = readl(c->base+0xb0) & 0xffffff;
 return 0;
}
static int mt6893_manual_rck(struct lvts_ctrl *c)
{
 int i,ret;
 unsigned int refined=0;
 u32 value,rcn,reference=c->rc_reference;
 u64 normalized;
 if (!reference)
  return -ENODATA;
 ret = mt6893_dev_write(c,0x0e,0x00);
 if (ret) return ret;
 lvts_for_each_valid_sensor(i,c) {
  const u8 regs[] = {0x0d,0x06,0x07,0x08,0x08,0x08};
  const u8 vals[] = {i,0x78,0xa6,0xf5,0xfc,0xf5};
  int j;
  for (j=0;j<ARRAY_SIZE(regs);j++) {
   ret = mt6893_dev_write(c,regs[j],vals[j]);
   if (ret) return ret;
  }
  udelay(10);
  ret = mt6893_dev_write(c,0x03,0x02);
  if (ret) return ret;
  udelay(30);
  ret = readl_poll_timeout(LVTS_CONFIG(c->base),value,!(value&BIT(25)),2,250);
  if (ret) return ret;
  ret = mt6893_dev_read(c,0,&rcn);
  if (ret) return ret;
  /* Real factory reference refinement, same 6.1% rule as the chip driver.
   * A zero measurement is a hardware/init failure, never a fabricated temp.
   */
  if (!rcn) return -EAGAIN;
  if ((u64)max(rcn,reference)*1000 > (u64)min(rcn,reference)*1061) {
   rcn=reference;
   refined++;
  }
  normalized = (u64)rcn * c->calibration[i] >> 14;
  if (!normalized || normalized > GENMASK(20,0))
   return -ERANGE;
  c->calibration[i] = normalized;
  ret = mt6893_dev_write(c,0x08,0xf1);
  if (ret) return ret;
 }
 ret = mt6893_dev_write(c,0x0d,0x10);
 if (ret) return ret;
 ret = mt6893_dev_write(c,0x06,0xb8);
 if (!ret)
  pr_info("mtk-lvts: MT6893 controller%u manual RCK complete; factory refinements=%u\n",
          c->controller_index,refined);
 return ret;
}
