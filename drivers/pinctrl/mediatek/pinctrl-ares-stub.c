// SPDX-License-Identifier: GPL-2.0-only
/*
 * No-op pinctrl + GPIO stub for Xiaomi Redmi K40 Gaming (ares).
 *
 * The packed vendor DT exposes /pinctrl as compatible
 * "mediatek,mt6885-pinctrl" with numbered pins and gpio-ranges of 220.
 * Mainline PINCTRL_MT6893 only matches "mediatek,mt6893-pinctrl" and
 * expects named paris register windows, so the real driver is left
 * unmatched. Consumers (FocalTech SPI, regulator-fixed, gpio-keys)
 * still defer in pinctrl_bind_pins() until some provider exists.
 *
 * This stub registers that provider, returns empty DT maps so default
 * states succeed as no-ops, and bit-bashes GPIO DIR/DOUT/DIN/MODE at
 * 0x10005000. A dummy irq domain with 4-cell xlate matches the vendor
 * #interrupt-cells so spi_probe of_irq_get() can leave -EPROBE_DEFER.
 * Pinmux for SPI6/FTS is applied by focaltech-spi-ares.
 */

#include <linux/bitops.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/machine.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/slab.h>

#include "mtk-eint.h"

#define ARES_NPINS		220
#define GPIO_PHYS		0x10005000UL
#define GPIO_MAP_SIZE		0x1000
#define GPIO_DIR		0x0000
#define GPIO_DOUT		0x0100
#define GPIO_DIN		0x0200
#define GPIO_MODE		0x0300
#define GPIO_BANK_STRIDE	0x10
#define GPIO_MODE_PINS		8
#define GPIO_MODE_BITS		4

struct ares_pinctrl {
	struct device *dev;
	void __iomem *base;
	struct pinctrl_dev *pctl;
	struct pinctrl_desc desc;
	struct pinctrl_pin_desc pins[ARES_NPINS];
	char pin_names[ARES_NPINS][12];
	struct gpio_chip gc;
	struct irq_domain *domain;
	struct mtk_eint eint;
	void __iomem *eint_base;
	void __iomem *iocfg_tm;
	void __iomem *iocfg_rm;
	void __iomem *iocfg_rm_11c2;
	void __iomem *iocfg_lm;
};

static void __iomem *ares_bank_reg(struct ares_pinctrl *priv,
				  unsigned int offset, unsigned int pin)
{
	return priv->base + offset + (pin / 32) * GPIO_BANK_STRIDE;
}

static void ares_gpio_set_mode(struct ares_pinctrl *priv, unsigned int pin,
			       unsigned int mode)
{
	unsigned int idx = pin / GPIO_MODE_PINS;
	unsigned int shift = (pin % GPIO_MODE_PINS) * GPIO_MODE_BITS;
	void __iomem *reg = priv->base + GPIO_MODE + idx * GPIO_BANK_STRIDE;
	writel(0xfu << shift, reg + 8);
	writel((mode & 0xfu) << shift, reg + 4);
}

static int ares_gpio_get_dir(struct gpio_chip *gc, unsigned int offset)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);
	u32 val = readl(ares_bank_reg(priv, GPIO_DIR, offset));

	return (val & BIT(offset % 32)) ? GPIO_LINE_DIRECTION_OUT :
					  GPIO_LINE_DIRECTION_IN;
}

static int ares_gpio_dir_in(struct gpio_chip *gc, unsigned int offset)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);
	void __iomem *dir = ares_bank_reg(priv, GPIO_DIR, offset);
	unsigned int bit = offset % 32;

	ares_gpio_set_mode(priv, offset, 0);
	writel(BIT(bit), dir + 8);
	return 0;
}

static int ares_gpio_dir_out(struct gpio_chip *gc, unsigned int offset,
			     int value)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);
	void __iomem *dir = ares_bank_reg(priv, GPIO_DIR, offset);
	void __iomem *dout = ares_bank_reg(priv, GPIO_DOUT, offset);
	unsigned int bit = offset % 32;

	ares_gpio_set_mode(priv, offset, 0);
	writel(BIT(bit), dout + (value ? 4 : 8));
	writel(BIT(bit), dir + 4);
	return 0;
}

static int ares_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);
	u32 val = readl(ares_bank_reg(priv, GPIO_DIN, offset));

	return !!(val & BIT(offset % 32));
}

static int ares_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);
	void __iomem *dout = ares_bank_reg(priv, GPIO_DOUT, offset);
	unsigned int bit = offset % 32;
	writel(BIT(bit), dout + (value ? 4 : 8));
	return 0;
}

/*
 * These are the only real mux groups on the retained-DT provider.
 * Pin numbers and mode 1 come from Ares' stock aud_{clk,dat}_* states.
 * Preserve boot firmware pad electrical settings and don't touch I2S.
 */
static const unsigned int mtkaif_clock[] = { 214, 215 };
static const unsigned int mtkaif_out[] = { 216, 217 };
static const unsigned int mtkaif_in[] = { 218, 219 };
static const unsigned int mtkaif_out_34[] = { 196 };
static const unsigned int mtkaif_in_34[] = { 199 };
static const unsigned int irtx_pwm_pins[] = { 135 };

#define ARES_MUX_GROUP(n, p) { n, p, ARRAY_SIZE(p) }
static const struct {
	const char *name;
	const unsigned int *pins;
	unsigned int count;
} mtkaif_groups[] = {
	ARES_MUX_GROUP("mtkaif-clock", mtkaif_clock),
	ARES_MUX_GROUP("mtkaif-out", mtkaif_out),
	ARES_MUX_GROUP("mtkaif-in", mtkaif_in),
	ARES_MUX_GROUP("mtkaif-out-ch34", mtkaif_out_34),
	ARES_MUX_GROUP("mtkaif-in-ch34", mtkaif_in_34),
	ARES_MUX_GROUP("irtx-pwm", irtx_pwm_pins),
};

static const char * const mtkaif_group_names[] = {
	"mtkaif-clock", "mtkaif-out", "mtkaif-in",
	"mtkaif-out-ch34", "mtkaif-in-ch34", "irtx-pwm",
};

static const char * const mtkaif_funcs[] = {
	"mtkaif-idle", "mtkaif-active", "irtx-idle", "irtx-active",
};

static int ares_get_groups_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(mtkaif_groups);
}

static const char *ares_get_group_name(struct pinctrl_dev *pctldev,
				       unsigned int selector)
{
	return mtkaif_groups[selector].name;
}

static int ares_get_group_pins(struct pinctrl_dev *pctldev,
			       unsigned int selector,
			       const unsigned int **pins,
			       unsigned int *num_pins)
{
	*pins = mtkaif_groups[selector].pins;
	*num_pins = mtkaif_groups[selector].count;
	return 0;
}

static int ares_dt_node_to_map(struct pinctrl_dev *pctldev,
			       struct device_node *np_config,
			       struct pinctrl_map **map,
			       unsigned int *num_maps)
{
	const char *group, *function;
	int ret;

	*map = NULL;
	*num_maps = 0;
	/* All other retained vendor states keep the existing no-op behavior. */
	if (!of_device_is_compatible(np_config, "xiaomi,ares-mtkaif-mux") &&
	    !of_device_is_compatible(np_config, "xiaomi,ares-irtx-mux"))
		return 0;

	ret = of_property_read_string(np_config, "groups", &group);
	if (ret)
		return ret;
	ret = of_property_read_string(np_config, "function", &function);
	if (ret)
		return ret;
	if (match_string(mtkaif_group_names, ARRAY_SIZE(mtkaif_group_names), group) < 0 ||
	    match_string(mtkaif_funcs, ARRAY_SIZE(mtkaif_funcs), function) < 0)
		return -EINVAL;

	*map = kzalloc(sizeof(**map), GFP_KERNEL);
	if (!*map)
		return -ENOMEM;
	(*map)->type = PIN_MAP_TYPE_MUX_GROUP;
	(*map)->data.mux.group = group;
	(*map)->data.mux.function = function;
	*num_maps = 1;
	return 0;
}

static void ares_dt_free_map(struct pinctrl_dev *pctldev,
			     struct pinctrl_map *map, unsigned int num_maps)
{
	kfree(map);
}

static int ares_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(mtkaif_funcs);
}

static const char *ares_get_function_name(struct pinctrl_dev *pctldev,
					  unsigned int selector)
{
	return mtkaif_funcs[selector];
}

static int ares_get_function_groups(struct pinctrl_dev *pctldev,
				    unsigned int selector,
				    const char * const **groups,
				    unsigned int *num_groups)
{
	*groups = mtkaif_group_names;
	*num_groups = ARRAY_SIZE(mtkaif_group_names);
	return 0;
}

static int ares_set_mux(struct pinctrl_dev *pctldev, unsigned int selector,
			unsigned int group)
{
	struct ares_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	unsigned int i;

	for (i = 0; i < mtkaif_groups[group].count; i++) {
		unsigned int pin = mtkaif_groups[group].pins[i];

		if (selector == 2) {
			/* irtx-idle: GPIO135 output-low */
			ares_gpio_dir_out(&priv->gc, pin, 0);
		} else if (selector == 3) {
			/* irtx-active: GPIO135 mode 1 (PWM_0) */
			ares_gpio_set_mode(priv, pin, 1);
		} else {
			/* Match vendor input direction when returning to GPIO mode. */
			if (!selector)
				writel(BIT(pin % 32),
				       ares_bank_reg(priv, GPIO_DIR, pin) + 8);
			ares_gpio_set_mode(priv, pin, selector);
		}
	}
	return 0;
}

static const struct pinmux_ops ares_pinmuxops = {
	.get_functions_count = ares_get_functions_count,
	.get_function_name = ares_get_function_name,
	.get_function_groups = ares_get_function_groups,
	.set_mux = ares_set_mux,
	.strict = true,
};

static const struct pinctrl_ops ares_pctlops = {
	.get_groups_count	= ares_get_groups_count,
	.get_group_name		= ares_get_group_name,
	.get_group_pins		= ares_get_group_pins,
	.dt_node_to_map		= ares_dt_node_to_map,
	.dt_free_map		= ares_dt_free_map,
};

static void ares_irq_noop(struct irq_data *data)
{
}

static struct irq_chip ares_irqchip = {
	.name		= "ares-gpio-stub",
	.irq_ack	= ares_irq_noop,
	.irq_mask	= ares_irq_noop,
	.irq_unmask	= ares_irq_noop,
};

static int ares_irq_map(struct irq_domain *d, unsigned int virq,
			irq_hw_number_t hwirq)
{
	irq_set_chip_and_handler(virq, &ares_irqchip, handle_simple_irq);
	irq_set_chip_data(virq, d->host_data);
	irq_set_noprobe(virq);
	return 0;
}

static int ares_irq_xlate(struct irq_domain *d, struct device_node *node,
			  const u32 *intspec, unsigned int intsize,
			  unsigned long *out_hwirq, unsigned int *out_type)
{
	if (intsize < 1 || intspec[0] >= ARES_NPINS)
		return -EINVAL;

	*out_hwirq = intspec[0];
	*out_type = IRQ_TYPE_NONE;
	if (intsize >= 2) {
		u32 type = intspec[1];

		if (type & IRQ_TYPE_SENSE_MASK)
			*out_type = type & IRQ_TYPE_SENSE_MASK;
		else if (type == 2)
			*out_type = IRQ_TYPE_EDGE_FALLING;
		else if (type == 1)
			*out_type = IRQ_TYPE_EDGE_RISING;
	}
	return 0;
}

static const struct irq_domain_ops ares_irq_ops = {
	.map	= ares_irq_map,
	.xlate	= ares_irq_xlate,
};

static bool ares_eint_allowed(unsigned long hwirq)
{
	switch (hwirq) {
	case 4:		/* gamekey hall_left */
	case 5:		/* gamekey hall_right */
	case 11:	/* st21nfc IRQ */
	case 15:	/* fingerprint IRQ */
	case 16:	/* bq2597x-master IRQ */
	case 19:	/* bq2597x-slave IRQ */
	case 21:	/* focaltech touch IRQ */
	case 22:	/* aw8697 haptic IRQ */
	case 24:	/* mt6360 PMIC IRQ */
	case 25:	/* mt6360 TCPC PD_IRQB */
	case 111:	/* gamekey key_left */
	case 112:	/* gamekey key_right */
		return true;
	default:
		return false;
	}
}

static int ares_gpio_to_irq(struct gpio_chip *gc, unsigned int offset)
{
	struct ares_pinctrl *priv = gpiochip_get_data(gc);

	if (!priv->eint.domain || !ares_eint_allowed(offset))
		return -ENXIO;
	return irq_create_mapping(priv->eint.domain, offset);
}

static int ares_eint_gpio(void *data, unsigned long hwirq,
			  unsigned int *pin, struct gpio_chip **chip)
{
	struct ares_pinctrl *priv = data;

	/* Virtual PMIC EINT 222 has no physical GPIO pin. */
	if (hwirq == 222)
		return -EOPNOTSUPP;
	if (!ares_eint_allowed(hwirq))
		return -EINVAL;
	*pin = hwirq;
	*chip = &priv->gc;
	return 0;
}

static int ares_eint_state(void *data, unsigned long hwirq)
{
	struct ares_pinctrl *priv = data;

	if (hwirq >= ARES_NPINS)
		return 0;
	return ares_gpio_get(&priv->gc, hwirq);
}

static int ares_eint_input(void *data, unsigned long hwirq)
{
	struct ares_pinctrl *priv = data;

	if (hwirq == 222)
		return 0;
	if (!ares_eint_allowed(hwirq))
		return -EINVAL;

	ares_gpio_dir_in(&priv->gc, hwirq);

	switch (hwirq) {
	case 4:
	case 5:
		/* IOCFG_BM (0x11d10000): IES 0x60 bit 16/17, SMT 0xf0 bit 7, bias-disable */
		if (priv->iocfg_rm) {
			u32 bit = BIT(12 + hwirq);

			writel(bit, priv->iocfg_rm + 0x64);
			writel(bit, priv->iocfg_rm + 0xa8);
			writel(bit, priv->iocfg_rm + 0x88);
			writel(BIT(7), priv->iocfg_rm + 0xf4);
		}
		break;
	case 111:
	case 112:
		/* IOCFG_BM (0x11d10000): IES 0x60 bit 24/26, SMT 0xf0 bit 8, pull-up */
		if (priv->iocfg_rm) {
			u32 bit = (hwirq == 111) ? BIT(24) : BIT(26);

			writel(bit, priv->iocfg_rm + 0x64);
			writel(bit, priv->iocfg_rm + 0xa4);
			writel(bit, priv->iocfg_rm + 0x88);
			writel(BIT(8), priv->iocfg_rm + 0xf4);
		}
		break;
	case 11:
	case 15:
		/* IOCFG_RM (0x11c20000): IES 0x20 bit 10/14, SMT 0x90 bit 4 */
		if (priv->iocfg_rm_11c2) {
			writel(BIT(hwirq - 1), priv->iocfg_rm_11c2 + 0x24);
			writel(BIT(4), priv->iocfg_rm_11c2 + 0x94);
		}
		break;
	case 16:
		/* IOCFG_LM (0x11e20000): GPIO16 IES 0x30 bit 21, PU 0x70 bit 21, PD 0x50 bit 21, SMT 0xc0 bit 8 */
		if (priv->iocfg_lm) {
			writel(BIT(21), priv->iocfg_lm + 0x34);
			writel(BIT(21), priv->iocfg_lm + 0x74);
			writel(BIT(21), priv->iocfg_lm + 0x58);
			writel(BIT(8), priv->iocfg_lm + 0xc4);
		}
		break;
	case 19:
	case 21:
	case 22:
	case 24:
	case 25:
		/* IOCFG_TM (0x11f30000): GPIO18..25 IES bits 10..17, shared SMT bit 1 */
		writel(BIT(hwirq - 8), priv->iocfg_tm + 0x54);
		writel(BIT(1), priv->iocfg_tm + 0xf4);
		if (hwirq == 19 || hwirq == 22 || hwirq == 25) {
			/* Active-low open-drain IRQ pull-up (BQ2597x slave / AW8697 / MT6360 PD_IRQB) */
			writel(BIT(hwirq - 8), priv->iocfg_tm + 0x94);
			writel(BIT(hwirq - 8), priv->iocfg_tm + 0x78);
		}
		break;
	default:
		break;
	}
	return 0;
}

static const struct mtk_eint_xt ares_eint_xlate = {
	.get_gpio_n = ares_eint_gpio,
	.get_gpio_state = ares_eint_state,
	.set_gpio_as_eint = ares_eint_input,
};

static const struct mtk_eint_hw ares_eint_hw = {
	.port_mask = 7,
	.ports = 7,
	.ap_num = 224,
	.db_cnt = 32,
	.db_time = debounce_time_mt6765,
};

static void ares_eint_release(void *data)
{
	struct ares_pinctrl *priv = data;
	unsigned int pin;

	irq_set_chained_handler_and_data(priv->eint.irq, NULL, NULL);
	for (pin = 0; pin < ares_eint_hw.ap_num; pin++)
		irq_dispose_mapping(irq_find_mapping(priv->eint.domain, pin));
	irq_domain_remove(priv->eint.domain);
}

static int ares_eint_init(struct platform_device *pdev, struct ares_pinctrl *priv)
{
	int ret;

	priv->eint_base = devm_platform_ioremap_resource_byname(pdev, "eint");
	if (IS_ERR(priv->eint_base))
		return PTR_ERR(priv->eint_base);
	priv->iocfg_tm = devm_platform_ioremap_resource_byname(pdev, "iocfg-tm");
	if (IS_ERR(priv->iocfg_tm))
		return PTR_ERR(priv->iocfg_tm);
	priv->eint.irq = platform_get_irq(pdev, 0);
	if (priv->eint.irq < 0)
		return priv->eint.irq;
	priv->eint.dev = &pdev->dev;
	priv->eint.base = &priv->eint_base;
	priv->eint.nbase = 1;
	priv->eint.hw = &ares_eint_hw;
	priv->eint.pctl = priv;
	priv->eint.gpio_xlate = &ares_eint_xlate;
	ret = mtk_eint_do_init(&priv->eint, NULL);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&pdev->dev, ares_eint_release, priv);
	if (ret)
		return ret;

	/* Proven I2C5 pad setup: GPIO202/203, leaving other pad banks alone. */
	writel(BIT(23) | BIT(26), priv->iocfg_tm + 0x94);
	writel(BIT(23) | BIT(26), priv->iocfg_tm + 0x78);
	writel(BIT(3) | BIT(6), priv->iocfg_tm + 0x64);
	writel(BIT(10) | BIT(13), priv->iocfg_tm + 0xf4);
	ares_gpio_set_mode(priv, 202, 1);
	ares_gpio_set_mode(priv, 203, 1);
	dev_info(&pdev->dev, "r37: real EINT21/24 and I2C5 pads enabled\n");
	return 0;
}

static int ares_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ares_pinctrl *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->base = devm_ioremap(dev, GPIO_PHYS, GPIO_MAP_SIZE);
	if (!priv->base)
		return dev_err_probe(dev, -ENOMEM, "GPIO MMIO 0x%lx\n",
				     GPIO_PHYS);

	for (i = 0; i < ARES_NPINS; i++) {
		snprintf(priv->pin_names[i], sizeof(priv->pin_names[i]),
			 "gpio%u", i);
		priv->pins[i].number = i;
		priv->pins[i].name = priv->pin_names[i];
	}

	priv->desc.name = "ares-pinctrl-stub";
	priv->desc.pins = priv->pins;
	priv->desc.npins = ARES_NPINS;
	priv->desc.pctlops = &ares_pctlops;
	priv->desc.pmxops = &ares_pinmuxops;
	priv->desc.owner = THIS_MODULE;

	priv->pctl = devm_pinctrl_register(dev, &priv->desc, priv);
	if (IS_ERR(priv->pctl))
		return dev_err_probe(dev, PTR_ERR(priv->pctl),
				     "pinctrl_register\n");

	priv->gc.label = "ares-gpio-stub";
	priv->gc.parent = dev;
	priv->gc.owner = THIS_MODULE;
	priv->gc.base = -1;
	priv->gc.ngpio = ARES_NPINS;
	priv->gc.get_direction = ares_gpio_get_dir;
	priv->gc.direction_input = ares_gpio_dir_in;
	priv->gc.direction_output = ares_gpio_dir_out;
	priv->gc.get = ares_gpio_get;
	priv->gc.set = ares_gpio_set;
	priv->gc.to_irq = ares_gpio_to_irq;
	priv->gc.can_sleep = false;
	priv->gc.of_gpio_n_cells = 2;

	ret = devm_gpiochip_add_data(dev, &priv->gc, priv);
	if (ret)
		return dev_err_probe(dev, ret, "gpiochip_add\n");

	priv->iocfg_rm = devm_platform_ioremap_resource_byname(pdev, "iocfg-rm");
	if (IS_ERR(priv->iocfg_rm))
		priv->iocfg_rm = NULL;
	priv->iocfg_rm_11c2 = devm_ioremap(dev, 0x11c20000UL, 0x1000);
	priv->iocfg_lm = devm_ioremap(dev, 0x11e20000UL, 0x1000);

	if (of_property_read_bool(dev->of_node, "xiaomi,ares-pmic-touch")) {
		ret = ares_eint_init(pdev, priv);
		if (ret)
			return dev_err_probe(dev, ret, "EINT init\n");
	} else {
		priv->domain = irq_domain_add_linear(dev->of_node, ARES_NPINS,
						     &ares_irq_ops, priv);
		if (!priv->domain)
			return dev_err_probe(dev, -ENOMEM, "irq_domain\n");
	}

	if (of_property_read_bool(dev->of_node, "xiaomi,ares-battery-i2c9") &&
	    priv->iocfg_rm) {
		writel(BIT(4) | BIT(14), priv->iocfg_rm + 0x74);
		ares_gpio_set_mode(priv, 120, 1);
		ares_gpio_set_mode(priv, 121, 1);
	}

	if (of_property_read_bool(dev->of_node, "xiaomi,ares-i2c-pads")) {
		if (priv->iocfg_rm) {
			/*
			 * IOCFG_BM (0x11d10000):
			 *   I2C2 (GPIO141/142): IES/PU/PD bits 0/10, SMT bits 11/19
			 *   I2C4 (GPIO139/140): IES/PU/PD bits 1/11, SMT bits 12/20
			 *   I2C7 (GPIO124/125): IES/PU/PD bits 2/12, SMT bits 13/21
			 *   I2C8 (GPIO122/123): IES/PU/PD bits 3/13, SMT bits 14/22
			 */
			u32 bm_mask = BIT(0) | BIT(10) | BIT(1) | BIT(11) |
				      BIT(2) | BIT(12) | BIT(3) | BIT(13);
			u32 bm_smt = BIT(11) | BIT(19) | BIT(12) | BIT(20) |
				     BIT(13) | BIT(21) | BIT(14) | BIT(22);

			writel(bm_mask, priv->iocfg_rm + 0xb4);
			writel(bm_mask, priv->iocfg_rm + 0x98);
			writel(bm_mask, priv->iocfg_rm + 0x74);
			writel(bm_smt, priv->iocfg_rm + 0xf4);
			ares_gpio_set_mode(priv, 122, 1);
			ares_gpio_set_mode(priv, 123, 1);
			ares_gpio_set_mode(priv, 124, 1);
			ares_gpio_set_mode(priv, 125, 1);
			ares_gpio_set_mode(priv, 139, 1);
			ares_gpio_set_mode(priv, 140, 1);
			ares_gpio_set_mode(priv, 141, 1);
			ares_gpio_set_mode(priv, 142, 1);
		}
		if (priv->iocfg_tm) {
			/* I2C6 (GPIO200/201): PU/PD bits 24/27, IES bits 4/7, SMT bits 11/14 */
			writel(BIT(24) | BIT(27), priv->iocfg_tm + 0x94);
			writel(BIT(24) | BIT(27), priv->iocfg_tm + 0x78);
			writel(BIT(4) | BIT(7), priv->iocfg_tm + 0x64);
			writel(BIT(11) | BIT(14), priv->iocfg_tm + 0xf4);
			ares_gpio_set_mode(priv, 200, 1);
			ares_gpio_set_mode(priv, 201, 1);
		}
		dev_info(dev, "I2C2/4/6/7/8 pads and EINT4/5/11/15/21/22/24/111/112 enabled\n");
	}

	platform_set_drvdata(pdev, priv);
	pr_info("ares-pinctrl-stub: 220 pins gpiochip base %d irqdomain MMIO 0x%lx\n",
		priv->gc.base, GPIO_PHYS);
	return 0;
}

static const struct of_device_id ares_pinctrl_of_match[] = {
	{ .compatible = "mediatek,mt6885-pinctrl" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ares_pinctrl_of_match);

static struct platform_driver ares_pinctrl_driver = {
	.driver = {
		.name = "ares-pinctrl-stub",
		.of_match_table = ares_pinctrl_of_match,
	},
	.probe = ares_pinctrl_probe,
};

builtin_platform_driver(ares_pinctrl_driver);

MODULE_DESCRIPTION("Xiaomi ares vendor-DT pinctrl/GPIO stub");
MODULE_LICENSE("GPL");
