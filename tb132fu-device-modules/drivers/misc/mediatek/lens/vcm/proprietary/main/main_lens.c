// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc.
 * Private TB132FU MAINAF: the existing rear I2C client and GT9768 ABI.
 */
#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "lens_info.h"
#include "../../../../../../../include/linux/soc/mediatek/mtk_tb132fu_camera_frontend.h"

#if !IS_BUILTIN(CONFIG_MTK_LENS) || !IS_BUILTIN(CONFIG_MTK_LENS_GT9768AF_SUPPORT)
#error "The private TB132FU MAINAF/native-camera transaction must be built in"
#endif

#define AF_DRVNAME "MAINAF"
#define PLATFORM_DRIVER_NAME "lens_actuator_main_af"
#define AF_DRIVER_CLASS_NAME "actuatordrv_main_af"
#define CAMAF_PMIC "camaf_m1_pmic"
#define CAMAF_GPIO_ON "camaf_m1_gpio_on"
#define CAMAF_GPIO_OFF "camaf_m1_gpio_off"

static const struct stAF_DrvList g_stAF_DrvList[] = {
	{1, AFDRV_GT9768AF, GT9768AF_SetI2Cclient, GT9768AF_Ioctl,
	 GT9768AF_Release, GT9768AF_GetFileName, NULL},
};
static const struct stAF_DrvList *g_pstAF_CurDrv;
static DEFINE_MUTEX(g_AF_Mutex);
static DEFINE_SPINLOCK(g_AF_SpinLock);
static struct i2c_client *g_pstAF_I2Cclient;
static struct platform_device *g_AF_platform;
static int g_s4AF_Opened;
static u64 g_AF_generation;
static struct pid *g_AF_owner;
static dev_t g_AF_devno;
static struct cdev *g_pAF_CharDrv;
static struct class *actuator_class;
static struct device *lens_device;
static struct regulator *vcamaf_ldo;
static struct pinctrl *vcamaf_pio;
static struct pinctrl_state *vcamaf_pio_on;
static struct pinctrl_state *vcamaf_pio_off;
static bool vcamaf_reg_enabled, vcamaf_pin_enabled, vcamaf_uncertain;

struct af_file_context {
	struct pid *owner;
	u64 generation;
};

/* Acquire only controls actually mapped on the AF platform node. The qualified
 * TB132FU node maps neither: sensor supplies remain with the sensor owner.
 * Do not manufacture a dummy regulator or borrow kd_camera_hw1's supplies.
 */
static int camaf_power_init(struct platform_device *pdev)
{
	int ret;

	if (of_find_property(pdev->dev.of_node, CAMAF_PMIC "-supply", NULL)) {
		vcamaf_ldo = devm_regulator_get_optional(&pdev->dev, CAMAF_PMIC);
		if (IS_ERR(vcamaf_ldo)) {
			ret = PTR_ERR(vcamaf_ldo);
			vcamaf_ldo = NULL;
			return dev_err_probe(&pdev->dev, ret, "AF regulator unavailable\n");
		}
		if (!vcamaf_ldo)
			return -ENODEV;
	}
	if (of_find_property(pdev->dev.of_node, "pinctrl-names", NULL)) {
		vcamaf_pio = devm_pinctrl_get(&pdev->dev);
		if (IS_ERR(vcamaf_pio)) {
			ret = PTR_ERR(vcamaf_pio);
			vcamaf_pio = NULL;
			return dev_err_probe(&pdev->dev, ret, "AF pinctrl unavailable\n");
		}
		if (!vcamaf_pio)
			return -ENODEV;
		vcamaf_pio_on = pinctrl_lookup_state(vcamaf_pio, CAMAF_GPIO_ON);
		if (IS_ERR_OR_NULL(vcamaf_pio_on))
			return dev_err_probe(&pdev->dev,
					     vcamaf_pio_on ? PTR_ERR(vcamaf_pio_on) : -ENODEV,
					     "AF on state unavailable\n");
		vcamaf_pio_off = pinctrl_lookup_state(vcamaf_pio, CAMAF_GPIO_OFF);
		if (IS_ERR_OR_NULL(vcamaf_pio_off))
			return dev_err_probe(&pdev->dev,
					     vcamaf_pio_off ? PTR_ERR(vcamaf_pio_off) : -ENODEV,
					     "AF off state unavailable\n");
	}
	return 0;
}

/* g_AF_Mutex owns all enabled flags, file state and driver callbacks. */
static int camaf_power_off(void)
{
	int ret, result = 0;

	if (vcamaf_reg_enabled) {
		ret = regulator_disable(vcamaf_ldo);
		if (ret)
			result = ret;
		else
			vcamaf_reg_enabled = false;
	}
	if (vcamaf_pin_enabled) {
		ret = pinctrl_select_state(vcamaf_pio, vcamaf_pio_off);
		if (ret && !result)
			result = ret;
		if (!ret)
			vcamaf_pin_enabled = false;
	}
	if (result)
		vcamaf_uncertain = true;
	return result;
}

static int camaf_power_on(void)
{
	int ret, cleanup;

	if (vcamaf_uncertain)
		return -EUCLEAN;
	if (vcamaf_ldo) {
		ret = regulator_enable(vcamaf_ldo);
		if (ret)
			return ret;
		vcamaf_reg_enabled = true;
	}
	if (vcamaf_pio) {
		ret = pinctrl_select_state(vcamaf_pio, vcamaf_pio_on);
		if (ret) {
			/* A failed pin transition may still have changed hardware. */
			vcamaf_pin_enabled = true;
			cleanup = camaf_power_off();
			if (cleanup)
				pr_err("MAINAF power-on unwind failed: %d\n", cleanup);
			return ret;
		}
		vcamaf_pin_enabled = true;
	}
	return 0;
}

/* MT6893's qualified GT9768 PowerDown callback makes no register transfer. */
void AF_PowerDown(void);
void AF_PowerDown(void)
{
}
EXPORT_SYMBOL(AF_PowerDown);

static int af_motor_lock(struct pid *owner)
{
	int ret = tb132fu_camera_sensor_lock(owner, true);

	if (ret)
		return ret;
	ret = tb132fu_camera_sensor_power_ready(0); /* fitted rear/main */
	if (ret)
		tb132fu_camera_sensor_unlock();
	return ret;
}

static int af_release_driver(struct inode *inode, struct file *file)
{
	int ret = 0, admission;

	if (g_pstAF_CurDrv) {
		if (g_s4AF_Opened == 2) {
			admission = af_motor_lock(g_AF_owner);
			if (admission) {
				/* Power retirement forbids parking transfers. Clear software
				 * state only and publish why parking was unavailable.
				 */
				pr_notice("MAINAF parking unavailable: %d\n", admission);
				g_s4AF_Opened = 0;
				ret = g_pstAF_CurDrv->pAF_Release(inode, file);
				if (!ret)
					ret = admission;
			} else {
				ret = g_pstAF_CurDrv->pAF_Release(inode, file);
				tb132fu_camera_sensor_unlock();
			}
		} else {
			ret = g_pstAF_CurDrv->pAF_Release(inode, file);
		}
		g_pstAF_CurDrv = NULL;
	}
	g_s4AF_Opened = 0;
	return ret;
}

static long AF_SetMotorName(unsigned long param, bool select)
{
	struct stAF_MotorName name = {}, output = {};
	const struct stAF_DrvList *driver = &g_stAF_DrvList[0];
	int ret;

	if (copy_from_user(&name, (void __user *)param, sizeof(name)))
		return -EFAULT;
	name.uMotorName[STRUCT_MOTOR_NAME - 1] = '\0';
	if (strcmp((char *)name.uMotorName, (const char *)driver->uDrvName))
		return -ENODEV;
	if (!select) {
		ret = driver->pAF_GetFileName(output.uMotorName);
		if (ret < 0)
			return ret;
		if (copy_to_user((void __user *)param, &output, sizeof(output)))
			return -EFAULT;
		return 1;
	}
	ret = driver->pAF_SetI2Cclient(g_pstAF_I2Cclient,
				     &g_AF_SpinLock, &g_s4AF_Opened);
	if (ret > 0)
		g_pstAF_CurDrv = driver;
	return ret;
}

static long AF_Ioctl(struct file *file, unsigned int command, unsigned long param)
{
	struct af_file_context *ctx = file->private_data;
	long ret;

	mutex_lock(&g_AF_Mutex);
	if (!ctx || !g_pstAF_I2Cclient || ctx->generation != g_AF_generation ||
	    ctx->owner != task_tgid(current) || !g_s4AF_Opened) {
		ret = -ENODEV;
		goto out;
	}
	switch (command) {
	case AFIOC_S_SETDRVNAME:
		ret = AF_SetMotorName(param, true);
		break;
	case AFIOC_G_GETDRVNAME:
		ret = AF_SetMotorName(param, false);
		break;
	case AFIOC_S_SETDRVINIT:
		g_s4AF_Opened = 1;
		ret = 0;
		break;
	case AFIOC_S_SETPOWERDOWN:
		ret = 1; /* qualified MT6893 callback is a no-op */
		break;
	case AFIOC_G_OISPOSINFO:
		ret = 0; /* GT9768 has no Hall/OIS callback, as in the donor */
		break;
	case AFIOC_T_MOVETO:
		if (!g_pstAF_CurDrv) {
			ret = -ENODEV;
			break;
		}
		ret = af_motor_lock(ctx->owner);
		if (ret)
			break;
		ret = g_pstAF_CurDrv->pAF_Ioctl(file, command, param);
		tb132fu_camera_sensor_unlock();
		break;
	default:
		ret = g_pstAF_CurDrv ?
			g_pstAF_CurDrv->pAF_Ioctl(file, command, param) : -ENODEV;
		break;
	}
	if (ret < 0)
		pr_notice_ratelimited("MAINAF ioctl 0x%x failed: %ld\n", command, ret);
out:
	mutex_unlock(&g_AF_Mutex);
	return ret;
}

#ifdef CONFIG_COMPAT
static long AF_Ioctl_Compat(struct file *file, unsigned int command,
			    unsigned long param)
{
	/* Only pointer commands are translated; MOVETO/INF/MACRO are scalar. */
	switch (command) {
	case AFIOC_S_SETDRVNAME:
	case AFIOC_G_GETDRVNAME:
	case AFIOC_G_MOTORINFO:
		param = (unsigned long)compat_ptr(param);
		break;
	default:
		break;
	}
	return AF_Ioctl(file, command, param);
}
#endif

static int AF_Open(struct inode *inode, struct file *file)
{
	struct af_file_context *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->owner = get_task_pid(current, PIDTYPE_TGID);
	mutex_lock(&g_AF_Mutex);
	if (!g_pstAF_I2Cclient || inode->i_cdev != g_pAF_CharDrv) {
		ret = -ENODEV;
		goto fail;
	}
	if (g_s4AF_Opened) {
		ret = -EBUSY;
		goto fail;
	}
	ret = camaf_power_on();
	if (ret)
		goto fail;
	ctx->generation = g_AF_generation;
	g_AF_owner = ctx->owner;
	g_s4AF_Opened = 1;
	file->private_data = ctx;
	mutex_unlock(&g_AF_Mutex);
	return 0;
fail:
	mutex_unlock(&g_AF_Mutex);
	put_pid(ctx->owner);
	kfree(ctx);
	return ret;
}

static int AF_Release(struct inode *inode, struct file *file)
{
	struct af_file_context *ctx = file->private_data;
	int ret = 0, power_ret;

	mutex_lock(&g_AF_Mutex);
	if (ctx && ctx->generation == g_AF_generation) {
		ret = af_release_driver(inode, file);
		power_ret = camaf_power_off();
		if (!ret)
			ret = power_ret;
		g_AF_owner = NULL;
	}
	file->private_data = NULL;
	mutex_unlock(&g_AF_Mutex);
	if (ctx) {
		put_pid(ctx->owner);
		kfree(ctx);
	}
	if (ret)
		pr_notice("MAINAF release failed: %d\n", ret);
	return ret;
}

static const struct file_operations g_stAF_fops = {
	.owner = THIS_MODULE,
	.open = AF_Open,
	.release = AF_Release,
	.unlocked_ioctl = AF_Ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = AF_Ioctl_Compat,
#endif
};

static int Register_AF_CharDrv(struct i2c_client *client)
{
	int ret;

	ret = alloc_chrdev_region(&g_AF_devno, 0, 1, AF_DRVNAME);
	if (ret)
		return ret;
	g_pAF_CharDrv = cdev_alloc();
	if (!g_pAF_CharDrv) {
		ret = -ENOMEM;
		goto unregister_number;
	}
	g_pAF_CharDrv->ops = &g_stAF_fops;
	g_pAF_CharDrv->owner = THIS_MODULE;
	ret = cdev_add(g_pAF_CharDrv, g_AF_devno, 1);
	if (ret) {
		kobject_put(&g_pAF_CharDrv->kobj);
		goto unregister_number;
	}
	actuator_class = class_create(AF_DRIVER_CLASS_NAME);
	if (IS_ERR(actuator_class)) {
		ret = PTR_ERR(actuator_class);
		goto delete_cdev;
	}
	lens_device = device_create(actuator_class, &client->dev, g_AF_devno,
				    NULL, AF_DRVNAME);
	if (IS_ERR(lens_device)) {
		ret = PTR_ERR(lens_device);
		class_destroy(actuator_class);
		goto delete_cdev;
	}
	return 0;
delete_cdev:
	cdev_del(g_pAF_CharDrv);
unregister_number:
	g_pAF_CharDrv = NULL;
	actuator_class = NULL;
	lens_device = NULL;
	unregister_chrdev_region(g_AF_devno, 1);
	return ret;
}

static int AF_i2c_probe(struct i2c_client *client)
{
	u32 adapter_id;
	int ret;

	if (client->addr != 0x72 ||
	    of_property_read_u32(client->adapter->dev.of_node, "id", &adapter_id) ||
	    adapter_id != 2 || !i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;
	mutex_lock(&g_AF_Mutex);
	if (g_pstAF_I2Cclient) {
		ret = -EBUSY;
		goto out;
	}
	g_AF_generation++;
	g_s4AF_Opened = 0;
	g_pstAF_CurDrv = NULL;
	g_AF_owner = NULL;
	g_pstAF_I2Cclient = client;
	ret = Register_AF_CharDrv(client);
	if (ret)
		g_pstAF_I2Cclient = NULL;
	else
		dev_info(&client->dev, "MAINAF GT9768 ready: adapter=%d client=0x72 motor=0x0c\n",
			 client->adapter->nr);
out:
	mutex_unlock(&g_AF_Mutex);
	return ret;
}

static void AF_i2c_remove(struct i2c_client *client)
{
	int ret, power_ret;

	mutex_lock(&g_AF_Mutex);
	ret = af_release_driver(NULL, NULL);
	power_ret = camaf_power_off();
	if (ret || power_ret)
		dev_notice(&client->dev, "AF remove closure: motor=%d power=%d\n", ret, power_ret);
	g_pstAF_I2Cclient = NULL;
	g_AF_owner = NULL;
	g_AF_generation++;
	device_destroy(actuator_class, g_AF_devno);
	class_destroy(actuator_class);
	cdev_del(g_pAF_CharDrv);
	unregister_chrdev_region(g_AF_devno, 1);
	lens_device = NULL;
	actuator_class = NULL;
	g_pAF_CharDrv = NULL;
	mutex_unlock(&g_AF_Mutex);
}

static const struct of_device_id MAINAF_of_match[] = {
	{.compatible = "mediatek,camera_main_af"}, {}
};
static const struct i2c_device_id AF_i2c_id[] = {{AF_DRVNAME, 0}, {}};
static struct i2c_driver AF_i2c_driver = {
	.probe = AF_i2c_probe,
	.remove = AF_i2c_remove,
	.driver = {.name = AF_DRVNAME, .of_match_table = MAINAF_of_match},
	.id_table = AF_i2c_id,
};

static int AF_probe(struct platform_device *pdev)
{
	int ret;

	mutex_lock(&g_AF_Mutex);
	if (g_AF_platform || vcamaf_uncertain) {
		ret = g_AF_platform ? -EBUSY : -EUCLEAN;
		mutex_unlock(&g_AF_Mutex);
		return ret;
	}
	ret = camaf_power_init(pdev);
	if (!ret)
		g_AF_platform = pdev;
	else {
		/* A failed devm probe releases these handles before retry. */
		vcamaf_ldo = NULL;
		vcamaf_pio = NULL;
		vcamaf_pio_on = NULL;
		vcamaf_pio_off = NULL;
	}
	mutex_unlock(&g_AF_Mutex);
	if (ret)
		return ret; /* including retryable EPROBE_DEFER */
	ret = i2c_add_driver(&AF_i2c_driver);
	if (ret) {
		mutex_lock(&g_AF_Mutex);
		g_AF_platform = NULL;
		vcamaf_ldo = NULL;
		vcamaf_pio = NULL;
		vcamaf_pio_on = NULL;
		vcamaf_pio_off = NULL;
		mutex_unlock(&g_AF_Mutex);
	}
	return ret;
}

static void AF_remove(struct platform_device *pdev)
{
	i2c_del_driver(&AF_i2c_driver);
	mutex_lock(&g_AF_Mutex);
	g_AF_platform = NULL;
	vcamaf_ldo = NULL;
	vcamaf_pio = NULL;
	vcamaf_pio_on = NULL;
	vcamaf_pio_off = NULL;
	mutex_unlock(&g_AF_Mutex);
}

static const struct of_device_id gaf_of_device_id[] = {
	{.compatible = "mediatek,camera_af_lens"}, {}
};
static struct platform_driver g_stAF_Driver = {
	.probe = AF_probe,
	.remove = AF_remove,
	.driver = {.name = PLATFORM_DRIVER_NAME, .of_match_table = gaf_of_device_id},
};
/* The live camera_af_hw_node is the sole registration owner. */
module_platform_driver(g_stAF_Driver);
MODULE_DESCRIPTION("TB132FU MAINAF GT9768 lens driver");
MODULE_LICENSE("GPL");
