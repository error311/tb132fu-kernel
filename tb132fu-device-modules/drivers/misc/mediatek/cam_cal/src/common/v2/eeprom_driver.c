// SPDX-License-Identifier: GPL-2.0
/* Copyright (c) 2019 MediaTek Inc. */

#define pr_fmt(fmt) "CAM_CAL: " fmt

#include <linux/build_bug.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/soc/mediatek/mtk_tb132fu_camera_frontend.h>

#include "cam_cal.h"
#include "cam_cal_list.h"
#include "eeprom_driver.h"
#include "eeprom_i2c_common_driver.h"
#include "kd_imgsensor.h"

static_assert(sizeof(struct CAM_CAL_SENSOR_INFO) == 4);
static_assert(CAM_CALIOC_S_SENSOR_INFO == 0x4004690a);

static const unsigned int fitted_sensor_ids[MAX_EEPROM_NUMBER][2] = {
	{OV13B10LZ_SENSOR_ID, 0},
	{GC08A3_SENSOR_ID, S5K4H7_SENSOR_ID},
};

static const char *const eeprom_class_names[MAX_EEPROM_NUMBER] = {
	"camera_eepromdrv0", "camera_eepromdrv1",
};

static bool eeprom_owned(struct EEPROM_DRV_FD_DATA *pdata)
{
	return pdata && pdata->owner && pdata->owner == task_tgid(current);
}

static struct stCAM_CAL_LIST_STRUCT *get_list(unsigned int sensor_id)
{
	struct stCAM_CAL_LIST_STRUCT *entry = NULL;

	if (cam_cal_get_sensor_list(&entry))
		return NULL;
	for (; entry && entry->sensorID; entry++)
		if (entry->sensorID == sensor_id && entry->readCamCalData)
			return entry;
	return NULL;
}

static int read_region(struct EEPROM_DRV_FD_DATA *pdata,
		       struct stCAM_CAL_LIST_STRUCT *entry, u8 *buf,
		       unsigned int offset, unsigned int size)
{
	struct EEPROM_DRV *pdrv = pdata->pdrv;
	bool physical = entry->readCamCalData == Common_read_region;
	unsigned int count;
	int ret;

	/* The HAL helper already owns the sensorPowerOn/Off calls. Physical
	 * EEPROM traffic shares the existing frontend/native admission and sensor
	 * mutex with ID, power, stream and MAINAF traffic. The cache callback has
	 * no bus or rail access, and can answer metadata after ID power-off.
	 * Do not add sensor_power_ready(): it does not describe EEPROM power.
	 */
	ret = tb132fu_camera_sensor_lock(pdata->owner, physical);
	if (ret)
		return ret;
	mutex_lock(&pdrv->eeprom_mutex);
	if (!pdrv->live || !pdrv->pi2c_client) {
		ret = -ENODEV;
		goto out;
	}
	if (physical) {
		/* Legacy table address is 8-bit; keep the registered DT client at
		 * 0x50 and send explicitly to the fitted EEPROM at 0x58.
		 */
		ret = cam_cal_read_region(pdrv->pi2c_client, entry->slaveID >> 1,
					 offset, buf, size);
	} else {
		/* gc08a3_read_region copies existing checksum-checked OTP blocks
		 * by size (1/40/1868), preserving its donor offset convention.
		 * ID population uses the same sensor lock, so the cache is stable.
		 */
		count = entry->readCamCalData(pdrv->pi2c_client, offset, buf, size);
		ret = count == size ? size : -ENODATA;
	}
out:
	mutex_unlock(&pdrv->eeprom_mutex);
	tb132fu_camera_sensor_unlock();
	return ret;
}

static int eeprom_open(struct inode *inode, struct file *file)
{
	struct EEPROM_DRV *pdrv = container_of(inode->i_cdev, struct EEPROM_DRV, cdev);
	struct EEPROM_DRV_FD_DATA *pdata;
	int ret = 0;

	pdata = kzalloc(sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;
	mutex_lock(&pdrv->eeprom_mutex);
	if (!pdrv->live) {
		ret = -ENODEV;
	} else {
		/* cdev_device_add pins this embedded device through cdev lookup;
		 * each open fd also pins it through remove/unbind.
		 */
		get_device(&pdrv->dev);
		pdata->pdrv = pdrv;
		pdata->owner = get_pid(task_tgid(current));
		mutex_init(&pdata->mutex);
		file->private_data = pdata;
		file->f_mode |= FMODE_ATOMIC_POS;
	}
	mutex_unlock(&pdrv->eeprom_mutex);
	if (ret)
		kfree(pdata);
	return ret;
}

static int eeprom_release(struct inode *inode, struct file *file)
{
	struct EEPROM_DRV_FD_DATA *pdata = file->private_data;

	if (pdata) {
		put_pid(pdata->owner);
		put_device(&pdata->pdrv->dev);
		kfree(pdata);
		file->private_data = NULL;
	}
	return 0;
}

static ssize_t eeprom_read(struct file *file, char __user *buffer,
			   size_t size, loff_t *offset)
{
	struct EEPROM_DRV_FD_DATA *pdata = file->private_data;
	struct stCAM_CAL_LIST_STRUCT *entry;
	unsigned int limit;
	u8 *buf;
	ssize_t ret;

	if (!eeprom_owned(pdata))
		return -EACCES;
	mutex_lock(&pdata->mutex);
	entry = get_list(pdata->sensor_info.sensor_id);
	if (!entry) {
		ret = -EINVAL;
		goto out;
	}
	limit = entry->maxEepromSize;
	/* Bound before allocation and before narrowing loff_t/size_t. */
	if (*offset < 0 || *offset > limit || size > limit - *offset) {
		ret = -EINVAL;
		goto out;
	}
	if (!size) {
		ret = 0;
		goto out;
	}
	buf = kmalloc(size, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto out;
	}
	ret = read_region(pdata, entry, buf, *offset, size);
	if (ret >= 0 && ret != size)
		ret = -EIO;
	if (ret >= 0) {
		if (copy_to_user(buffer, buf, size))
			ret = -EFAULT;
		else
			*offset += size;
	}
	kfree(buf);
out:
	mutex_unlock(&pdata->mutex);
	return ret;
}

static ssize_t eeprom_write(struct file *file, const char __user *buffer,
			    size_t size, loff_t *offset)
{
	if (!eeprom_owned(file->private_data))
		return -EACCES;
	return -EOPNOTSUPP;
}

static loff_t eeprom_seek(struct file *file, loff_t offset, int whence)
{
	struct EEPROM_DRV_FD_DATA *pdata = file->private_data;
	loff_t ret;

	if (!eeprom_owned(pdata))
		return -EACCES;
	mutex_lock(&pdata->mutex);
	mutex_lock(&pdata->pdrv->eeprom_mutex);
	ret = pdata->pdrv->live ?
		fixed_size_llseek(file, offset, whence, DEFAULT_MAX_EEPROM_SIZE_8K) :
		-ENODEV;
	mutex_unlock(&pdata->pdrv->eeprom_mutex);
	mutex_unlock(&pdata->mutex);
	return ret;
}

static long eeprom_ioctl(struct file *file, unsigned int command, unsigned long arg)
{
	struct EEPROM_DRV_FD_DATA *pdata = file->private_data;
	struct CAM_CAL_SENSOR_INFO info;
	long ret = 0;

	if (!eeprom_owned(pdata))
		return -EACCES;
	/* Installed arm64 HAL sends 0x4004690a and exactly one u32. */
	if (command != CAM_CALIOC_S_SENSOR_INFO)
		return -ENOTTY;
	if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
		return -EFAULT;
	if ((info.sensor_id != fitted_sensor_ids[pdata->pdrv->index][0] &&
	     info.sensor_id != fitted_sensor_ids[pdata->pdrv->index][1]) ||
	    !get_list(info.sensor_id))
		return -EINVAL;
	mutex_lock(&pdata->mutex);
	mutex_lock(&pdata->pdrv->eeprom_mutex);
	if (!pdata->pdrv->live)
		ret = -ENODEV;
	else
		pdata->sensor_info = info;
	mutex_unlock(&pdata->pdrv->eeprom_mutex);
	mutex_unlock(&pdata->mutex);
	return ret;
}

#ifdef CONFIG_COMPAT
static long eeprom_compat_ioctl(struct file *file, unsigned int command,
				unsigned long arg)
{
	/* The supported structure has no pointers and the same size on both ABIs. */
	return eeprom_ioctl(file, command, (unsigned long)compat_ptr(arg));
}
#endif

static const struct file_operations eeprom_fops = {
	.owner = THIS_MODULE,
	.open = eeprom_open,
	.release = eeprom_release,
	.read = eeprom_read,
	.write = eeprom_write,
	.llseek = eeprom_seek,
	.unlocked_ioctl = eeprom_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = eeprom_compat_ioctl,
#endif
};

static void eeprom_device_release(struct device *dev)
{
	kfree(container_of(dev, struct EEPROM_DRV, dev));
}

static int retrieve_index(struct i2c_client *client, unsigned int *index)
{
	struct device_node *bus = client->adapter->dev.of_node;
	struct resource resource;
	u32 id;

	if (of_node_name_eq(client->dev.of_node, "camera_eeprom0"))
		*index = 0;
	else if (of_node_name_eq(client->dev.of_node, "camera_eeprom1"))
		*index = 1;
	else
		return -ENODEV;
	/* Linux adapter numbers are dynamic (currently 9/11). Route by the
	 * actual live OF controller and child, not by those numbers.
	 */
	if (!of_device_is_compatible(bus, "mediatek,i2c") ||
	    of_property_read_u32(bus, "id", &id) ||
	    of_address_to_resource(bus, 0, &resource) ||
	    id != (*index ? 4 : 2) ||
	    resource.start != (*index ? 0x11d02000 : 0x11d01000) ||
	    client->addr != (*index ? 0x51 : 0x50) ||
	    (client->flags & I2C_CLIENT_TEN))
		return -ENODEV;
	return 0;
}

static int eeprom_probe(struct i2c_client *client)
{
	struct EEPROM_DRV *pdrv;
	unsigned int index;
	int ret;

	ret = retrieve_index(client, &index);
	if (ret)
		return ret;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	pdrv = kzalloc(sizeof(*pdrv), GFP_KERNEL);
	if (!pdrv)
		return -ENOMEM;
	device_initialize(&pdrv->dev);
	pdrv->dev.release = eeprom_device_release;
	pdrv->dev.parent = &client->dev;
	pdrv->index = index;
	pdrv->pi2c_client = client;
	mutex_init(&pdrv->eeprom_mutex);
	ret = dev_set_name(&pdrv->dev, "camera_eeprom%u", index);
	if (ret)
		goto put;
	ret = alloc_chrdev_region(&pdrv->dev.devt, 0, 1, dev_name(&pdrv->dev));
	if (ret)
		goto put;
	pdrv->pclass = class_create(eeprom_class_names[index]);
	if (IS_ERR(pdrv->pclass)) {
		ret = PTR_ERR(pdrv->pclass);
		goto unregister;
	}
	pdrv->dev.class = pdrv->pclass;
	cdev_init(&pdrv->cdev, &eeprom_fops);
	pdrv->cdev.owner = THIS_MODULE;
	/* All state is valid before the cdev becomes visible. */
	pdrv->live = true;
	ret = cdev_device_add(&pdrv->cdev, &pdrv->dev);
	if (ret) {
		/* Even a failed add can race a successful open. */
		mutex_lock(&pdrv->eeprom_mutex);
		pdrv->live = false;
		pdrv->pi2c_client = NULL;
		mutex_unlock(&pdrv->eeprom_mutex);
		class_destroy(pdrv->pclass);
		goto unregister;
	}
	i2c_set_clientdata(client, pdrv);
	dev_info(&client->dev, "%s ready; calibration IDs=%#x/%#x\n",
		 dev_name(&pdrv->dev), fitted_sensor_ids[index][0],
		 fitted_sensor_ids[index][1]);
	return 0;
unregister:
	unregister_chrdev_region(pdrv->dev.devt, 1);
put:
	put_device(&pdrv->dev);
	return ret;
}

static void eeprom_remove(struct i2c_client *client)
{
	struct EEPROM_DRV *pdrv = i2c_get_clientdata(client);

	/* Drain any admitted read before detaching its I2C client. Retained fds
	 * keep only the instance alive and fail after this point.
	 */
	mutex_lock(&pdrv->eeprom_mutex);
	pdrv->live = false;
	pdrv->pi2c_client = NULL;
	mutex_unlock(&pdrv->eeprom_mutex);
	cdev_device_del(&pdrv->cdev, &pdrv->dev);
	class_destroy(pdrv->pclass);
	unregister_chrdev_region(pdrv->dev.devt, 1);
	i2c_set_clientdata(client, NULL);
	put_device(&pdrv->dev);
}

static const struct of_device_id eeprom_of_match[] = {
	{ .compatible = "mediatek,camera_eeprom" },
	{ }
};
MODULE_DEVICE_TABLE(of, eeprom_of_match);

static struct i2c_driver eeprom_driver = {
	.driver = {
		.name = "mediatek,camera_eeprom",
		.of_match_table = eeprom_of_match,
	},
	.probe = eeprom_probe,
	.remove = eeprom_remove,
};
module_i2c_driver(eeprom_driver);

MODULE_DESCRIPTION("TB132FU fitted camera calibration, legacy v2 ABI");
MODULE_AUTHOR("Mediatek");
MODULE_LICENSE("GPL v2");
