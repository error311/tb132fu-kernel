/* SPDX-License-Identifier: GPL-2.0 */
/* Included after the local config/probe definitions in teei_client_main.c. */
#ifndef TEEI_K52_LIFECYCLE_H
#define TEEI_K52_LIFECYCLE_H

bool teei_k52_ready;
static unsigned long teei_k52_owned;
static int teei_k52_cpuhp_state = -1;

static void teei_k52_acquired(unsigned int resource)
{
	teei_k52_owned |= 1UL << resource;
}

static void teei_config_exit(void)
{
	cdev_del(&teei_config_cdev);
	device_destroy(config_driver_class, teei_config_device_no);
	class_destroy(config_driver_class);
	unregister_chrdev_region(teei_config_device_no, 1);
}

static void teei_k52_release_resource(unsigned int resource, void *unused)
{
	switch (resource) {
	case K52_CONFIG:
		teei_config_exit();
		break;
	case K52_SYSFS:
		remove_sysfs(g_teei_pdev);
		break;
	case K52_FP:
		teei_fp_exit();
		break;
	case K52_KEYMASTER:
		teei_keymaster_exit();
		break;
	case K52_SOTER:
		soter_driver_exit();
		break;
	case K52_TEE_CORE:
		teei_tee_exit();
		break;
	case K52_VFS:
		teei_vfs_exit();
		break;
	case K52_LOG_THREAD:
		kthread_stop(teei_log_task);
		teei_log_task = NULL;
		break;
	case K52_BDRV_THREAD:
		kthread_stop(teei_bdrv_task);
		teei_bdrv_task = NULL;
		break;
	case K52_CPUHP:
#if !IS_ENABLED(CONFIG_MICROTRUST_DYNAMIC_CORE)
		cpuhp_remove_state_nocalls(teei_k52_cpuhp_state);
		teei_k52_cpuhp_state = -1;
#endif
		break;
	case K52_SWITCH_THREAD:
		kthread_stop(teei_switch_task);
		teei_switch_task = NULL;
		break;
	case K52_CDEV:
		cdev_del(&teei_client_cdev);
		break;
	case K52_DEVICE:
		device_destroy(driver_class, teei_client_device_no);
		break;
	case K52_CLASS:
		class_destroy(driver_class);
		break;
	case K52_LOG_PROBED:
		tz_log_remove(tz_drv_state->tz_log_pdev);
		break;
	case K52_LOG_ADDED:
		platform_device_del(tz_drv_state->tz_log_pdev);
		break;
	case K52_LOG_DEVICE:
		platform_device_put(tz_drv_state->tz_log_pdev);
		tz_drv_state->tz_log_pdev = NULL;
		break;
	case K52_STATE:
		mutex_destroy(&tz_drv_state->smc_lock);
		kfree(tz_drv_state);
		tz_drv_state = NULL;
		break;
	case K52_PLATFORM:
		platform_driver_unregister(&teei_driver);
		break;
	case K52_CHRDEV:
		unregister_chrdev_region(teei_client_device_no, 1);
		break;
	}
}

static int teei_client_init(void)
{
	struct device *class_dev;
	struct sched_param param = { .sched_priority = 51 };
	int ret;

	ret = alloc_chrdev_region(&teei_client_device_no, 0, 1, TEEI_CLIENT_DEV);
	if (ret)
		return ret;
	teei_k52_acquired(K52_CHRDEV);
	ret = platform_driver_register(&teei_driver);
	if (ret)
		goto fail;
	teei_k52_acquired(K52_PLATFORM);
	if (!g_teei_pdev) {
		ret = teei_k52_probe_error;
		goto fail;
	}

	tz_drv_state = kzalloc(sizeof(*tz_drv_state), GFP_KERNEL);
	if (!tz_drv_state) {
		ret = -ENOMEM;
		goto fail;
	}
	mutex_init(&tz_drv_state->smc_lock);
	ATOMIC_INIT_NOTIFIER_HEAD(&tz_drv_state->notifier);
	teei_k52_acquired(K52_STATE);
	tz_drv_state->tz_log_pdev = platform_device_alloc("tz_log", 0);
	if (!tz_drv_state->tz_log_pdev) {
		ret = -ENOMEM;
		goto fail;
	}
	teei_k52_acquired(K52_LOG_DEVICE);
	ret = platform_device_add(tz_drv_state->tz_log_pdev);
	if (ret)
		goto fail;
	teei_k52_acquired(K52_LOG_ADDED);
	ret = tz_log_probe(tz_drv_state->tz_log_pdev);
	if (ret)
		goto fail;
	teei_k52_acquired(K52_LOG_PROBED);
	driver_class = class_create(TEEI_CLIENT_DEV);
	if (IS_ERR(driver_class)) {
		ret = PTR_ERR(driver_class);
		goto fail;
	}
	teei_k52_acquired(K52_CLASS);
	class_dev = device_create(driver_class, NULL, teei_client_device_no,
				  NULL, TEEI_CLIENT_DEV);
	if (IS_ERR(class_dev)) {
		ret = PTR_ERR(class_dev);
		goto fail;
	}
	teei_k52_acquired(K52_DEVICE);
	cdev_init(&teei_client_cdev, &teei_client_fops);
	teei_client_cdev.owner = THIS_MODULE;
	ret = cdev_add(&teei_client_cdev, teei_client_device_no, 1);
	if (ret)
		goto fail;
	teei_k52_acquired(K52_CDEV);

	init_teei_switch_comp();
	teei_init_task_link();
	init_bdrv_comp_fn();
	init_tlog_comp_fn();
	teei_cpu_id = (read_cpuid_mpidr() & MPIDR_MT_BITMASK) ?
		teei_cpu_id_arm82 : teei_cpu_id_arm80;
	teei_switch_task = kthread_create(teei_switch_fn, NULL, "teei_switch_thread");
	if (IS_ERR(teei_switch_task)) {
		ret = PTR_ERR(teei_switch_task);
		goto fail;
	}
	teei_k52_acquired(K52_SWITCH_THREAD);
#if !IS_ENABLED(CONFIG_MICROTRUST_DYNAMIC_CORE)
	teei_cpus_write_lock();
#ifdef TEEI_SWITCH_BIG_CORE
	if (cpu_online(TZ_PREFER_BIND_CORE)) {
		current_cpu_id = TZ_PREFER_BIND_CORE;
		teei_move_cpu_context(current_cpu_id, 0);
	}
#endif
	cpumask_set_cpu(get_current_cpuid(), &mask);
	ret = set_cpus_allowed_ptr(teei_switch_task, &mask);
	teei_cpus_write_unlock();
	if (ret)
		goto fail;
	teei_k52_cpuhp_state = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
			"tee/teei:online", nq_cpu_up_prep, nq_cpu_down_prep);
	if (teei_k52_cpuhp_state < 0) {
		ret = teei_k52_cpuhp_state;
		goto fail;
	}
	teei_k52_acquired(K52_CPUHP);
#endif
	teei_bdrv_task = kthread_create(teei_bdrv_fn, NULL, "teei_bdrv_thread");
	if (IS_ERR(teei_bdrv_task)) {
		ret = PTR_ERR(teei_bdrv_task);
		goto fail;
	}
	teei_k52_acquired(K52_BDRV_THREAD);
	ret = sched_setscheduler_nocheck(teei_bdrv_task, SCHED_FIFO, &param);
	if (ret)
		goto fail;
	teei_log_task = kthread_create(teei_log_fn, NULL, "teei_log_thread");
	if (IS_ERR(teei_log_task)) {
		ret = PTR_ERR(teei_log_task);
		goto fail;
	}
	teei_k52_acquired(K52_LOG_THREAD);

	ret = teei_vfs_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_VFS);
	ret = teei_tee_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_TEE_CORE);
	ret = soter_driver_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_SOTER);
	ret = teei_keymaster_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_KEYMASTER);
	ret = teei_fp_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_FP);
	ret = init_sysfs(g_teei_pdev);
	if (ret)
		goto fail;
	teei_k52_acquired(K52_SYSFS);
	ret = teei_config_init();
	if (ret)
		goto fail;
	teei_k52_acquired(K52_CONFIG);
#if IS_ENABLED(CONFIG_MTK_TEE_GP_COORDINATOR)
	/* No fallible local initialization follows this external registration. */
	if (!register_gp_api()) {
		ret = -EIO;
		goto fail;
	}
#endif
	wake_up_process(teei_switch_task);
	wake_up_process(teei_bdrv_task);
	wake_up_process(teei_log_task);
	smp_store_release(&teei_k52_ready, true);
	return 0;
fail:
	smp_store_release(&teei_k52_ready, false);
	teei_k52_unwind(&teei_k52_owned, teei_k52_release_resource, NULL);
	return ret;
}

static void teei_client_exit(void)
{
	/* Built-in target: no runtime unload or sysfs unbind is offered. */
	smp_store_release(&teei_k52_ready, false);
	teei_k52_unwind(&teei_k52_owned, teei_k52_release_resource, NULL);
}
#endif
