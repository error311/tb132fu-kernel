/* SPDX-License-Identifier: GPL-2.0 */
/* One log-state owner: never copy a registered notifier into platform_data. */
int tz_log_probe(struct platform_device *pdev)
{
	struct tz_log_state *s;
	int ret;

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	spin_lock_init(&s->lock);
	s->dev = &pdev->dev;
	s->log_pages = teei_k52_alloc_pages(TZ_LOG_SIZE, GFP_KERNEL);
	if (!s->log_pages) {
		ret = -ENOMEM;
		goto free_state;
	}
	s->log = page_address(s->log_pages);
	s->boot_log_pages = teei_k52_alloc_pages(TZ_LOG_SIZE, GFP_KERNEL);
	if (!s->boot_log_pages) {
		ret = -ENOMEM;
		goto free_log;
	}
	s->boot_log = page_address(s->boot_log_pages);
	s->boot_log->put = 0;
	s->boot_log->sz = rounddown_pow_of_two(TZ_LOG_SIZE - sizeof(struct boot_log_rb));
	s->panic_notifier.notifier_call = tz_log_panic_notify;
	ret = atomic_notifier_chain_register(&panic_notifier_list, &s->panic_notifier);
	if (ret)
		goto free_boot_log;
	platform_set_drvdata(pdev, s);
	g_tz_log_state = s;
#ifdef ENABLED_TEEI_BOOT_LOG
	tz_log_debugfs_init();
#endif
	return 0;
free_boot_log:
	__free_pages(s->boot_log_pages, get_order(TZ_LOG_SIZE));
free_log:
	__free_pages(s->log_pages, get_order(TZ_LOG_SIZE));
free_state:
	kfree(s);
	return ret;
}

int tz_log_remove(struct platform_device *pdev)
{
	struct tz_log_state *s = platform_get_drvdata(pdev);

	if (!s)
		return 0;
#ifdef ENABLED_TEEI_BOOT_LOG
	debugfs_remove_recursive(root_entry);
	root_entry = NULL;
#endif
	atomic_notifier_chain_unregister(&panic_notifier_list, &s->panic_notifier);
	platform_set_drvdata(pdev, NULL);
	g_tz_log_state = NULL;
	__free_pages(s->boot_log_pages, get_order(TZ_LOG_SIZE));
	__free_pages(s->log_pages, get_order(TZ_LOG_SIZE));
	kfree(s);
	return 0;
}
