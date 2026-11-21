/* SPDX-License-Identifier: GPL-2.0-only */
/* Regulator operations can retire old PPS work. Run them outside TCPM's
 * mutex; its physical VBUS notifications still decide when power is ready.
 * This work has no polling timer, reset, or fabricated VBUS completion.
 */
struct fitted_source {
	struct regulator *vbus;
	struct device *dev;
	struct wakeup_source *wake;
	struct work_struct work;
	struct mutex operation;
	spinlock_t request;
	u64 epoch, generation, applied;
	bool wanted, closing, held;
	int error, first_error;
};

static DEFINE_MUTEX(source_quarantine_lock);
static struct fitted_source *source_quarantined;

static int fitted_source_disable(struct fitted_source *s)
{
	int ret;
	lockdep_assert_held(&s->operation);
	if (s->held) {
		ret = regulator_disable(s->vbus);
		/* The selected provider checks OPA OFF and restores its owned bank.
		 * Do not lose the real consumer vote on a failed inverse. */
		if (!ret) WRITE_ONCE(s->held, false);
		return ret;
	}
	ret = regulator_is_enabled(s->vbus);
	return ret < 0 ? ret : ret ? -EUCLEAN : 0;
}

static void fitted_source_work(struct work_struct *work)
{
	struct fitted_source *s = container_of(work, struct fitted_source, work);
	unsigned long flags;
	u64 generation, latest;
	bool wanted, closing, again = false;
	int ret = 0, inverse;
	mutex_lock(&s->operation);
	spin_lock_irqsave(&s->request, flags);
	generation = s->generation;
	wanted = s->wanted;
	closing = s->closing;
	spin_unlock_irqrestore(&s->request, flags);
	if (wanted && !closing) {
		if (!s->held) {
			ret = regulator_enable(s->vbus);
			if (!ret) WRITE_ONCE(s->held, true);
		} else {
			ret = regulator_is_enabled(s->vbus);
			ret = ret < 0 ? ret : ret == 1 ? 0 : -EIO;
		}
	} else {
		ret = fitted_source_disable(s);
	}
	spin_lock_irqsave(&s->request, flags);
	latest = s->generation;
	closing = s->closing;
	again = latest != generation || s->wanted != wanted || closing;
	spin_unlock_irqrestore(&s->request, flags);
	if (((again || ret) && s->held) || closing) {
		inverse = fitted_source_disable(s);
  if (closing) {
   /* The earlier enable may have been canceled before it acquired any
    * vote. Preserve that operation's result, then independently prove the
    * latest OFF target rather than leaving a canceled intent as live VBUS. */
   if (ret && !s->first_error) s->first_error = ret;
   if (ret) dev_info(s->dev, "VBUS closing operation=%d OFF_inverse=%d\n", ret, inverse);
   ret = inverse;
  } else if (!ret) ret = inverse;
	}
	if (ret) {
		s->error = ret;
		if (!s->first_error) {
			s->first_error = ret;
			dev_err(s->dev, "VBUS source epoch=%llu generation=%llu wanted=%u held=%u error=%d\n",
				(unsigned long long)s->epoch, (unsigned long long)generation,
				wanted, s->held, ret);
		}
	} else {
		s->error = 0;
		spin_lock_irqsave(&s->request, flags);
		s->applied = s->held == (s->wanted && !s->closing) ? s->generation : generation;
		spin_unlock_irqrestore(&s->request, flags);
	}
	spin_lock_irqsave(&s->request, flags);
	/* A genuinely changed target gets a fresh operation after retiring the
	 * prior one. A failed request does not spin or silently retry itself. */
	if (!ret && !s->closing && s->generation != generation)
		queue_work(system_wq, &s->work);
	if (!s->held && !s->wanted && !s->error)
		__pm_relax(s->wake);
	spin_unlock_irqrestore(&s->request, flags);
	mutex_unlock(&s->operation);
}

static int fitted_source_request(struct fitted_source *s, bool wanted)
{
	unsigned long flags;
	int ret = 1; /* accepted control request, not a physical VBUS observation */
	if (!s) return wanted ? -EOPNOTSUPP : 1;
	spin_lock_irqsave(&s->request, flags);
	if (s->closing) {
		ret = wanted ? -ESHUTDOWN :
		      (READ_ONCE(s->held) || READ_ONCE(s->error)) ?
		      READ_ONCE(s->error) ?: -EUCLEAN : 1;
		goto out;
	}
	if (s->wanted == wanted && !READ_ONCE(s->error)) {
		if (wanted) {
			__pm_stay_awake(s->wake);
			queue_work(system_wq, &s->work);
		}
		goto out;
	}
	if (s->generation == U64_MAX) {
		s->closing = true;
		s->wanted = false;
		ret = wanted ? -EOVERFLOW : 1;
	} else {
		s->generation++;
		s->wanted = wanted;
	}
	/* Both primitives are IRQ-safe. Publishing work before dropping request
	 * exclusion means retirement cannot miss a callback paused before queue. */
	__pm_stay_awake(s->wake);
	queue_work(system_wq, &s->work);
out:
	spin_unlock_irqrestore(&s->request, flags);
	return ret;
}

static int fitted_source_retire(struct fitted_source *s)
{
	unsigned long flags;
	int ret;
 bool complete;
	if (!s) return 0;
	spin_lock_irqsave(&s->request, flags);
 complete = s->closing && !s->wanted && !READ_ONCE(s->held) &&
            !READ_ONCE(s->error) && s->applied == s->generation;
 if (!complete) {
  s->closing = true;
  s->wanted = false;
  if (s->generation != U64_MAX) s->generation++;
  __pm_stay_awake(s->wake);
  queue_work(system_wq, &s->work);
 }
	spin_unlock_irqrestore(&s->request, flags);
	/* Caller holds neither TCPM/lifetime nor the operation mutex. */
	flush_work(&s->work);
	mutex_lock(&s->operation);
	ret = s->held ? s->error ?: -EUCLEAN : s->error;
	mutex_unlock(&s->operation);
	return ret;
}

static void fitted_source_destroy(struct fitted_source *s)
{
	if (!s) return;
	/* Only after tcpci_unregister_port withdrew/drained the real callbacks. */
	cancel_work_sync(&s->work);
	if (s->held || s->error) {
		mutex_lock(&source_quarantine_lock);
		if (source_quarantined && source_quarantined != s)
			dev_err(s->dev, "Additional retained VBUS owner; no recovery grant\n");
		else source_quarantined = s;
		mutex_unlock(&source_quarantine_lock);
		dev_err(s->dev, "VBUS source retained: held=%u error=%d first=%d\n",
			s->held, s->error, s->first_error);
		return;
	}
	regulator_put(s->vbus);
	wakeup_source_unregister(s->wake);
	put_device(s->dev);
	kfree(s);
}

static int fitted_source_create(struct fitted_tcpc *m)
{
	struct device_node *node, *canonical;
	struct i2c_client *supplier;
	struct device_link *link;
	struct fitted_source *s;
	int ret;
	mutex_lock(&source_quarantine_lock);
	ret = source_quarantined ? -EUCLEAN : 0;
	mutex_unlock(&source_quarantine_lock);
	if (ret) return ret;
	node = of_parse_phandle(m->client->dev.of_node, "source-vbus-supply", 0);
	canonical = of_find_node_by_path("/i2c5@11F00000/mt6360@34/chg/usb-otg-vbus");
	ret = node && node == canonical ? 0 : -EXDEV;
	of_node_put(canonical);
	if (ret) { of_node_put(node); return ret; }
	supplier = of_find_i2c_device_by_node(node->parent->parent);
	of_node_put(node);
	if (!supplier) return -EPROBE_DEFER;
	/* Managed ordering is against the actual PMU parent, not only its
	 * regulator class device, whose core link is stateless. */
	link = device_link_add(&m->client->dev, &supplier->dev,
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&supplier->dev);
	if (!link) return -EINVAL;
	if (!tb132fu_primary_published()) return -EPROBE_DEFER;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s) return -ENOMEM;
	s->vbus = regulator_get(&m->client->dev, "source-vbus");
	if (IS_ERR(s->vbus)) { ret = PTR_ERR(s->vbus); goto free; }
	ret = regulator_is_enabled(s->vbus);
	if (ret) { ret = ret < 0 ? ret : -EBUSY; goto put; }
	s->wake = wakeup_source_register(&m->client->dev, "tb132fu-source-transition");
	if (!s->wake) { ret = -ENOMEM; goto put; }
	s->dev = get_device(&m->client->dev);
	s->epoch = m->owner_epoch;
	mutex_init(&s->operation);
	spin_lock_init(&s->request);
	INIT_WORK(&s->work, fitted_source_work);
	m->source = s;
	return 0;
put:
	regulator_put(s->vbus);
free:
	kfree(s);
	return ret;
}
