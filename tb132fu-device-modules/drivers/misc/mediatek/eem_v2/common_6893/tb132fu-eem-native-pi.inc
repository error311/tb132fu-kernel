/* SPDX-License-Identifier: GPL-2.0-only */
/* K52 may consume a bootloader PI prefix instead of the raw efuse prefix.
 * Read only its authenticated, no-map reserved range, then release the map.
 * The optional AEE history writer is not part of the fitted transaction. */
static int eem_native_read_picachu(void)
{
 struct device_node *node;
 struct reserved_mem *reserved;
 struct resource resource;
 struct eem_devinfo candidate = eem_devinfo;
 u32 words[NR_HW_RES_FOR_BANK], again[NR_HW_RES_FOR_BANK];
 u32 before, after;
 phys_addr_t physical;
 const size_t bytes = 0x80000;
 void __iomem *mapping = NULL, *payload;
 unsigned int count, i;
 int ret = 0;
 BUILD_BUG_ON(sizeof(candidate) != sizeof(words));
 physical = eem_read(EEMSPARE0);
 eem_native_owner.pi_physical = physical;
 if (!physical)
  return 0;
 node = of_find_node_by_path("/reserved-memory/mblock-16-PICACHU");
 if (!node)
  return -ENODEV;
 if (of_node_check_flag(node, OF_DYNAMIC) || !of_device_is_available(node) ||
     !of_property_read_bool(node, "no-map")) {
  ret = -EXDEV;
  goto out_pi;
 }
 ret = of_address_to_resource(node, 0, &resource);
 if (ret)
  goto out_pi;
 reserved = of_reserved_mem_lookup(node);
 if (!reserved || reserved->base != resource.start ||
     reserved->size != resource_size(&resource) ||
     bytes > reserved->size || physical < reserved->base ||
     physical - reserved->base > reserved->size - bytes || (physical & 3)) {
  ret = -ERANGE;
  goto out_pi;
 }
 mapping = ioremap_wc(physical, bytes);
 if (!mapping) {
  ret = -ENOMEM;
  goto out_pi;
 }
 payload = mapping + 0x60000;
 before = readl(payload);
 eem_native_owner.pi_header = before;
 if ((before >> 24) != 0xa5)
  goto out_pi; /* K52 leaves the actual silicon data unchanged. */
 count = min_t(unsigned int, (before >> 8) & 0xff, NR_HW_RES_FOR_BANK);
 if (!count || !readl(payload + sizeof(u32)))
  goto out_pi; /* No valid replacement prefix, matching K52's fallback. */
 for (i = 0; i < count; i++)
  words[i] = readl(payload + (i + 1) * sizeof(u32));
 rmb();
 for (i = 0; i < count; i++)
  again[i] = readl(payload + (i + 1) * sizeof(u32));
 after = readl(payload);
 if (before != after || memcmp(words, again, count * sizeof(u32))) {
  ret = -EAGAIN;
  goto out_pi;
 }
 memcpy(&candidate, words, count * sizeof(u32));
 /* Preserve the original silicon-bank programmed-data check. Never turn
  * an invalid replacement into default/synthetic calibration bytes. */
 if (!((u32 *)&candidate)[1]) {
  ret = -ENODATA;
  goto out_pi;
 }
 eem_devinfo = candidate;
 eem_native_owner.pi_words = count;
 eem_native_owner.pi_applied = true;
out_pi:
 if (mapping)
  iounmap(mapping);
 of_node_put(node);
 return ret;
}
