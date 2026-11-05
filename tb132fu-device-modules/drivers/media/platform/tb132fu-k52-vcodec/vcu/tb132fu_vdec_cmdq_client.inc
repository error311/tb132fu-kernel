/* SPDX-License-Identifier: GPL-2.0-only */
/* Passive fitted DEC client and exact event binding; no command is submitted. */
static int tb132fu_vcu_dec_cmdq_init(struct mtk_vcu *vcu)
{
 static const struct { unsigned int slot; const char *name; u32 event; } events[] = {
 { 0, "vdec_pic_start", 448 },
 { 1, "vdec_decode_done", 449 },
 { 2, "vdec_pause", 450 },
 { 3, "vdec_dec_error", 451 },
 { 4, "vdec_mc_busy_overflow_timeout", 452 },
 { 5, "vdec_all_dram_req_done", 453 },
 { 6, "vdec_ini_fetch_rdy", 454 },
 { 7, "vdec_process_flag", 455 },
 { 8, "vdec_search_start_code_done", 456 },
 { 9, "vdec_ref_reorder_done", 457 },
 { 10, "vdec_wp_tble_done", 458 },
 { 11, "vdec_count_sram_clr_done", 459 },
 { 15, "vdec_gce_cnt_op_threshold", 463 },
 { 16, "vdec_lat_pic_start", 256 },
 { 17, "vdec_lat_decode_done", 257 },
 { 18, "vdec_lat_pause", 258 },
 { 19, "vdec_lat_dec_error", 259 },
 { 20, "vdec_lat_mc_busy_overflow_timeout", 260 },
 { 21, "vdec_lat_all_dram_req_done", 261 },
 { 22, "vdec_lat_ini_fetch_rdy", 262 },
 { 23, "vdec_lat_process_flag", 263 },
 { 24, "vdec_lat_search_start_code_done", 264 },
 { 25, "vdec_lat_ref_reorder_done", 265 },
 { 26, "vdec_lat_wp_tble_done", 266 },
 { 27, "vdec_lat_count_sram_clr_done", 267 },
 { 31, "vdec_lat_gce_cnt_op_threshold", 271 },
 };
 struct device_node *node = NULL, *gce = NULL, *mailbox = NULL;
 struct of_phandle_args spec = { };
 struct cmdq_client *client;
 struct device *dev = vcu->dev;
 u32 count;
 unsigned int i;
 int index, ret = -EINVAL;
 node = of_find_node_by_path("/vcu@16000000");
 gce = of_find_node_by_path("/gce_mbox@10228000");
 mailbox = node ? of_parse_phandle(node, "mediatek,mailbox-gce", 0) : NULL;
 if (!node || !gce || dev->of_node != node || mailbox != gce ||
     !of_device_is_compatible(node, "mediatek-vcu") ||
     !of_device_is_compatible(gce, "mediatek,mt6885-gce") ||
     !of_device_is_available(node) || !of_device_is_available(gce) ||
     vcu->vcuid || vcu->gce_th_num[VCU_VDEC] != 1 || vcu->gce_gpr[0] != 10 ||
     of_property_read_u32(node, "mediatek,dec_gce_th_num", &count) || count != 1)
  goto out;
 ret = of_parse_phandle_with_args(node, "mboxes", "#mbox-cells", 0, &spec);
 if (ret) goto out;
 ret = spec.np == gce && spec.args_count == 3 && spec.args[0] == 16 &&
       spec.args[1] == 0 && spec.args[2] == 1 ? 0 : -EXDEV;
 of_node_put(spec.np); spec.np = NULL;
 if (ret) goto out;
 for (i = 0; i < ARRAY_SIZE(events); i++) {
  if (events[i].slot >= GCE_EVENT_MAX) { ret = -EOVERFLOW; goto out; }
  index = of_property_match_string(node, "gce-event-names", events[i].name);
  if (index < 0) { ret = index; goto out; }
  ret = of_parse_phandle_with_args(node, "gce-events", "#gce-event-cells", index, &spec);
  if (ret) goto out;
  ret = spec.np == gce && spec.args_count == 1 &&
        spec.args[0] == events[i].event ? 0 : -EXDEV;
  of_node_put(spec.np); spec.np = NULL;
  if (ret) goto out;
  vcu->gce_codec_eid[events[i].slot] = events[i].event;
 }
 if (vcu->clt_vdec[0] || vcu->clt_base) { ret = -EALREADY; goto out; }
 vcu->clt_base = cmdq_register_device(dev); /* probe-managed metadata */
 if (!vcu->clt_base) { ret = -ENOMEM; goto out; }
 client = cmdq_mbox_create_checked(dev, 0);
 if (IS_ERR_OR_NULL(client)) {
  ret = client ? PTR_ERR(client) : -EIO;
  goto out;
 }
 vcu->clt_vdec[0] = client; /* Explicitly retained even on a failed check. */
 ret = cmdq_mbox_vdec_client_check(client, false);
 if (!ret) vcu->native_dec_cmdq_ready = true;
out:
 of_node_put(spec.np); of_node_put(mailbox); of_node_put(gce); of_node_put(node);
 return ret;
}
/* Probe has not published native_ready or any provider/global/file actor.
 * Fitted startup only reserved an empty software channel. This is not a stop
 * or retirement operation for a client which ever acquired/ran hardware.
 */
static int tb132fu_vcu_dec_cmdq_release_unpublished(struct mtk_vcu *vcu)
{
 int ret;
 /* Early probe failures may precede initialization of native_packets. */
 if (!vcu->clt_vdec[0])
  return vcu->native_dec_cmdq_ready ? -EUCLEAN : 0;
 if (vcu->native_ready || atomic_read(&vcu->open_cnt) ||
     !list_empty(&vcu->native_packets)) return -EBUSY;
 ret = cmdq_mbox_vdec_destroy_unused(vcu->clt_vdec[0]);
 if (ret) return ret;
 vcu->clt_vdec[0] = NULL;
 vcu->native_dec_cmdq_ready = false;
 return 0;
}
