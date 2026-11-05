/* SPDX-License-Identifier: GPL-2.0-only */
/* Passive construction: exact fitted channels17/18 and firmware event ABI. */
static int tb132fu_vcu_enc_cmdq_init(struct mtk_vcu *vcu)
{
 static const struct { unsigned int slot; const char *name; u32 id; } events[] = {
  { VENC_EOF, "venc_eof", 417 },
  { VENC_EOF_C1, "venc_eof_c1", 385 },
  { VENC_WP_2ND_DONE, "venc_wp_2nd_done", 426 },
  { VENC_WP_3ND_DONE, "venc_wp_3nd_done", 427 },
 };
 struct of_phandle_args spec = {};
 struct device_node *gce;
 unsigned int i;
 int index, ret = -EXDEV;
 if (!vcu->clt_base || vcu->gce_th_num[VCU_VDEC] != 1 ||
     vcu->gce_th_num[VCU_VENC] != 2 || vcu->gce_gpr[0] != 10 ||
     vcu->gce_gpr[1] != 11) return -EXDEV;
 gce = of_parse_phandle(vcu->dev->of_node, "mediatek,mailbox-gce", 0);
 if (!gce) return -EINVAL;
 for (i = 0; i < ARRAY_SIZE(events); i++) {
  index = of_property_match_string(vcu->dev->of_node, "gce-event-names", events[i].name);
  if (index < 0) { ret = index; goto out; }
  ret = of_parse_phandle_with_args(vcu->dev->of_node, "gce-events",
                                  "#gce-event-cells", index, &spec);
  if (ret) goto out;
  ret = spec.np == gce && spec.args_count == 1 &&
        spec.args[0] == events[i].id ? 0 : -EXDEV;
  of_node_put(spec.np); spec.np = NULL;
  if (ret) goto out;
  vcu->gce_codec_eid[events[i].slot] = events[i].id;
 }
 for (i = 0; i < 2; i++) {
  if (vcu->clt_venc[i]) { ret = -EALREADY; goto out; }
  vcu->clt_venc[i] = cmdq_mbox_create_checked(vcu->dev, 1 + i);
  if (IS_ERR_OR_NULL(vcu->clt_venc[i])) {
   ret = vcu->clt_venc[i] ? PTR_ERR(vcu->clt_venc[i]) : -EPROBE_DEFER;
   vcu->clt_venc[i] = NULL; goto out;
  }
  ret = cmdq_mbox_venc_client_check(vcu->clt_venc[i], i, false);
  if (ret) goto out;
 }
out:
 of_node_put(spec.np); of_node_put(gce); return ret;
}

static int tb132fu_vcu_enc_cmdq_release_unpublished(struct mtk_vcu *vcu)
{
 unsigned int i;
 int ret;
 for (i = 2; i; i--) if (vcu->clt_venc[i - 1]) {
  if (vcu->native_ready || atomic_read(&vcu->open_cnt) ||
      !list_empty(&vcu->native_packets)) return -EBUSY;
  ret = cmdq_mbox_venc_destroy_unused(vcu->clt_venc[i - 1]);
  if (ret) return ret;
  vcu->clt_venc[i - 1] = NULL;
 }
 return 0;
}
