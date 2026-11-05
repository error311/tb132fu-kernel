// SPDX-License-Identifier: GPL-2.0
/* TB132FU single CCU loader: K52 firmware/signature and Lyriq 6.6 APIs. */
#include <linux/crypto.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <crypto/akcipher.h>
#include <crypto/hash.h>
#include <crypto/sha2.h>
#include <linux/unaligned.h>
#include "ccu_fw_pubk.h"
#include "tb132fu_ccu_firmware.h"

/* Public donor verification key; private signing material is never loaded. */
static CCU_FW_PUBK;

static int tb132fu_ccu_certificate(const struct firmware *image,
				  const struct tb132fu_ccu_fw_plan *plan,
				  u8 payload_hash[SHA256_DIGEST_SIZE])
{
	struct crypto_shash *sha;
	struct crypto_akcipher *rsa;
	struct akcipher_request *req = NULL;
	struct scatterlist src, dst;
	DECLARE_CRYPTO_WAIT(wait);
	u8 hash[SHA256_DIGEST_SIZE];
	u8 *signature = NULL, *digest = NULL;
	int ret;

	sha = crypto_alloc_shash("sha256", 0, 0);
	if (IS_ERR(sha))
		return PTR_ERR(sha);
	ret = crypto_shash_tfm_digest(sha, image->data, plan->signed_bytes, hash);
	crypto_free_shash(sha);
	if (ret)
		return ret;
	rsa = crypto_alloc_akcipher("rsa", 0, 0);
	if (IS_ERR(rsa))
		return PTR_ERR(rsa);
	ret = crypto_akcipher_set_pub_key(rsa, g_ccu_pubk, CCU_FW_PUBK_SZ);
	if (ret)
		goto out;
	if (crypto_akcipher_maxsize(rsa) != 256) {
		ret = -EINVAL;
		goto out;
	}
	signature = kmemdup(image->data + plan->certificate_offset + 16,
			    256, GFP_KERNEL);
	digest = kzalloc(256, GFP_KERNEL);
	req = akcipher_request_alloc(rsa, GFP_KERNEL);
	if (!signature || !digest || !req) {
		ret = -ENOMEM;
		goto out;
	}
	sg_init_one(&src, signature, 256);
	sg_init_one(&dst, digest, 256);
	akcipher_request_set_crypt(req, &src, &dst, 256, 256);
	akcipher_request_set_callback(req, CRYPTO_TFM_REQ_MAY_BACKLOG,
				      crypto_req_done, &wait);
	ret = crypto_wait_req(crypto_akcipher_encrypt(req), &wait);
	/* Preserve the exact K52/isp6s raw RSA tail-digest contract. */
	if (!ret && (req->dst_len != 256 || memcmp(digest + 224, hash, 32)))
		ret = -EKEYREJECTED;
	if (!ret)
		memcpy(payload_hash, hash, SHA256_DIGEST_SIZE);
out:
	if (req)
		akcipher_request_free(req);
	kfree_sensitive(signature);
	kfree_sensitive(digest);
	crypto_free_akcipher(rsa);
	memzero_explicit(hash, sizeof(hash));
	return ret;
}

int tb132fu_ccu_firmware_get(struct device *dev, size_t ddr_bytes,
			    struct tb132fu_ccu_firmware *fw)
{
	u8 payload_hash[SHA256_DIGEST_SIZE] = { 0 };
	int ret;

	if (!dev || !fw || fw->image)
		return -EINVAL;
	fw->metadata = (struct tb132fu_ccu_fw_metadata) { 0 };
	ret = request_firmware(&fw->image, "lib3a.ccu", dev);
	if (ret)
		return ret;
	ret = tb132fu_ccu_fw_plan(fw->image->data, fw->image->size, ddr_bytes,
				 &fw->plan);
	if (!ret)
		ret = tb132fu_ccu_certificate(fw->image, &fw->plan, payload_hash);
	if (!ret) {
		/* Metadata is optional. Authentication/loading remains mandatory.
		 * Consume only the retained signed firmware, before any RUN; never
		 * map or synchronize a live DMA buffer to answer READ36.
		 */
		(void)tb132fu_ccu_fw_metadata_extract(fw->image->data, fw->image->size,
						 &fw->plan, payload_hash, &fw->metadata);
	}
	memzero_explicit(payload_hash, sizeof(payload_hash));
	if (ret)
		tb132fu_ccu_firmware_put(fw);
	return ret;
}

void tb132fu_ccu_firmware_put(struct tb132fu_ccu_firmware *fw)
{
	if (!fw)
		return;
	release_firmware(fw->image);
	fw->image = NULL;
	memset(&fw->plan, 0, sizeof(fw->plan));
	fw->metadata = (struct tb132fu_ccu_fw_metadata) { 0 };
}

int tb132fu_ccu_firmware_load_ddr(const struct tb132fu_ccu_firmware *fw,
				 void *ddr, size_t ddr_bytes)
{
	unsigned int i;

	if (!fw || !fw->image || !ddr)
		return -EINVAL;
	/* Validate every destination before the first copy. */
	for (i = 0; i < fw->plan.segment_count; i++) {
		const struct tb132fu_ccu_fw_segment *s = &fw->plan.segments[i];

		if (s->target == TB132FU_CCU_FW_DDR &&
		    !tb132fu_ccu_fw_range(s->target_offset, s->memory_bytes, ddr_bytes))
			return -EINVAL;
	}
	for (i = 0; i < fw->plan.segment_count; i++) {
		const struct tb132fu_ccu_fw_segment *s = &fw->plan.segments[i];
		u8 *dst = ddr;

		if (s->target != TB132FU_CCU_FW_DDR)
			continue;
		dst += s->target_offset;
		memcpy(dst, fw->image->data + s->file_offset, s->file_bytes);
		memset(dst + s->file_bytes, 0, s->memory_bytes - s->file_bytes);
	}
	return 0;
}

int tb132fu_ccu_firmware_load_sram(const struct tb132fu_ccu_firmware *fw,
				  void __iomem *pmem, void __iomem *dmem)
{
	unsigned int i, offset;

	if (!fw || !fw->image || !pmem || !dmem)
		return -EINVAL;
	for (i = 0; i < fw->plan.segment_count; i++) {
		const struct tb132fu_ccu_fw_segment *s = &fw->plan.segments[i];
		void __iomem *dst;

		if (s->target == TB132FU_CCU_FW_DDR)
			continue;
		dst = (s->target == TB132FU_CCU_FW_PMEM ? pmem : dmem) + s->target_offset;
		/* ARC SRAM requires aligned 32-bit MMIO accesses. RAM does not. */
		for (offset = 0; offset < s->file_bytes; offset += 4)
			writel(get_unaligned_le32(fw->image->data + s->file_offset + offset),
			       dst + offset);
		for (; offset < s->memory_bytes; offset += 4)
			writel(0, dst + offset);
	}
	wmb();
	return 0;
}
