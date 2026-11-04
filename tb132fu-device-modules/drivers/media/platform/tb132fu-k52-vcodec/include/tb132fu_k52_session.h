/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_K52_SESSION_H
#define TB132FU_K52_SESSION_H
#include <linux/types.h>
bool tb132fu_venc_ctx_get(const void *context);
bool tb132fu_venc_ctx_publish_get(const void *context);
void tb132fu_venc_ctx_put(const void *context);
struct file;
struct device;
struct pid;
struct cred;
struct tb132fu_venc_native_session;
struct files_struct;

/* Selected only by the bound kernel open handler, never an ioctl field. */
enum tb132fu_vcodec_session_kind {
	TB132FU_VCODEC_ENC_PRIVATE = 0,
	TB132FU_VCODEC_DEC,
	TB132FU_VCODEC_TRANSPORT,
};
struct tb132fu_venc_hw_lease;
struct tb132fu_venc_packet_request;
struct cmdq_pkt;

/* Referenced identity, observed in kernel at open. Neither comm nor a cookie
 * authenticates a role. The qualified native arm must verify this tuple. */
struct tb132fu_venc_session_identity {
	struct pid *tgid;
	u64 leader_start_boottime;
	struct file *executable;
	const struct cred *credentials;
	u64 generation;
};
enum tb132fu_venc_operation {
	TB132FU_VENC_REGISTER_MAP,
	TB132FU_VENC_POWER_IPI,
	TB132FU_VENC_GCE_SUBMIT,
	TB132FU_VENC_STREAM_ON,
	TB132FU_VENC_DMA_ALLOC,
};
struct tb132fu_venc_frame_request {
	struct device *codec_device;
	const void *context;
	/* Kernel owned callbacks, never supplied by userspace. */
	bool (*retain_context)(const void *context);
	void (*release_context)(const void *context);
	u64 context_generation;
	u32 context_id, core_id;
	enum tb132fu_venc_operation operation;
	u32 src_fourcc, dst_fourcc;
	u32 coded_width, coded_height, visible_width, visible_height;
	u32 operation_rate, bitrate;
	u32 framerate_numerator, framerate_denominator;
	u32 queued_job_count;
};
/* Builtin supplier owner supplies real admission/retirement. It must retain
 * its backing allocations until retire reports actual DMA/provider idle. */
struct tb132fu_venc_native_backend {
	int (*allow_control)(const struct tb132fu_venc_session_identity *identity);
	int (*begin_hw)(const struct tb132fu_venc_session_identity *identity,
		enum tb132fu_venc_operation operation, void **provider_lease);
	int (*retire_hw)(void *provider_lease, int real_status);
	void (*closing)(const struct tb132fu_venc_session_identity *identity);
	int (*begin_packet)(const struct tb132fu_venc_session_identity *caller,
		const struct tb132fu_venc_session_identity *encoder,
		const struct tb132fu_venc_packet_request *request, void **provider_lease);
	int (*retire_packet)(void *provider_lease, struct cmdq_pkt *packet,
		bool dispatched, int real_status);
	int (*begin_delegated_job)(const struct tb132fu_venc_session_identity *caller,
		const struct tb132fu_venc_session_identity *encoder,
		const struct tb132fu_venc_frame_request *request, void **provider_lease);

	/* Ordinary decoder/transport control grants no MMIO, clocks, DMA job
	 * or packet permission. Hardware callbacks are separate typed leases.
	 */
	int (*allow_decoder_control)(const struct tb132fu_venc_session_identity *identity);
	int (*allow_transport_control)(const struct tb132fu_venc_session_identity *identity);
	void (*closing_decoder)(const struct tb132fu_venc_session_identity *identity);
	void (*closing_transport)(const struct tb132fu_venc_session_identity *identity);
};
int tb132fu_venc_native_bind_backend(const struct tb132fu_venc_native_backend *backend);
int tb132fu_venc_session_open(struct file *file, struct tb132fu_venc_native_session **session);
int tb132fu_vdec_session_open(struct file *file, struct tb132fu_venc_native_session **session);
int tb132fu_vcu_session_open(struct file *file, struct tb132fu_venc_native_session **session);
int tb132fu_venc_session_owner_control(struct tb132fu_venc_native_session *session);
int tb132fu_vdec_session_owner_control(struct tb132fu_venc_native_session *session);
/* Additional unchanged camera scope for ENC traffic on TRANSPORT. */
int tb132fu_vcu_session_encoder_control(struct tb132fu_venc_native_session *session,
 bool owner);
int tb132fu_vcu_session_owner_control(struct tb132fu_venc_native_session *session);
struct tb132fu_vdec_owner_ids {
	struct pid *codec, *daemon;
	u64 session_generation, daemon_generation;
};
/* New activation only, not cleanup: authenticate both referenced original
 * owners and return owned PID refs. Caller holds both session refs and starts
 * with an empty result. This grants no hardware or files-table permission.
 */
int tb132fu_vdec_session_identities_get(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon,
	struct tb132fu_vdec_owner_ids *ids);
int tb132fu_vdec_retirement_identities_get(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon, const struct file *file,
	u64 decoder_generation, struct tb132fu_vdec_owner_ids *ids, bool *live_owner);
void tb132fu_vdec_retirement_file_clear(
	struct tb132fu_venc_native_session *decoder, const struct file *file);
void tb132fu_vdec_session_identities_put(struct tb132fu_vdec_owner_ids *ids);
/* Pin and later verify the original daemon table, never a replacement one.
 * Returned files owns a reference; limit is the daemon's bounded RLIMIT_NOFILE.
 */
int tb132fu_vcu_session_pin_files(struct tb132fu_venc_native_session *session,
	struct files_struct **files, unsigned int *limit);
int tb132fu_vcu_session_files_live(struct tb132fu_venc_native_session *session,
	struct files_struct *files);
u64 tb132fu_venc_session_generation(struct tb132fu_venc_native_session *session);
int tb132fu_venc_session_control(struct tb132fu_venc_native_session *session);
int tb132fu_venc_begin_hw(struct tb132fu_venc_native_session *session,
	enum tb132fu_venc_operation operation, struct tb132fu_venc_hw_lease **lease);
int tb132fu_venc_begin_delegated_frame(struct tb132fu_venc_native_session *caller,
	struct tb132fu_venc_native_session *encoder,
	const struct tb132fu_venc_frame_request *request,
	struct tb132fu_venc_hw_lease **lease);
int tb132fu_venc_session_get(struct tb132fu_venc_native_session *session);
void tb132fu_venc_session_put(struct tb132fu_venc_native_session *session);
int tb132fu_venc_retire_hw(struct tb132fu_venc_hw_lease *lease, int real_status);
void tb132fu_venc_session_close(struct tb132fu_venc_native_session *session);
/* Retained identity-only TRY checks for MMIO faults; not control/hardware grants. */
int tb132fu_vcu_session_current_bound_try(struct tb132fu_venc_native_session *);
int tb132fu_vdec_sessions_bound_try(struct tb132fu_venc_native_session *,
 struct tb132fu_venc_native_session *);
int tb132fu_vcu_session_owner_pid(struct tb132fu_venc_native_session *,
 struct pid **,u64 *);
int tb132fu_vcu_session_kill_original(struct tb132fu_venc_native_session *);
#endif
