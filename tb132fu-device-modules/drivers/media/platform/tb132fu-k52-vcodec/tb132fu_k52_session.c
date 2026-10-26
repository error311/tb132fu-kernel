// SPDX-License-Identifier: GPL-2.0
#include <linux/atomic.h>
#include <linux/cred.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fdtable.h>
#include <linux/sched/signal.h>
#include <linux/resource.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "tb132fu_k52_session.h"
#include "tb132fu_k52_gce.h"

struct tb132fu_venc_native_session {
	struct mutex lock;
	refcount_t references;
	struct tb132fu_venc_session_identity identity;
	bool closing;
	enum tb132fu_vcodec_session_kind kind;
	const struct file *owner_file; /* Borrowed only while its fops release runs. */
};
struct tb132fu_venc_hw_lease {
	struct tb132fu_venc_native_session *session;
	const struct tb132fu_venc_native_backend *backend;
	void *provider_lease;
	struct tb132fu_venc_native_session *encoder;
	const void *context;
	void (*release_context)(const void *context);
	bool quarantine;
	bool packet_owner;
};
static atomic64_t generation = ATOMIC64_INIT(0);
static DEFINE_MUTEX(backend_lock);
static const struct tb132fu_venc_native_backend *native_backend;

int tb132fu_venc_native_bind_backend(const struct tb132fu_venc_native_backend *backend)
{
	int ret = 0;
	if (!backend || !backend->allow_control || !backend->begin_hw ||
	    !backend->retire_hw || !backend->closing)
		return -EINVAL;
	/* Registration is builtin-only and immutable; no successful fallback. */
	mutex_lock(&backend_lock);
	if (native_backend)
		ret = -EBUSY;
	else
		smp_store_release(&native_backend, backend);
	mutex_unlock(&backend_lock);
	return ret;
}

void tb132fu_venc_session_put(struct tb132fu_venc_native_session *session)
{
	if (!refcount_dec_and_test(&session->references))
		return;
	allow_write_access(session->identity.executable);
	fput(session->identity.executable);
	put_cred(session->identity.credentials);
	put_pid(session->identity.tgid);
	kfree(session);
}

static int session_open(struct file *file, struct tb132fu_venc_native_session **out,
		enum tb132fu_vcodec_session_kind kind)
{
	struct tb132fu_venc_native_session *session;
	if (!file || !out)
		return -EINVAL;
	*out = NULL;
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return -ENOMEM;
	session->identity.executable = get_task_exe_file(current);
	if (!session->identity.executable) {
		kfree(session);
		return -EACCES;
	}
	if (deny_write_access(session->identity.executable)) {
		fput(session->identity.executable);
		kfree(session);
		return -ETXTBSY;
	}
	session->identity.tgid = get_pid(task_tgid(current));
	session->identity.leader_start_boottime = current->group_leader->start_boottime;
	session->identity.credentials = get_current_cred();
	session->owner_file = file;
	{
		s64 old, next;
		do {
			old = atomic64_read(&generation);
			if (old == S64_MAX) {
				session->identity.generation = 0;
				break;
			}
			next = old + 1;
			session->identity.generation = next;
		} while (atomic64_cmpxchg(&generation, old, next) != old);
	}
	if (!session->identity.generation) {
		allow_write_access(session->identity.executable);
	fput(session->identity.executable);
		put_cred(session->identity.credentials);
		put_pid(session->identity.tgid);
		kfree(session);
		return -EOVERFLOW;
	}
	mutex_init(&session->lock);
	refcount_set(&session->references, 1);
	session->kind = kind;
	*out = session;
	return 0;
}

int tb132fu_venc_session_open(struct file *file, struct tb132fu_venc_native_session **out)
{
	return session_open(file, out, TB132FU_VCODEC_ENC_PRIVATE);
}

int tb132fu_vdec_session_open(struct file *file, struct tb132fu_venc_native_session **out)
{
	return session_open(file, out, TB132FU_VCODEC_DEC);
}

int tb132fu_vcu_session_open(struct file *file, struct tb132fu_venc_native_session **out)
{
	return session_open(file, out, TB132FU_VCODEC_TRANSPORT);
}

static int session_allow_control(struct tb132fu_venc_native_session *session,
		const struct tb132fu_venc_native_backend *backend)
{
	if (!backend)
		return -EAGAIN;
	switch (session->kind) {
	case TB132FU_VCODEC_ENC_PRIVATE:
		return backend->allow_control(&session->identity);
	case TB132FU_VCODEC_DEC:
		return backend->allow_decoder_control ?
			backend->allow_decoder_control(&session->identity) : -EOPNOTSUPP;
	case TB132FU_VCODEC_TRANSPORT:
		return backend->allow_transport_control ?
			backend->allow_transport_control(&session->identity) : -EOPNOTSUPP;
	default:
		return -EACCES;
	}
}

static int session_current(struct tb132fu_venc_native_session *session)
{
	struct file *exe;
	bool match;
	if (READ_ONCE(session->closing))
		return -ESHUTDOWN;
	if (task_tgid(current) != session->identity.tgid ||
	    current->group_leader->start_boottime != session->identity.leader_start_boottime ||
	    current_cred() != session->identity.credentials)
		return -EACCES;
	exe = get_task_exe_file(current);
	if (!exe)
		return -EACCES;
	match = file_inode(exe) == file_inode(session->identity.executable) &&
		exe->f_path.mnt == session->identity.executable->f_path.mnt;
	fput(exe);
	return !match ? -EACCES : READ_ONCE(session->closing) ? -ESHUTDOWN : 0;
}

u64 tb132fu_venc_session_generation(struct tb132fu_venc_native_session *session)
{
	return session ? session->identity.generation : 0;
}

int tb132fu_venc_session_control(struct tb132fu_venc_native_session *session)
{
	const struct tb132fu_venc_native_backend *backend;
	int ret;
	if (!session)
		return -EACCES;
	mutex_lock(&session->lock);
	ret = session_current(session);
	backend = smp_load_acquire(&native_backend);
	if (!ret)
		ret = session_allow_control(session, backend);
	if (!ret)
		ret = session_current(session);
	mutex_unlock(&session->lock);
	return ret;
}

/* TRANSPORT is not the private camera grant. Every ENC command must
 * independently authenticate the unchanged encoder backend scope.
 * owner=true is for a kernel client using the pinned daemon, never a new role.
 */
static int session_owner_live(struct tb132fu_venc_native_session *session);
int tb132fu_vcu_session_encoder_control(struct tb132fu_venc_native_session *session,
 bool owner)
{
 const struct tb132fu_venc_native_backend *backend;
 int ret;
 if (!session || (session->kind != TB132FU_VCODEC_TRANSPORT &&
     session->kind != TB132FU_VCODEC_ENC_PRIVATE)) return -EACCES;
 mutex_lock(&session->lock);
 ret = owner ? session_owner_live(session) : session_current(session);
 backend = smp_load_acquire(&native_backend);
 if (!ret) ret = backend ? backend->allow_control(&session->identity) : -EAGAIN;
 if (!ret) ret = owner ? session_owner_live(session) : session_current(session);
 mutex_unlock(&session->lock);
 return ret;
}

int tb132fu_venc_begin_hw(struct tb132fu_venc_native_session *session,
	enum tb132fu_venc_operation operation, struct tb132fu_venc_hw_lease **out)
{
	const struct tb132fu_venc_native_backend *backend;
	struct tb132fu_venc_hw_lease *lease;
	int ret;
	if (!session || session->kind != TB132FU_VCODEC_ENC_PRIVATE ||
	    !out || operation < TB132FU_VENC_REGISTER_MAP ||
	    operation > TB132FU_VENC_DMA_ALLOC)
		return -EINVAL;
	*out = NULL;
	lease = kzalloc(sizeof(*lease), GFP_KERNEL);
	if (!lease)
		return -ENOMEM;
	mutex_lock(&session->lock);
	ret = session_current(session);
	backend = smp_load_acquire(&native_backend);
	if (!ret)
		ret = backend ? backend->begin_hw(&session->identity, operation,
			&lease->provider_lease) : -EAGAIN;
	if (!ret && !lease->provider_lease)
		ret = -EPROTO;
	if (!ret || lease->provider_lease) {
		/* Post-acquisition failure retains opaque ownership and identity.
		 * Caller receives this quarantined wrapper even with errno. */
		lease->quarantine = ret != 0;
		refcount_inc(&session->references);
		lease->session = session;
		lease->backend = backend;
		*out = lease;
	}
	mutex_unlock(&session->lock);
	if (ret && !lease->provider_lease)
		kfree(lease);
	return ret;
}

int tb132fu_venc_session_get(struct tb132fu_venc_native_session *session)
{
 int ret = 0;
 if (!session) return -EACCES;
 mutex_lock(&session->lock);
 if (session->closing || !refcount_inc_not_zero(&session->references))
  ret = -ESHUTDOWN;
 mutex_unlock(&session->lock);
 return ret;
}
/* Verify the referenced encoder owner without pretending it is the caller. */
static int session_owner_live(struct tb132fu_venc_native_session *session)
{
 struct task_struct *task;
 const struct cred *cred;
 struct file *exe;
 bool match;
 if (READ_ONCE(session->closing)) return -ESHUTDOWN;
 task = get_pid_task(session->identity.tgid, PIDTYPE_TGID);
 if (!task) return -ESRCH;
 cred = get_task_cred(task);
 exe = get_task_exe_file(task);
 match = pid_alive(task) && task->start_boottime == session->identity.leader_start_boottime &&
  cred == session->identity.credentials && exe &&
  file_inode(exe) == file_inode(session->identity.executable) &&
  exe->f_path.mnt == session->identity.executable->f_path.mnt;
 if (exe) fput(exe);
 put_cred(cred);
 put_task_struct(task);
 return !match ? -EACCES : READ_ONCE(session->closing) ? -ESHUTDOWN : 0;
}
/* Caller retains each session reference. Identity is immutable after open;
 * closing is the sole mutable snapshot field. No control mutex or backend
 * callback belongs in the MMIO fault's passive identity check.
 * They grant no hardware access. The real manager/guardian must still admit
 * the exact existing job, and the current publication must remain current. */
int tb132fu_vcu_session_current_bound_try(struct tb132fu_venc_native_session *s)
{
 if(!s || s->kind!=TB132FU_VCODEC_TRANSPORT ||
    !uid_eq(s->identity.credentials->uid,KUIDT_INIT(1013))) return -EACCES;
 return session_current(s);
}
int tb132fu_vdec_sessions_bound_try(struct tb132fu_venc_native_session *d,
 struct tb132fu_venc_native_session *v)
{
 int ret;
 if(!d || !v || d==v || d->kind!=TB132FU_VCODEC_DEC ||
    v->kind!=TB132FU_VCODEC_TRANSPORT ||
    !d->identity.generation || !v->identity.generation ||
    !uid_eq(v->identity.credentials->uid,KUIDT_INIT(1013))) return -EACCES;
 ret=session_owner_live(d);
 if(!ret) ret=session_owner_live(v);
 return ret;
}
static int session_owner_control(struct tb132fu_venc_native_session *session,
		enum tb132fu_vcodec_session_kind kind)
{
	const struct tb132fu_venc_native_backend *backend;
	int ret;

	if (!session || session->kind != kind)
		return -EACCES;
	mutex_lock(&session->lock);
	ret = session_owner_live(session);
	backend = smp_load_acquire(&native_backend);
	if (!ret)
		ret = session_allow_control(session, backend);
	if (!ret)
		ret = session_owner_live(session);
	mutex_unlock(&session->lock);
	return ret;
}

int tb132fu_venc_session_owner_control(struct tb132fu_venc_native_session *session)
{
 return session_owner_control(session, TB132FU_VCODEC_ENC_PRIVATE);
}

int tb132fu_vdec_session_owner_control(struct tb132fu_venc_native_session *session)
{
	return session_owner_control(session, TB132FU_VCODEC_DEC);
}

int tb132fu_vcu_session_owner_control(struct tb132fu_venc_native_session *session)
{
	return session_owner_control(session, TB132FU_VCODEC_TRANSPORT);
}

int tb132fu_vdec_session_identities_get(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon,
	struct tb132fu_vdec_owner_ids *ids)
{
	int ret;

	if (!decoder || !daemon || decoder == daemon || !ids || ids->codec ||
	    ids->daemon || ids->session_generation || ids->daemon_generation)
		return -EINVAL;
	ret = tb132fu_vdec_session_owner_control(decoder);
	if (!ret)
		ret = tb132fu_vcu_session_owner_control(daemon);
	if (ret)
		return ret;
	/* Typed ordering is always DEC -> TRANSPORT. Authentication above may
	 * sleep; both live identities are rechecked before publishing snapshots.
	 */
	mutex_lock(&decoder->lock);
	mutex_lock_nested(&daemon->lock, SINGLE_DEPTH_NESTING);
	if (decoder->kind != TB132FU_VCODEC_DEC ||
	    daemon->kind != TB132FU_VCODEC_TRANSPORT ||
	    !uid_eq(daemon->identity.credentials->uid, KUIDT_INIT(1013))) {
		ret = -EACCES;
		goto out;
	}
	ret = session_owner_live(decoder);
	if (!ret)
		ret = session_owner_live(daemon);
	if (!ret) {
		ids->codec = get_pid(decoder->identity.tgid);
		ids->daemon = get_pid(daemon->identity.tgid);
		ids->session_generation = decoder->identity.generation;
		ids->daemon_generation = daemon->identity.generation;
	}
out:
	mutex_unlock(&daemon->lock);
	mutex_unlock(&decoder->lock);
	return ret;
}

/* Last-file close may outlive its opener, but the current dead-owner inverse
 * is not qualified. Only a still-live exact owner may fall back to ordinary
 * DEINIT. Exit retains the context; it grants no replacement authority. */
int tb132fu_vdec_retirement_identities_get(
	struct tb132fu_venc_native_session *decoder,
	struct tb132fu_venc_native_session *daemon, const struct file *file,
	u64 decoder_generation, struct tb132fu_vdec_owner_ids *ids, bool *live_owner)
{
	struct task_struct *task;
	const struct cred *cred = NULL;
	struct file *exe = NULL;
	bool exiting = false, exact = false;
	int ret;

	if (!decoder || !daemon || decoder == daemon || !file || !ids || !live_owner ||
	    ids->codec ||
	    ids->daemon || ids->session_generation || ids->daemon_generation)
		return -EINVAL;
	*live_owner = false;
	mutex_lock(&decoder->lock);
	if (decoder->closing || decoder->kind != TB132FU_VCODEC_DEC ||
	    decoder->owner_file != file ||
	    decoder->identity.generation != decoder_generation) {
		ret = -EACCES;
		goto decoder_out;
	}
	task = get_pid_task(decoder->identity.tgid, PIDTYPE_TGID);
	/* An exiting opener is not a live authorization source. In particular,
	 * do not enter daemon authentication from its last-fput path: a failed
	 * codec may still have another callback holding that session. Retain the
	 * decoder's backing rather than starting a new DEINIT transaction here.
	 */
	if (!task) {
		ret = -ESHUTDOWN;
		goto decoder_out;
	}
	if ((READ_ONCE(task->flags) & PF_EXITING) || READ_ONCE(task->exit_state)) {
		put_task_struct(task);
		ret = -ESHUTDOWN;
		goto decoder_out;
	} else {
		cred = get_task_cred(task);
		exe = get_task_exe_file(task);
		exiting = (READ_ONCE(task->flags) & PF_EXITING) || READ_ONCE(task->exit_state);
		exact = task->start_boottime == decoder->identity.leader_start_boottime &&
			cred == decoder->identity.credentials;
		if (exact && exe)
			exact = file_inode(exe) == file_inode(decoder->identity.executable) &&
				exe->f_path.mnt == decoder->identity.executable->f_path.mnt;
		if (exe) fput(exe);
		put_cred(cred);
		put_task_struct(task);
		if (exact && !exiting) {
			*live_owner = true;
			ret = -EAGAIN; /* Explicit live-owner fallback to normal admission. */
			goto decoder_out;
		}
	}
	/* Also cover exit racing the initial check. No dead-owner DEINIT grant
	 * is published until that complete inverse has a proven implementation.
	 */
	ret = exiting ? -ESHUTDOWN : -EACCES;
decoder_out:
	mutex_unlock(&decoder->lock);
	return ret;
}

void tb132fu_vdec_retirement_file_clear(
	struct tb132fu_venc_native_session *decoder, const struct file *file)
{
	if (!decoder || !file)
		return;
	mutex_lock(&decoder->lock);
	if (decoder->owner_file == file)
		decoder->owner_file = NULL;
	mutex_unlock(&decoder->lock);
}

void tb132fu_vdec_session_identities_put(struct tb132fu_vdec_owner_ids *ids)
{
	if (!ids)
		return;
	put_pid(ids->codec);
	put_pid(ids->daemon);
	memset(ids, 0, sizeof(*ids));
}

int tb132fu_vcu_session_owner_pid(struct tb132fu_venc_native_session *s,
 struct pid **pid,u64 *start)
{
 int ret;
 if(!s || !pid || *pid || !start || s->kind!=TB132FU_VCODEC_TRANSPORT ||
    !uid_eq(s->identity.credentials->uid,KUIDT_INIT(1013)))return -EINVAL;
 mutex_lock(&s->lock);ret=session_owner_live(s);
 if(!ret){*pid=get_pid(s->identity.tgid);*start=s->identity.leader_start_boottime;}
 mutex_unlock(&s->lock);return ret;
}

int tb132fu_vcu_session_kill_original(struct tb132fu_venc_native_session *s)
{
 struct task_struct *task;int ret;
 if(!s || s->kind!=TB132FU_VCODEC_TRANSPORT)return -EINVAL;
 mutex_lock(&s->lock);ret=session_owner_live(s);
 if(!ret) {
  task=get_pid_task(s->identity.tgid,PIDTYPE_TGID);
  if(!task)ret=-ESRCH;
  else {ret=send_sig(SIGKILL,task,1);put_task_struct(task);}
 }
 mutex_unlock(&s->lock);return ret;
}

int tb132fu_vcu_session_pin_files(struct tb132fu_venc_native_session *session,
		struct files_struct **out, unsigned int *limit)
{
	struct task_struct *task;
	struct files_struct *files = NULL;
	unsigned long flags, nofile;
	int ret;

	if (!out || !limit)
		return -EINVAL;
	*out = NULL;
	*limit = 0;
	if (!session || session->kind != TB132FU_VCODEC_TRANSPORT ||
	    !uid_eq(session->identity.credentials->uid, KUIDT_INIT(1013)))
		return -EACCES;
	mutex_lock(&session->lock);
	ret = session_owner_live(session);
	if (ret)
		goto unlock;
	ret = session_allow_control(session, smp_load_acquire(&native_backend));
	if (ret)
		goto unlock;
	task = get_pid_task(session->identity.tgid, PIDTYPE_TGID);
	if (!task) {
		ret = -ESRCH;
		goto unlock;
	}
	if (!lock_task_sighand(task, &flags)) {
		ret = -ESRCH;
		goto put_task;
	}
	nofile = task_rlimit(task, RLIMIT_NOFILE);
	unlock_task_sighand(task, &flags);
	task_lock(task);
	files = task->files;
	if (files)
		atomic_inc(&files->count);
	task_unlock(task);
	if (!files) {
		ret = -ESRCH;
		goto put_task;
	}
	ret = session_owner_live(session);
	if (!ret) {
		task_lock(task);
		if (task->files != files)
			ret = -ESTALE;
		task_unlock(task);
	}
	if (!ret)
		ret = session_owner_live(session);
	if (!ret) {
		*out = files;
		*limit = min_t(unsigned long, nofile, UINT_MAX);
		files = NULL;
	}
put_task:
	put_task_struct(task);
unlock:
	mutex_unlock(&session->lock);
	if (files)
		put_files_struct(files);
	return ret;
}

int tb132fu_vcu_session_files_live(struct tb132fu_venc_native_session *session,
		struct files_struct *files)
{
	struct task_struct *task;
	int ret;

	if (!files || !session || session->kind != TB132FU_VCODEC_TRANSPORT ||
	    !uid_eq(session->identity.credentials->uid, KUIDT_INIT(1013)))
		return -EACCES;
	mutex_lock(&session->lock);
	ret = session_owner_live(session);
	if (!ret)
		ret = session_allow_control(session, smp_load_acquire(&native_backend));
	if (!ret)
		ret = session_owner_live(session);
	if (ret)
		goto out;
	task = get_pid_task(session->identity.tgid, PIDTYPE_TGID);
	if (!task) {
		ret = -ESRCH;
		goto out;
	}
	task_lock(task);
	if (task->files != files)
		ret = -ESTALE;
	task_unlock(task);
	put_task_struct(task);
	if (!ret)
		ret = session_owner_live(session);
out:
	mutex_unlock(&session->lock);
	return ret;
}

static int begin_delegated(struct tb132fu_venc_native_session *caller,
 struct tb132fu_venc_native_session *encoder,
 const struct tb132fu_venc_frame_request *request,
 const struct tb132fu_venc_packet_request *packet, struct tb132fu_venc_hw_lease **out)
{
 struct tb132fu_venc_native_session *first, *second;
 struct tb132fu_venc_hw_lease *lease;
 const struct tb132fu_venc_native_backend *backend;
 int ret;
 if (!caller || !encoder || encoder->kind != TB132FU_VCODEC_ENC_PRIVATE ||
  caller == encoder || !request || !out ||
  request->context_generation != encoder->identity.generation ||
  !request->codec_device || !request->context || !request->retain_context ||
  !request->release_context || request->core_id >= 2 ||
  !request->src_fourcc || !request->dst_fourcc || !request->coded_width ||
  !request->coded_height || !request->visible_width || !request->visible_height ||
  request->visible_width > request->coded_width || request->visible_height > request->coded_height ||
  request->coded_width > U32_MAX / request->coded_height ||
  !request->framerate_numerator || !request->framerate_denominator || !request->bitrate ||
  (request->operation != TB132FU_VENC_POWER_IPI &&
   !(packet && request->operation == TB132FU_VENC_GCE_SUBMIT))) return -EINVAL;
 *out = NULL;
 lease = kzalloc(sizeof(*lease), GFP_KERNEL);
 if (!lease) return -ENOMEM;
 /* Stable globally unique generation orders both session locks. */
 first = caller->identity.generation < encoder->identity.generation ? caller : encoder;
 second = first == caller ? encoder : caller;
 mutex_lock(&first->lock);
 mutex_lock_nested(&second->lock, SINGLE_DEPTH_NESTING);
 ret = session_current(caller);
 if (!ret) ret = session_owner_live(encoder);
 backend = smp_load_acquire(&native_backend);
 if (!ret && (!backend || (packet ?
  (!backend->begin_packet || !backend->retire_packet) : !backend->begin_delegated_job))) ret = -EAGAIN;
 if (!ret && !request->retain_context(request->context)) ret = -ESHUTDOWN;
 if (!ret) {
  lease->context = request->context;
  lease->release_context = request->release_context;
  ret = packet ? backend->begin_packet(&caller->identity, &encoder->identity,
                   packet, &lease->provider_lease) :
   backend->begin_delegated_job(&caller->identity, &encoder->identity,
                              request, &lease->provider_lease);
  if (!ret && !lease->provider_lease) ret = -EPROTO;
 }
 if (!ret || lease->provider_lease) {
  /* A failing backend that already acquired ownership cannot drop backing. */
  lease->quarantine = ret != 0;
  lease->packet_owner = packet != NULL;
  refcount_inc(&caller->references);
  refcount_inc(&encoder->references);
  lease->session = caller;
  lease->encoder = encoder;
  lease->backend = backend;
  *out = lease;
 }
 mutex_unlock(&second->lock);
 mutex_unlock(&first->lock);
 if (ret && !lease->provider_lease) {
  if (lease->release_context) lease->release_context(lease->context);
  kfree(lease);
 }
 return ret;
}

int tb132fu_venc_begin_delegated_frame(struct tb132fu_venc_native_session *caller,
 struct tb132fu_venc_native_session *encoder,
 const struct tb132fu_venc_frame_request *request, struct tb132fu_venc_hw_lease **out)
{
 return begin_delegated(caller, encoder, request, NULL, out);
}
int tb132fu_venc_begin_packet(struct tb132fu_venc_native_session *caller,
 struct tb132fu_venc_native_session *encoder,
 const struct tb132fu_venc_packet_request *request, struct tb132fu_venc_hw_lease **out)
{
 if (!request || !request->commands || !request->transaction || !request->client ||
     !request->source || !request->destination || !request->range_count || !request->ranges)
  return -EINVAL;
 return begin_delegated(caller, encoder, &request->frame, request, out);
}
int tb132fu_venc_retire_packet(struct tb132fu_venc_hw_lease *lease,
 struct cmdq_pkt *packet, bool dispatched, int real_status)
{
 int ret;
 if (!lease || !lease->packet_owner || lease->quarantine || !lease->backend->retire_packet) return -ESTALE;
 ret = lease->backend->retire_packet(lease->provider_lease, packet, dispatched, real_status);
 if (ret) { lease->quarantine = true; return ret; }
 if (lease->release_context) lease->release_context(lease->context);
 if (lease->encoder) tb132fu_venc_session_put(lease->encoder);
 tb132fu_venc_session_put(lease->session);
 kfree(lease);
 return 0;
}

int tb132fu_venc_retire_hw(struct tb132fu_venc_hw_lease *lease, int real_status)
{
	int ret;
	if (!lease || lease->packet_owner || lease->quarantine)
		return -ESTALE;
	ret = lease->backend->retire_hw(lease->provider_lease, real_status);
	if (ret) {
		/* No release on unknown DMA/provider/callback retirement. */
		lease->quarantine = true;
		return ret;
	}
	if (lease->release_context) lease->release_context(lease->context);
	if (lease->encoder) tb132fu_venc_session_put(lease->encoder);
	tb132fu_venc_session_put(lease->session);
	kfree(lease);
	return 0;
}

void tb132fu_venc_session_close(struct tb132fu_venc_native_session *session)
{
	const struct tb132fu_venc_native_backend *backend;
	void (*closing)(const struct tb132fu_venc_session_identity *identity) = NULL;

	if (!session)
		return;
	mutex_lock(&session->lock);
	WRITE_ONCE(session->closing, true);
	backend = smp_load_acquire(&native_backend);
	if (backend) {
		switch (session->kind) {
		case TB132FU_VCODEC_ENC_PRIVATE:
			/* Retain the existing private encoder closing contract. */
			backend->closing(&session->identity);
			break;
		case TB132FU_VCODEC_DEC:
			closing = backend->closing_decoder;
			break;
		case TB132FU_VCODEC_TRANSPORT:
			closing = backend->closing_transport;
			break;
		}
	}
	mutex_unlock(&session->lock);
	/* New owners may retire buffers and take their own table locks.
	 * Never invoke them while holding the session admission lock.
	 */
	if (closing)
		closing(&session->identity);
	/* Admitted leases retain their own session reference. */
	tb132fu_venc_session_put(session);
}
