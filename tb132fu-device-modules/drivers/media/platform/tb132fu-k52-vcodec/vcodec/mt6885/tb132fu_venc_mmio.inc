/* SPDX-License-Identifier: GPL-2.0-only */
/* Passive VCU mappings acquire PTEs only during the exact powered encoder
 * epoch. Closing publication and a complete MM/TLB/access barrier precede
 * the last physical supplier inverse. No remapped PFN keeps stale permission.
 */
#define ENC_MMIO_MAP_MAX 64
struct enc_mmio_map {
 struct kref refs;
 struct list_head link;
 struct work_struct release_work;
 struct mm_struct *mm;
 struct file *file;
 struct device *vcu;
 struct tb132fu_venc_native_session *session;
 unsigned int core, vmas;
};
static DEFINE_MUTEX(enc_maps_lock);
static LIST_HEAD(enc_maps);

static void enc_map_release_work(struct work_struct *work)
{
 struct enc_mmio_map *m = container_of(work, struct enc_mmio_map, release_work);
 tb132fu_venc_session_put(m->session);
 mmdrop(m->mm);
 fput(m->file);
 put_device(m->vcu);
 atomic_dec(&enc_maps_alive);
 kfree(m);
}
static void enc_map_release(struct kref *ref)
{
 struct enc_mmio_map *m = container_of(ref, struct enc_mmio_map, refs);
 schedule_work(&m->release_work);
}
static void enc_map_put(struct enc_mmio_map *m)
{ kref_put(&m->refs, enc_map_release); }
static void enc_map_open(struct vm_area_struct *vma)
{
 struct enc_mmio_map *m = vma->vm_private_data;
 kref_get(&m->refs);
 mutex_lock(&enc_maps_lock);
 m->vmas++;
 mutex_unlock(&enc_maps_lock);
}
static void enc_map_close(struct vm_area_struct *vma)
{
 struct enc_mmio_map *m = vma->vm_private_data;
 mutex_lock(&enc_maps_lock);
 if (!--m->vmas) list_del(&m->link);
 mutex_unlock(&enc_maps_lock);
 enc_map_put(m);
}
static int enc_map_split(struct vm_area_struct *vma, unsigned long address)
{ return -EINVAL; }
static int enc_map_mremap(struct vm_area_struct *vma) { return -EINVAL; }

static vm_fault_t enc_map_retry(struct vm_fault *vmf)
{
 if (!(vmf->flags & FAULT_FLAG_ALLOW_RETRY)) return VM_FAULT_SIGBUS;
 if (vmf->flags & FAULT_FLAG_RETRY_NOWAIT) return VM_FAULT_RETRY;
 release_fault_lock(vmf);
 usleep_range(100, 200);
 return VM_FAULT_RETRY;
}
static vm_fault_t enc_map_fault(struct vm_fault *vmf)
{
 struct enc_mmio_map *m = vmf->vma->vm_private_data;
 u64 pa = (u64)vmf->pgoff << PAGE_SHIFT;
 u64 base = m->core ? 0x17820000ULL : 0x17020000ULL;
 vm_fault_t result = VM_FAULT_SIGBUS;
 int ret;
 if (vmf->vma->vm_mm != m->mm || current->mm != m->mm ||
     pa < base || pa >= base + SZ_8K) return result;
 ret = tb132fu_vcu_session_current_bound_try(m->session);
 if (ret == -EAGAIN) return enc_map_retry(vmf);
 if (ret) return result;
 /* POWER_OFF seals under the same mutex, releases it, then takes the MM
  * write barrier. Never block on an owner while holding the fault MM lock.
  */
 if (!mutex_trylock(&enc_lock)) return enc_map_retry(vmf);
 if (enc.phase == ENC_ACTIVE && enc.vcu == m->vcu &&
     enc.daemon == task_tgid(current) && enc.users[m->core] && !(enc.closing_mask & BIT(m->core)) &&
     !enc_health(&enc))
  result = vmf_insert_pfn_prot(vmf->vma, vmf->address, pa >> PAGE_SHIFT,
                              vmf->vma->vm_page_prot);
 mutex_unlock(&enc_lock);
 return result;
}
static const struct vm_operations_struct enc_mmio_ops = {
 .open = enc_map_open, .close = enc_map_close, .fault = enc_map_fault,
 .may_split = enc_map_split, .mremap = enc_map_mremap,
};

int tb132fu_venc_native_mmio_mmap(struct file *file, struct vm_area_struct *vma,
 struct tb132fu_venc_native_session *session, struct device *vcu)
{
 struct enc_mmio_map *m;
 u64 pa = (u64)vma->vm_pgoff << PAGE_SHIFT;
 u64 length = vma->vm_end - vma->vm_start, base;
 unsigned int core;
 int ret;
 if (PAGE_SIZE != SZ_4K || !length || !file || !vcu || !current->mm ||
     !(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC) ||
     !uid_eq(current_uid(), KUIDT_INIT(1013))) return -EACCES;
 core = pa >= 0x17820000ULL;
 base = core ? 0x17820000ULL : 0x17020000ULL;
 if (pa < base || pa >= base + SZ_8K || length > base + SZ_64K - pa)
  return -ERANGE;
 ret = tb132fu_vcu_session_owner_control(session); if (ret) return ret;
 m = kzalloc(sizeof(*m), GFP_KERNEL); if (!m) return -ENOMEM;
 ret = tb132fu_venc_session_get(session); if (ret) { kfree(m); return ret; }
 m->session = session; m->file = get_file(file); m->vcu = get_device(vcu);
 m->mm = current->mm; mmgrab(m->mm); m->core = core; m->vmas = 1;
 kref_init(&m->refs); INIT_WORK(&m->release_work, enc_map_release_work);
 mutex_lock(&enc_maps_lock);
 if (atomic_read(&enc_maps_alive) >= ENC_MMIO_MAP_MAX) ret = -ENOSPC;
 else { atomic_inc(&enc_maps_alive); list_add_tail(&m->link, &enc_maps); ret = 0; }
 mutex_unlock(&enc_maps_lock);
 if (ret) {
  tb132fu_venc_session_put(session); mmdrop(m->mm); fput(m->file);
  put_device(m->vcu); kfree(m); return ret;
 }
 vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP | VM_DONTCOPY);
 vm_flags_clear(vma, VM_MAYEXEC);
 vma->vm_page_prot = pgprot_device(vma->vm_page_prot);
 vma->vm_private_data = m; vma->vm_ops = &enc_mmio_ops;
 return 0;
}

static bool enc_mmio_mmap_write_trylock(struct mm_struct *mm)
{
 bool got;
 __mmap_lock_trace_start_locking(mm, true);
 got = down_write_trylock(&mm->mmap_lock) != 0;
 if (got) mm_lock_seqcount_begin(mm);
 __mmap_lock_trace_acquire_returned(mm, true, got);
 return got;
}
static void enc_mmio_access_barrier(void *unused) { dsb(sy); }
static int enc_mmio_revoke(unsigned int core)
{
 struct enc_mmio_map *maps[ENC_MMIO_MAP_MAX], *m;
 unsigned int count = 0, i;
 u64 end = ktime_get_boottime_ns() + NSEC_PER_SEC;
 int ret = 0;
 /* No owner lock across an MM write lock or a final mapping/file put. */
 mutex_lock(&enc_maps_lock);
 list_for_each_entry(m, &enc_maps, link) if (m->core == core) {
  if (count == ARRAY_SIZE(maps)) { ret = -EOVERFLOW; break; }
  kref_get(&m->refs); maps[count++] = m;
 }
 mutex_unlock(&enc_maps_lock);
 if (ret) goto out;
 for (i = 0; i < count; i++) {
  m = maps[i];
  while (!enc_mmio_mmap_write_trylock(m->mm)) {
   if (ktime_get_boottime_ns() >= end) { ret = -ETIMEDOUT; goto out; }
   usleep_range(100, 200);
  }
  unmap_mapping_range(m->file->f_mapping,
   core ? 0x17820000ULL : 0x17020000ULL, SZ_8K, 1);
  on_each_cpu(enc_mmio_access_barrier, NULL, 1);
  mmap_write_unlock(m->mm);
 }
out:
 for (i = 0; i < count; i++) enc_map_put(maps[i]);
 return ret;
}
