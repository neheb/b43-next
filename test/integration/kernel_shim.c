// SPDX-License-Identifier: GPL-2.0
/*
 * The kernel shims: what b43's objects need to link in userspace.
 *
 * USER code, like trace_out.c: it is not driver code, and it needs malloc and
 * printf. The signatures do not match the kernel's and need not: C links by
 * name, and b43 calls these symbols but does not use their value in any way
 * that matters to the op trace.
 *
 * What is NOT a no-op, written here because otherwise the suite runs and
 * lies:
 *
 *   - the locks serialize nothing: the suite is single-threaded, and if it
 *     ever were not the trace would no longer be ordered and the positional
 *     comparison would make no sense.
 *   - the delays do not wait. Fine for the trace, which is a sequence of ops
 *     and not a timing profile, but it means a poll on a bit the hardware
 *     raises after N microseconds spins idle here: the oracle has to answer,
 *     not time.
 *   - request_firmware SUCCEEDS, with a minimal valid blob: if it fails,
 *     b43_chip_init returns an error and b43_phy_init is never called. The
 *     real ucode is not needed, and dev->fw.rev is not injected either: b43
 *     reads it from shared memory, so the oracle serves it. With B43_FW_DIR
 *     the files are read from there. See the firmware comment further down.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "chip_link.h"

/* The kernel's dynamic debug: silent. */
void __dynamic_pr_debug(void *descriptor, const char *fmt, ...) { }
void __dynamic_dev_dbg(void *descriptor, const void *dev, const char *fmt, ...) { }

/* --- diagnostics ------------------------------------------------------ */

/*
 * NOT silent: b43err and b43info go through here, and they are how b43 says
 * which gate rejected it. With an empty _printk the probe returns -95 and
 * the only way to know why is the debugger. It goes to stderr, so the trace
 * on stdout stays comparable.
 *
 * b43err and friends use %pV, the kernel's recursive format: the argument is
 * a struct va_format with the real fmt and its arguments inside. A plain
 * vfprintf would print the pointer and lose the message.
 */
struct shim_va_format {
	const char *fmt;
	va_list *va;
};

int _printk(const char *fmt, ...)
{
	const char *pv = strstr(fmt, "%pV");
	va_list ap;

	va_start(ap, fmt);
	if (pv) {
			/* the part before %pV, then the nested message */
		char head[256];
		size_t n = (size_t)(pv - fmt);
		struct shim_va_format *v;

		if (n >= sizeof(head))
			n = sizeof(head) - 1;
		memcpy(head, fmt, n);
		head[n] = 0;
		vfprintf(stderr, head, ap);
		v = va_arg(ap, struct shim_va_format *);
		if (v && v->fmt)
			vfprintf(stderr, v->fmt, *v->va);
	} else {
		vfprintf(stderr, fmt, ap);
	}
	va_end(ap);
	return 0;
}

void __warn_printk(const char *fmt, ...)
{
}

/*
 * dev_err/dev_warn/dev_info, which bcma uses for its messages: same channel
 * as _printk. The device is not printed, the suite has only one.
 */
static void shim_dev_printk(const char *level, const char *fmt, va_list ap)
{
	fprintf(stderr, "%s: ", level);
	vfprintf(stderr, fmt, ap);
}

void _dev_err(const void *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	shim_dev_printk("err", fmt, ap);
	va_end(ap);
}

void _dev_warn(const void *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	shim_dev_printk("warn", fmt, ap);
	va_end(ap);
}

void _dev_info(const void *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	shim_dev_printk("info", fmt, ap);
	va_end(ap);
}

void __fortify_panic(unsigned char reason, unsigned long avail, unsigned long size)
{
	fprintf(stderr, "b43-integration: fortify_panic, reason %u\n", reason);
	abort();
}

/*
 * The PHY rate of a data frame's TX descriptor. No timeline sends one, so
 * a run that gets here has outgrown the shim and needs the real function.
 */
unsigned int cfg80211_calculate_bitrate(void *rate)
{
	fprintf(stderr, "b43-integration: cfg80211_calculate_bitrate not shimmed\n");
	abort();
}

/*
 * The RX buffers' page pool: page_pool_create() fails (dma_stub.c), so dma.c
 * never gets here. A run that gets here has a pool, and the shim cannot
 * serve it.
 */
static void shim_no_page_pool(const char *fn)
{
	fprintf(stderr, "b43-integration: %s without a page pool\n", fn);
	abort();
}

void *page_pool_alloc_pages(void *pool, unsigned int gfp)
{
	shim_no_page_pool(__func__);
	return NULL;
}

void *page_pool_alloc_frag(void *pool, unsigned int *offset,
			   unsigned int size, unsigned int gfp)
{
	shim_no_page_pool(__func__);
	return NULL;
}

void page_pool_put_unrefed_page(void *pool, void *page, unsigned int dma_sync,
				int allow_direct)
{
	shim_no_page_pool(__func__);
}

void *build_skb(void *data, unsigned int frag_size)
{
	shim_no_page_pool(__func__);
	return NULL;
}

/*
 * b43_rx_amsdu() grows it to attach the pieces of a received A-MSDU. The RX
 * buffers here carry the poison, frame_len 0, and dma.c drops them first.
 */
int pskb_expand_head(void *skb, int nhead, int ntail, unsigned int gfp)
{
	fprintf(stderr, "b43-integration: pskb_expand_head not shimmed\n");
	abort();
}

/*
 * skb_linearize() calls it in b43's TX path, on a frame with a frag_list.
 * The TX queues here are empty: no frame gets here.
 */
void *__pskb_pull_tail(void *skb, int delta)
{
	fprintf(stderr, "b43-integration: __pskb_pull_tail not shimmed\n");
	abort();
}

int net_ratelimit(void)
{
	return 1;
}

int ___ratelimit(void *rs, const char *func)
{
	return 1;
}

void *memchr_inv(const void *start, int c, size_t bytes)
{
	const unsigned char *p = start;

	for (; bytes; p++, bytes--)
		if (*p != (unsigned char)c)
			return (void *)p;
	return NULL;
}

/* --- locks: the suite is single-threaded ------------------------------ */

void _raw_spin_lock(void *l) { }
void _raw_spin_unlock(void *l) { }
void _raw_spin_lock_irq(void *l) { }
void _raw_spin_unlock_irq(void *l) { }
unsigned long _raw_spin_lock_irqsave(void *l) { return 0; }
void _raw_spin_unlock_irqrestore(void *l, unsigned long f) { }
void __mutex_init(void *l, const char *n, void *k) { }
void mutex_lock(void *l) { }
void mutex_unlock(void *l) { }
int mutex_is_locked(void *l) { return 0; }

/* --- time: nothing waits, see the comment at the top ------------------ */

unsigned long jiffies;
/*
 * With the virtual chip the delays pass its time. Only the sleeping ones
 * deliver its interrupt: udelay() may run with interrupts off.
 * __const_udelay() gets microseconds * 0x10c7, as udelay() calls it on x86.
 */
static void shim_sleep(unsigned long us);

void __const_udelay(unsigned long x)
{
	if (b43_chip_active())
		b43_chip_time(x / 0x10c7);
}

void __udelay(unsigned long x)
{
	if (b43_chip_active())
		b43_chip_time(x);
}

void msleep(unsigned int m) { shim_sleep(m * 1000UL); }
void usleep_range_state(unsigned long a, unsigned long b, unsigned int s) { shim_sleep(a); }
unsigned long round_jiffies(unsigned long j) { return j; }
unsigned long round_jiffies_relative(unsigned long j) { return j; }
void timer_init_key(void *t, void *f, unsigned int fl, const char *n, void *k) { }
void delayed_work_timer_fn(void *t) { }
void __SCT__might_resched(void) { }
void __init_swait_queue_head(void *q, const char *n, void *k) { }

/* --- deferred work: run at once or ignored ---------------------------- */

void *system_wq;
void *system_percpu_wq;
/* queue_work_on() is in subsystem_stub.c: it needs struct work_struct, and
 * this file is user code without kernel headers. */
int cancel_work_sync(void *w) { return 0; }
/* The delayed work registry is in subsystem_stub.c, with the kernel types. */
int b43_test_dwork_cancel(void *w);
int cancel_delayed_work_sync(void *w) { return b43_test_dwork_cancel(w); }
void complete(void *c) { }
void wait_for_completion(void *c) { }

/* --- memory ----------------------------------------------------------- */

/* Two-dimensional in the kernel: [NR_KMALLOC_TYPES][KMALLOC_SHIFT_HIGH+1].
 * Undersizing it makes the index go outside the object. */
void *kmalloc_caches[8][64];
unsigned long random_kmalloc_seed;

void *__kmalloc_cache_noprof(void *s, unsigned int flags, unsigned long size)
{
	return calloc(1, size ? size : 1);
}

/* Large allocations do not go through the caches: kmalloc() dispatches here. */
void *__kmalloc_noprof(unsigned long size, unsigned int flags)
{
	return calloc(1, size ? size : 1);
}

void *__kmalloc_large_noprof(unsigned long size, unsigned int flags)
{
	return calloc(1, size ? size : 1);
}

/* No unbind in the harness: devm memory lives until the process exits. */
void *devm_kmalloc(void *dev, unsigned long size, unsigned int flags)
{
	return calloc(1, size ? size : 1);
}

void kfree(const void *p)
{
	free((void *)p);
}

/*
 * The last group, which appears only once our phy_ac.c is compiled:
 * `int_sqrt` is used by the RX IQ solve, and is NOT a no-op -- returning zero
 * would silently falsify the coefficients. The others are trimmings.
 */
unsigned long int_sqrt(unsigned long x)
{
	unsigned long b, m, y = 0;

	if (x <= 1)
		return x;
	m = 1UL << ((8 * sizeof(y) - 2) & ~1UL);
	while (m != 0) {
		b = y + m;
		y >>= 1;
		if (x >= b) {
			x -= b;
			y += m;
		}
		m >>= 2;
	}
	return y;
}

/*
 * Called by an inline asm of the headers (arch/x86/include/asm/arch_hweight.h)
 * that declares only %rdi as input and %rax as output: the caller assumes
 * every other register survives, because the kernel's version
 * (arch/x86/lib/hweight.S) preserves them. A C function here cannot honour
 * that contract, and with -O2 the pointer the caller kept in %rdx or %rcx is
 * overwritten: the corruption surfaces thousands of ops later, as free() on
 * an invalid pointer or a SEGV on dev->phy.ac. Same sequence as the
 * original, same constraint on the registers.
 */
asm(
"	.text\n"
"	.globl __sw_hweight32\n"
"	.type __sw_hweight32, @function\n"
"__sw_hweight32:\n"
"	pushq	%rdi\n"
"	pushq	%rdx\n"
"	movl	%edi, %edx\n"
"	shrl	%edx\n"
"	andl	$0x55555555, %edx\n"
"	subl	%edx, %edi\n"
"	movl	%edi, %edx\n"
"	andl	$0x33333333, %edx\n"
"	shrl	$2, %edi\n"
"	andl	$0x33333333, %edi\n"
"	addl	%edx, %edi\n"
"	movl	%edi, %edx\n"
"	shrl	$4, %edx\n"
"	addl	%edx, %edi\n"
"	andl	$0x0f0f0f0f, %edi\n"
"	imull	$0x01010101, %edi, %edi\n"
"	shrl	$24, %edi\n"
"	movl	%edi, %eax\n"
"	popq	%rdx\n"
"	popq	%rdi\n"
"	ret\n"
"	.size __sw_hweight32, .-__sw_hweight32\n"
);

/*
 * Called by the inline wrapper find_next_bit() of include/linux/find.h every
 * time size is not a compile-time constant -- the case of
 * dev->phy.ac->num_cores in the port's for_each_set_bit(). Not a no-op: an
 * invented value would move the operations to the wrong core, the same way
 * of being wrong as a stub returning zero. Same semantics as the kernel's
 * version (lib/find_bit.c), one bit at a time instead of one word at a time:
 * here correctness matters, not speed.
 */
unsigned long _find_next_bit(const unsigned long *addr1, unsigned long nbits,
			      unsigned long start)
{
	unsigned long i;

	for (i = start; i < nbits; i++)
		if (addr1[i / (8 * sizeof(unsigned long))] &
		    (1UL << (i % (8 * sizeof(unsigned long)))))
			return i;
	return nbits;
}

void __local_bh_enable_ip(unsigned long ip, unsigned int cnt) { }
char pcpu_hot[256];
int __preempt_count;

/* Referenced by the networking headers' inline code; b43 never calls them. */
static void shim_unexpected(const char *what)
{
	fprintf(stderr, "b43-integration: unexpected call to %s\n", what);
	abort();
}

void *page_pool_alloc_netmems(void *pool, unsigned int gfp)
{
	shim_unexpected("page_pool_alloc_netmems");
	return 0;
}

void *page_pool_alloc_frag_netmem(void *pool, unsigned int *offset,
				  unsigned int size, unsigned int gfp)
{
	shim_unexpected("page_pool_alloc_frag_netmem");
	return 0;
}

void page_pool_put_unrefed_netmem(void *pool, unsigned long netmem,
				  int dma_sync_size, int allow_direct)
{
	shim_unexpected("page_pool_put_unrefed_netmem");
}

unsigned long strnlen(const char *s, unsigned long n)
{
	unsigned long i = 0;

	while (i < n && s[i])
		i++;
	return i;
}

/* The kernel's contract: -E2BIG (-7) if it truncates, the length otherwise. */
long sized_strscpy(char *dst, const char *src, unsigned long n)
{
	unsigned long len = strnlen(src, n);

	if (!n)
		return -7;
	if (len == n) {
		len = n - 1;
		memcpy(dst, src, len);
		dst[len] = 0;
		return -7;
	}
	memcpy(dst, src, len + 1);
	return (long)len;
}

/* --- firmware: SUCCEEDS, with a minimal valid blob -----------------------
 *
 * It must succeed: if `request_firmware` fails, `b43_upload_microcode`
 * leaves, `b43_chip_init` returns an error and `b43_wireless_core_init`
 * never reaches `b43_phy_init` -- skipping exactly what this suite has to
 * measure.
 *
 * No real ucode is needed. A blob is needed that passes
 * `b43_do_request_fw`'s validation: at least `sizeof(struct b43_fw_header)`
 * bytes, `type` among UCODE/PCM/IV, `ver == 1`, and for UCODE and PCM
 * `be32(size)` equal to the bytes after the header.
 *
 * And `dev->fw.rev` need NOT be injected: `b43_upload_microcode` reads it
 * from shared memory -- `B43_SHM_SH_UCODEREV` at 0x0000, `UCODEPATCH` at
 * 0x0002 -- so the ORACLE serves it. In the d6220's reference segment those
 * two cells are 0x03a0 and 0x2715, which put together give the revinfo's
 * `ucoderev 0x3a02715`. The hard gate `if (fwrev <= 0x128) goto error`
 * passes with 0x3a0 = 928, and `fw.rev >= 598` leads to the new branch: they
 * are the gates that decide half the bring-up, and they come from the data,
 * not from a constant here.
 */
#define FW_HDR_LEN	8		/* type, ver, 2 pad, be32 size */
#define FW_PAYLOAD	64

struct shim_firmware {			/* prefix of struct firmware */
	unsigned long size;
	const unsigned char *data;
	void *priv;
};

/*
 * One blob PER TYPE, not a single shared one.
 *
 * b43 keeps four firmwares alive together -- dev->fw.ucode, .pcm,
 * .initvals, .initvals_band -- and uses them later, not at request time: with
 * a single static blob the last request would overwrite the others and
 * b43_upload_microcode() would read the header of an initval list. The IVs
 * share one because the two requests are of the same type and have zero
 * entries.
 */
enum { SHIM_FW_UCODE, SHIM_FW_PCM, SHIM_FW_IV, SHIM_FW_SLOTS };

static struct shim_firmware shim_fw[SHIM_FW_SLOTS];
static unsigned char shim_fw_blob[SHIM_FW_SLOTS][FW_HDR_LEN + FW_PAYLOAD];

static struct shim_firmware *shim_fw_build(const char *name)
{
	unsigned char type = 'u';	/* B43_FW_TYPE_UCODE */
	int slot = SHIM_FW_UCODE;
	unsigned char *blob;

	if (strstr(name, "pcm")) {
		type = 'p';
		slot = SHIM_FW_PCM;
	} else if (strstr(name, "initval") || strstr(name, "_iv")) {
		type = 'i';
		slot = SHIM_FW_IV;
	}

	blob = shim_fw_blob[slot];
	memset(blob, 0, FW_HDR_LEN + FW_PAYLOAD);
	blob[0] = type;
	blob[1] = 1;			/* ver: the only one accepted */
		/* be32(size) = the bytes after the header. For the IVs it is the
		 * number of IVs, and zero is valid: an empty list emits no op. */
	if (type == 'i') {
		shim_fw[slot].size = FW_HDR_LEN;
	} else {
		blob[4] = (FW_PAYLOAD >> 24) & 0xff;
		blob[5] = (FW_PAYLOAD >> 16) & 0xff;
		blob[6] = (FW_PAYLOAD >> 8) & 0xff;
		blob[7] = FW_PAYLOAD & 0xff;
		shim_fw[slot].size = FW_HDR_LEN + FW_PAYLOAD;
	}
	shim_fw[slot].data = blob;
	return &shim_fw[slot];
}

/*
 * The real firmware, if B43_FW_DIR points at it: `name` is the path b43 asks
 * /lib/firmware for ("b43/ucode42.fw"), here relative to that directory.
 * reverse-tools/fw_from_capture.py derives it from a bus capture of the
 * stock driver's `up`, which writes ucode and initvals through the same
 * ports as b43: with the minimal blob the initvals are empty and the core's
 * final state cannot be compared with the capture's. A file missing from the
 * directory gets the minimal blob, as without B43_FW_DIR.
 */
static struct shim_firmware *shim_fw_load(const char *name)
{
	const char *dir = getenv("B43_FW_DIR");
	struct shim_firmware *fw;
	char path[512];
	unsigned char *data;
	long len;
	FILE *f;

	if (!dir || !*dir)
		return NULL;
	snprintf(path, sizeof(path), "%s/%s", dir, name);
	f = fopen(path, "rb");
	if (!f)
		return NULL;
	fseek(f, 0, SEEK_END);
	len = ftell(f);
	rewind(f);
	fw = calloc(1, sizeof(*fw));
	data = malloc(len > 0 ? len : 1);
	if (!fw || !data || fread(data, 1, len, f) != (size_t)len) {
		fclose(f);
		free(fw);
		free(data);
		return NULL;
	}
	fclose(f);
	fw->size = len;
	fw->data = data;
	return fw;
}

static struct shim_firmware *shim_fw_get(const char *name)
{
	struct shim_firmware *fw = shim_fw_load(name);

	return fw ? fw : shim_fw_build(name);
}

int request_firmware(const void **fw, const char *name, void *dev)
{
	*fw = shim_fw_get(name);
	return 0;
}

/*
 * The path b43 really uses. It must not fail: b43_do_request_fw() calls the
 * nowait variant and, if it returns negative, prints "Unable to load
 * firmware" and **returns the error** -- the comment about falling through to
 * the synchronous path holds only for a result >= 0 -- and
 * b43_upload_microcode() then dereferences a null dev->fw.ucode.data.
 *
 * The continuation is called inline here, which is b43_fw_cb(): it puts the
 * blob in ctx->blob and completes. Then wait_for_completion() returns at once
 * -- in the shim it does not wait -- and b43 finds ctx->blob and goes on. It
 * is the same reasoning as the work items in subsystem_stub.c: the suite is
 * single-threaded, and a really asynchronous load would make the trace
 * unordered.
 */
int request_firmware_nowait(void *mod, int uevent, const char *name,
			    void *dev, unsigned int gfp, void *ctx, void *cont)
{
	void (*cb)(const void *fw, void *context) = cont;

	if (!cb)
		return -22;
	cb(shim_fw_get(name), ctx);
	return 0;
}

void release_firmware(const void *fw) { }

/* --- interrupts, skb, rng, rfkill: none of this emits ops ------------- */

/*
 * b43's two handlers, to deliver the interrupts the timeline brings: the
 * noise sample ready. The hard handler reads the reason from the register,
 * and bcma_stub.c serves the reason; if it asks for the thread, the thread
 * follows right away, as the kernel does on a single CPU.
 */
static int (*irq_hard)(int, void *);
static int (*irq_thread)(int, void *);
static void *irq_dev;

int request_threaded_irq(unsigned int irq, void *h, void *th,
			 unsigned long flags, const char *name, void *dev)
{
	irq_hard = (int (*)(int, void *))h;
	irq_thread = (int (*)(int, void *))th;
	irq_dev = dev;
	return 0;
}

#define SHIM_IRQ_WAKE_THREAD	2

void b43_test_irq(void)
{
	if (irq_hard && irq_hard(0, irq_dev) == SHIM_IRQ_WAKE_THREAD &&
	    irq_thread)
		irq_thread(0, irq_dev);
}

/* Run b43's handler if the chip's IRQ line is raised, never re-entrantly. */
void b43_chip_deliver_irq(void)
{
	static int in_handler;

	if (in_handler || !irq_hard || !b43_chip_irq())
		return;
	in_handler = 1;
	b43_test_irq();
	in_handler = 0;
}

static void shim_sleep(unsigned long us)
{
	if (!b43_chip_active())
		return;
	b43_chip_time(us);
	b43_chip_deliver_irq();
}

void free_irq(unsigned int irq, void *dev)
{
	irq_hard = NULL;
	irq_thread = NULL;
}
void dev_kfree_skb_any_reason(void *skb, int reason) { }
/* The only skb b43 clones is the beacon, which subsystem_stub.c holds. */
void *skb_clone(void *skb, unsigned int gfp) { return skb; }
void *skb_dequeue(void *list) { return NULL; }
void skb_queue_head(void *list, void *skb) { }
void skb_queue_tail(void *list, void *skb) { }
int hwrng_register(void *rng) { return 0; }
void hwrng_unregister(void *rng) { }
void wiphy_rfkill_start_polling(void *wiphy) { }

/* --- bus driver registration ------------------------------------------ */

/*
 * Nothing is registered: the probe is captured. `b43_bcma_probe` is static,
 * so the only way to call it without touching b43 is to take it from the
 * structure b43 itself passes here. The offsets are `struct bcmn_driver`'s:
 * name, id_table, probe, remove.
 */
int (*b43_test_probe)(void *core);
void (*b43_test_remove)(void *core);

struct shim_bcma_driver {
	const char *name;
	const void *id_table;
	int (*probe)(void *core);
	void (*remove)(void *core);
};

int __bcmn_driver_register(void *drv, void *owner)
{
	struct shim_bcma_driver *d = drv;

	b43_test_probe = d->probe;
	b43_test_remove = d->remove;
	return 0;
}
void bcmn_driver_unregister(void *drv) { }
int __ssbn_driver_register(void *drv, void *owner) { return 0; }

/* b43_init() sets up the module's buses first; here they are the stubs. */
int bcmn_modinit(void) { return 0; }
void bcmn_modexit(void) { }
int ssbn_modinit(void) { return 0; }
void ssbn_modexit(void) { }

/* --- module parameters ------------------------------------------------ */

char __this_module[512];
char param_ops_int[64];
char param_ops_string[64];
char param_ops_uint[64];

#ifdef __SANITIZE_ADDRESS__
/*
 * The kernel headers, when they see __SANITIZE_ADDRESS__, remap
 * memcpy/memset/memmove onto the KASAN variants, which do not exist here.
 * Three aliases on the builtins: enough to link the ASAN=1 build, the only
 * way to make the sanitizer say *who* corrupts the memory instead of looking
 * at the symptom -- an invalid free() in one build and a SIGSEGV in another.
 */
void *__hwasan_memcpy(void *d, const void *s, size_t n);
void *__hwasan_memset(void *d, int c, size_t n);
void *__hwasan_memmove(void *d, const void *s, size_t n);

void *__hwasan_memcpy(void *d, const void *s, size_t n)
{
	return __builtin_memcpy(d, s, n);
}

void *__hwasan_memset(void *d, int c, size_t n)
{
	return __builtin_memset(d, c, n);
}

void *__hwasan_memmove(void *d, const void *s, size_t n)
{
	return __builtin_memmove(d, s, n);
}
#endif

/* --- the NVRAM, for nvram/bcm47xx_sprom.c ----------------------------- */

/*
 * A board without a SROM takes it from the router's NVRAM: B43_NVRAM is a
 * dump of it, one `name=value` per line, as the boards' nvram.txt.
 */
int bcm47xx_nvram_getenv(const char *name, char *val, size_t val_len)
{
	const char *path = getenv("B43_NVRAM");
	size_t n = strlen(name);
	char line[512];
	FILE *f;

	if (!path || !(f = fopen(path, "r")))
		return -2;		/* -ENOENT */
	while (fgets(line, sizeof(line), f)) {
		if (strncmp(line, name, n) || line[n] != '=')
			continue;
		line[strcspn(line, "\r\n")] = 0;
		snprintf(val, val_len, "%s", line + n + 1);
		fclose(f);
		return 0;
	}
	fclose(f);
	return -2;
}

/* The kernel's string helpers bcm47xx_sprom.c uses, with their semantics */
static int kstrto(const char *s, unsigned int base, long long min,
		  unsigned long long max, int sign, void *res, int size)
{
	char *end;
	unsigned long long u = 0;
	long long v = 0;

	if (!*s)
		return -22;		/* -EINVAL */
	if (sign)
		v = strtoll(s, &end, base);
	else if (*s == '-')
		return -22;
	else
		u = strtoull(s, &end, base);
	if (*end == '\n')
		end++;
	if (*end)
		return -22;
	if (sign ? v < min || v > (long long)max : u > max)
		return -34;		/* -ERANGE */
	if (sign)
		u = (unsigned long long)v;
	memcpy(res, &u, size);	/* little endian */
	return 0;
}

int kstrtou8(const char *s, unsigned int base, unsigned char *res)
{
	return kstrto(s, base, 0, 0xff, 0, res, 1);
}

int kstrtos8(const char *s, unsigned int base, signed char *res)
{
	return kstrto(s, base, -128, 127, 1, res, 1);
}

int kstrtou16(const char *s, unsigned int base, unsigned short *res)
{
	return kstrto(s, base, 0, 0xffff, 0, res, 2);
}

int kstrtouint(const char *s, unsigned int base, unsigned int *res)
{
	return kstrto(s, base, 0, 0xffffffffu, 0, res, 4);
}

char *strim(char *s)
{
	char *end = s + strlen(s);

	while (end > s && (end[-1] == ' ' || end[-1] == '\t' ||
			   end[-1] == '\n' || end[-1] == '\r'))
		*--end = 0;
	while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r')
		s++;
	return s;
}

char *strreplace(char *s, char old, char new)
{
	for (; *s; s++)
		if (*s == old)
			*s = new;
	return s;
}

int mac_pton(const char *s, unsigned char *mac)
{
	unsigned int b[6];
	int i;

	if (strlen(s) < 17 || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x",
				     &b[0], &b[1], &b[2], &b[3], &b[4],
				     &b[5]) != 6)
		return 0;
	for (i = 0; i < 6; i++)
		mac[i] = b[i];
	return 1;
}
