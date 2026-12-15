/*
 * Copyright (c) 2026 Hayzam Sherif <hayzam@FreeBSD.org>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

/*
 * Experimental block coverage for vmm.ko, built only with VMM_COV.
 *
 * The rest of the module is compiled with -fsanitize-coverage=trace-pc, so
 * every basic block calls __sanitizer_cov_trace_pc().  This file is compiled
 * without it, and records each distinct caller address in a lock-free hash
 * set.  It may run in any context: with interrupts disabled, under spin
 * locks, or around a guest entry; it neither sleeps nor takes locks.
 *
 *   sysctl -n debug.vmm_cov.anchor	runtime address of the hook itself
 *   sysctl -b debug.vmm_cov.pcs	the recorded addresses, uint64_t each
 *   sysctl -n debug.vmm_cov.overflow	addresses dropped because the set was full
 *
 * tools/tools/vmmcov/cov-report.py maps the addresses back to source.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/sysctl.h>

#include <machine/atomic.h>

#define	VMM_COV_SHIFT	17
#define	VMM_COV_SLOTS	(1u << VMM_COV_SHIFT)

static uint64_t vmm_cov_pcs[VMM_COV_SLOTS];
static u_int vmm_cov_overflow;

void	__sanitizer_cov_trace_pc(void);

void
__sanitizer_cov_trace_pc(void)
{
	uint64_t cur, pc;
	u_int i, n;

	pc = (uint64_t)(uintptr_t)__builtin_return_address(0);
	i = (u_int)((pc * 0x9e3779b97f4a7c15ULL) >> (64 - VMM_COV_SHIFT));
	for (n = 0; n < VMM_COV_SLOTS; n++) {
		cur = atomic_load_64(&vmm_cov_pcs[i]);
		if (cur == pc)
			return;
		if (cur == 0) {
			if (atomic_cmpset_64(&vmm_cov_pcs[i], 0, pc))
				return;
			if (atomic_load_64(&vmm_cov_pcs[i]) == pc)
				return;
		}
		i = (i + 1) & (VMM_COV_SLOTS - 1);
	}
	atomic_add_int(&vmm_cov_overflow, 1);
}

static SYSCTL_NODE(_debug, OID_AUTO, vmm_cov, CTLFLAG_RD | CTLFLAG_MPSAFE, 0,
    "vmm.ko block coverage");

static int
vmm_cov_pcs_sysctl(SYSCTL_HANDLER_ARGS)
{
	uint64_t pc;
	u_int i;
	int error;

	error = 0;
	for (i = 0; i < VMM_COV_SLOTS && error == 0; i++) {
		pc = atomic_load_64(&vmm_cov_pcs[i]);
		if (pc != 0)
			error = SYSCTL_OUT(req, &pc, sizeof(pc));
	}
	return (error);
}
SYSCTL_PROC(_debug_vmm_cov, OID_AUTO, pcs,
    CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_MPSAFE, NULL, 0,
    vmm_cov_pcs_sysctl, "S", "recorded basic block addresses");

static int
vmm_cov_anchor_sysctl(SYSCTL_HANDLER_ARGS)
{
	uint64_t anchor;

	anchor = (uint64_t)(uintptr_t)__sanitizer_cov_trace_pc;
	return (sysctl_handle_64(oidp, &anchor, 0, req));
}
SYSCTL_PROC(_debug_vmm_cov, OID_AUTO, anchor,
    CTLTYPE_U64 | CTLFLAG_RD | CTLFLAG_MPSAFE, NULL, 0,
    vmm_cov_anchor_sysctl, "QU", "runtime address of the hook");

SYSCTL_UINT(_debug_vmm_cov, OID_AUTO, overflow, CTLFLAG_RD,
    &vmm_cov_overflow, 0, "addresses dropped");
