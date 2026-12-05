#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

/*
 * Create initial identity map in top-level page table
 * (L1BOT) for TTBR0. This page table is only used until
 * mmu1init() loads m->mmutop.
 */
void
mmuidmap(uintptr *l1bot)
{
	uintptr pa, block, attr;

	block = PGLSZ(PTLEVELS-1);
	attr = PTEWRITE | PTEAF | PTEKERNEL | PTEUXN | PTENG | PTESH(SHARE_INNER);
	for(pa = (VDRAM - KZERO) & -block; pa < (uintptr)-KZERO; pa += block){
		if(pa >= TEXTBLOCKEND)
			attr |= PTEPXN;
		l1bot[PTLX(pa, PTLEVELS-1)] = pa | PTEVALID | PTEBLOCK | attr;
	}
}

/*
 * Create initial shared kernel page table (L1) for TTBR1.
 * Map the bootstrap image and device window here. meminit() adds free RAM.
 */
void
mmu0init(uintptr *l1)
{
	uintptr va, pa, pe, attr;

	/* DRAM - INITMAP */
	attr = PTEWRITE | PTEAF | PTEKERNEL | PTEUXN | PTESH(SHARE_INNER);
	pe = INITMAP;
	for(pa = VDRAM - KZERO, va = VDRAM; pa < pe; pa += PGLSZ(1), va += PGLSZ(1)){
		if(pa >= TEXTBLOCKEND)
			attr |= PTEPXN;
		l1[PTL1X(va, 1)] = pa | PTEVALID | PTEBLOCK | attr;
	}

	/* VIRTIO */
	attr = PTEWRITE | PTEAF | PTEKERNEL | PTEUXN | PTEPXN | PTESH(SHARE_OUTER) | PTEDEVICE;
	pe = PHYSIOEND;
	for(pa = PHYSIO, va = VIRTIO; pa < pe; pa += PGLSZ(1), va += PGLSZ(1)){
		if(((pa|va) & PGLSZ(1)-1) != 0){
			l1[PTL1X(va, 1)] = (uintptr)l1 | PTEVALID | PTETABLE;
			for(; pa < pe && ((va|pa) & PGLSZ(1)-1) != 0; pa += PGLSZ(0), va += PGLSZ(0)){
				assert(l1[PTLX(va, 0)] == 0);
				l1[PTLX(va, 0)] = pa | PTEVALID | PTEPAGE | attr;
			}
			break;
		}
		l1[PTL1X(va, 1)] = pa | PTEVALID | PTEBLOCK | attr;
	}

	if(PTLEVELS > 2)
	for(va = KSEG0; va != 0; va += PGLSZ(2))
		l1[PTL1X(va, 2)] = (uintptr)&l1[L1TABLEX(va, 1)] | PTEVALID | PTETABLE;

	if(PTLEVELS > 3)
	for(va = KSEG0; va != 0; va += PGLSZ(3))
		l1[PTL1X(va, 3)] = (uintptr)&l1[L1TABLEX(va, 2)] | PTEVALID | PTETABLE;
}

void
meminit(void)
{
	char *p;
	uintptr l = VDRAM - KZERO + 128 * MiB;

	if(p = getconf("*maxmem"))
		l = strtoull(p, 0, 0);
	/* Keep allocator pages out of text blocks and the PCI vmap arena. */
	conf.mem[0].base = MAX(PGROUND((uintptr)end - KZERO), TEXTBLOCKEND);
	l = MIN(l, VMAP - KZERO) & -BY2PG;
	if(l <= conf.mem[0].base)
		panic("meminit: no RAM above kernel (limit %#p)", l);
	conf.mem[0].limit = l;
	kmapram(conf.mem[0].base, l);
	flushtlb();
	conf.mem[0].npage = (l - conf.mem[0].base)/BY2PG;
}
