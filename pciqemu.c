#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"
#include "io.h"
#include "../port/pci.h"

#define MMIOBASE 0x50000000	/* VZ 32-bit window 0x50000000-0x6ffdffff */
#define ECAMBASE 0x40000000	/* VZ ECAM */
#define ECAMSIZE 0x01000000	/* bus 0 only */

typedef struct Intvec Intvec;

struct Intvec {
	Intvec *next;
	int active, removing;
	Pcidev *p;
	void (*f)(Ureg*, void*);
	void *a;
};

static uchar *ecam;
typedef struct Pcislot Pcislot;
struct Pcislot {
	Lock;
	Intvec *vec;
	int nhandler;
};

static Pcislot slots[32];

static void*
cfgaddr(int tbdf, int rno)
{
	return ecam + (BUSBNO(tbdf)<<20 | BUSDNO(tbdf)<<15 | BUSFNO(tbdf)<<12) + rno;
}

int
pcicfgrw32(int tbdf, int rno, int data, int read)
{
	u32int *p;

	if((p = cfgaddr(tbdf, rno & ~3)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

int
pcicfgrw16(int tbdf, int rno, int data, int read)
{
	u16int *p;

	if((p = cfgaddr(tbdf, rno & ~1)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

int
pcicfgrw8(int tbdf, int rno, int data, int read)
{
	u8int *p;

	if((p = cfgaddr(tbdf, rno)) != nil){
		if(read)
			data = *p;
		else
			*p = data;
	} else {
		data = -1;
	}
	return data;
}

/* Cells stay linked and are reused after the last invocation returns. */
static void
clearvec(Intvec *v)
{
	v->p = nil;
	v->f = nil;
	v->a = nil;
	v->removing = 0;
}

static void
pciinterrupt(Ureg *ureg, void *arg)
{
	Pcislot *s = arg;
	Intvec *v;

	ilock(s);
	for(v = s->vec; v != nil; v = v->next){
		if(v->p == nil || v->removing)
			continue;
		v->active++;
		iunlock(s);
		v->f(ureg, v->a);
		ilock(s);
		if(--v->active == 0 && v->removing)
			clearvec(v);
	}
	iunlock(s);
}

static void
pciintrinit(void)
{
	u32int seen = 0;
	Pcidev *p;
	int d;

	for(p = pcimatch(nil, 0, 0); p != nil; p = pcimatch(p, 0, 0)){
		d = BUSDNO(p->tbdf);
		if(seen & 1U<<d)
			continue;
		seen |= 1U<<d;
		/* Keep an unclaimed device's level interrupt off the boot stack. */
		gicspiintrinit(p->intl, pciinterrupt, &slots[d]);
	}
}

void
pciintrenable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	Pcidev *p;
	Pcislot *s;
	Intvec *v;
	int first;

	if((p = pcimatchtbdf(tbdf)) == nil){
		print("pciintrenable: %T: unknown device\n", tbdf);
		return;
	}
	s = &slots[BUSDNO(tbdf)];
	ilock(s);
	for(v = s->vec; v != nil; v = v->next)
		if(v->p == nil)
			break;
	if(v == nil){
		iunlock(s);
		if((v = xalloc(sizeof *v)) == nil)
			panic("pciintrenable: %T: no memory", tbdf);
		ilock(s);
		v->next = s->vec;
		s->vec = v;
	}
	v->p = p;
	v->f = f;
	v->a = a;
	first = s->nhandler++ == 0;
	if(first)
		gicspimask(p->intl, 0);
	iunlock(s);
	if(first)
		print("pci: %T slot %d: driver claimed; SPI %d unmasked\n",
			tbdf, BUSDNO(tbdf), p->intl);
}

/* Called from driver teardown, outside the callback being drained. */
void
pciintrdisable(int tbdf, void (*f)(Ureg*, void*), void *a)
{
	Pcidev *p;
	Pcislot *s;
	Intvec *v;
	int wait;

	if((p = pcimatchtbdf(tbdf)) == nil){
		print("pciintrdisable: %T: unknown device\n", tbdf);
		return;
	}
	s = &slots[BUSDNO(tbdf)];
	ilock(s);
	wait = 0;
	for(v = s->vec; v != nil; v = v->next){
		if(v->p != p || v->f != f || v->a != a)
			continue;
		if(!v->removing){
			v->removing = 1;
			if(--s->nhandler == 0)
				gicspimask(p->intl, 1);
		}
		if(v->active == 0)
			clearvec(v);
		else
			wait = 1;
	}
	while(wait){
		iunlock(s);
		microdelay(1);
		ilock(s);
		wait = 0;
		for(v = s->vec; v != nil; v = v->next)
			if(v->removing && v->p == p && v->f == f && v->a == a){
				wait = 1;
				break;
			}
	}
	iunlock(s);
}

static void
pcicfginit(void)
{
	char *p;
	Pcidev *pciroot;
	ulong ioa;
	uvlong base;

	fmtinstall('T', tbdffmt);

	pcimaxdno = 32;
	if(p = getconf("*pcimaxdno"))
		pcimaxdno = strtoul(p, 0, 0);

	pciscan(0, &pciroot, nil);
	if(pciroot == nil)
		return;

	/* VZ: no firmware ever wrote PciINTL; route per-slot SPIs */
	{
		Pcidev *pd;
		for(pd = pcimatch(nil, 0, 0); pd != nil; pd = pcimatch(pd, 0, 0))
			pd->intl = SPI+32+BUSDNO(pd->tbdf);
	}

	pciintrinit();

	ioa = 0;
	base = MMIOBASE;
	pcibusmap(pciroot, &base, &ioa, 1);

	if(getconf("*pcihinv"))
		pcihinv(pciroot);
}

void
pciqemulink(void)
{
	ecam = vmap(ECAMBASE, ECAMSIZE);
	pcicfginit();
}
