/*
 *	netlog_ring.c
 *	Wireless console, part 1 of 2: keep a copy of everything printed.
 *
 *	Every byte the console prints (tm_printf, tm_putstring, the kernel's
 *	own banner and fault reports) goes through tm_snd_dat() in tm_com.c.
 *	With NETLOG=1, tm_snd_dat() also hands the bytes to tm_netlog_put()
 *	below, which appends them to a RAM ring buffer.  Part 2,
 *	lib/liblwip/sysdepend/pico_rp2040/netlog_utk.c, empties the ring into
 *	UDP packets once WiFi is up, and tools/netlog_listen.py prints them on
 *	the laptop.  USB output is unchanged: this is a second copy, not a
 *	replacement.
 *
 *	Why a ring and not "send it straight away":
 *	  - tm_snd_dat() runs with interrupts masked, sometimes inside an
 *	    interrupt handler, and on either core.  lwIP may only be called
 *	    from cyw43_utk_task (NO_SYS=1, see lwipopts.h), so the console path
 *	    can only leave the bytes somewhere for that task to pick up.
 *	  - Messages printed before WiFi joins (boot banner, "cyw43_init()...")
 *	    wait here and are sent as soon as the link comes up.
 *
 *	When the ring is full the OLDEST bytes are overwritten, so the newest
 *	output always gets through, and the overwrite is counted in
 *	tm_netlog_lost so the laptop can say "N bytes were lost here".
 *
 *	Locking copies usb_console.c: interrupts off on one core (SMP=0), plus
 *	a spinlock across cores (SMP=1).  Held only for a memcpy-sized loop.
 */

#include <tk/tkernel.h>
#include <tk/typedef.h>
#include <sys/sysdef.h>

#if USE_TMONITOR && TM_NETLOG

#if TK_SUPPORT_SMP
#include <tk/smp.h>
#endif

/* Must be a power of two (the index wraps with a mask).  4 KB holds the
   whole boot log with room to spare; the RP2040 has 264 KB of RAM. */
#ifndef NETLOG_RING_SIZE
#define NETLOG_RING_SIZE	4096U
#endif
#define NETLOG_RING_MASK	(NETLOG_RING_SIZE - 1U)

typedef char netlog_ring_size_must_be_power_of_two
	[((NETLOG_RING_SIZE & NETLOG_RING_MASK) == 0U) ? 1 : -1];

LOCAL UB	ring[NETLOG_RING_SIZE];
LOCAL UW	head;		/* next byte is written here          */
LOCAL UW	tail;		/* next byte is read from here        */
				/* head == tail means empty, so the ring
				   holds at most NETLOG_RING_SIZE - 1    */

/* Bytes overwritten before they could be sent.  Only ever grows (wraps
   after 4 GB); the sender reports it so the laptop can see the gap. */
EXPORT volatile UW	tm_netlog_lost;

#if TK_SUPPORT_SMP
LOCAL T_SPLOCK		ring_lock;	/* zero = unlocked, usable at boot */
#endif

LOCAL void ring_lock_enter(UINT *intsts)
{
#if TK_SUPPORT_SMP
	(void)ISpinLock(&ring_lock, intsts);
#else
	DI(*intsts);
#endif
}

LOCAL void ring_lock_leave(UINT intsts)
{
#if TK_SUPPORT_SMP
	(void)ISpinUnlock(&ring_lock, intsts);
#else
	EI(intsts);
#endif
}

/*
 * Called by tm_snd_dat() for every piece of console output.  Never waits
 * and never fails: if there is no room, the oldest byte makes room.
 */
EXPORT void tm_netlog_put(const UB *buf, INT size)
{
	UW	next;
	UINT	intsts;

	ring_lock_enter(&intsts);
	while (size-- > 0) {
		next = (head + 1U) & NETLOG_RING_MASK;
		if (next == tail) {		/* full: drop the oldest byte */
			tail = (tail + 1U) & NETLOG_RING_MASK;
			tm_netlog_lost++;
		}
		ring[head] = *buf++;
		head = next;
	}
	ring_lock_leave(intsts);
}

/*
 * Called by netlog_utk.c (cyw43_utk_task only).  Moves up to max bytes
 * out of the ring into buf and returns how many.  *lost receives the
 * running total of overwritten bytes.  Plain C types in the signature,
 * because netlog_utk.c is an lwIP file and must not include tk/tkernel.h.
 */
EXPORT int tm_netlog_take(unsigned char *buf, int max, unsigned int *lost)
{
	UINT	intsts;
	int	n = 0;

	ring_lock_enter(&intsts);
	while (n < max && tail != head) {
		buf[n++] = ring[tail];
		tail = (tail + 1U) & NETLOG_RING_MASK;
	}
	if (lost != NULL) {
		*lost = (unsigned int)tm_netlog_lost;
	}
	ring_lock_leave(intsts);

	return n;
}

#endif /* USE_TMONITOR && TM_NETLOG */
