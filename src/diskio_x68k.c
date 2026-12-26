/* FatFs disk I/O driver for X68000 2HD floppies and SCSI hard
 * disks via IOCS.
 *
 * IOCS _B_READ (0x46) / _B_WRITE (0x45):
 *   D1 = pda * 256 + mode   (pda $90-$93 = FD0-FD3,
 *                            mode bit6=MFM, bit5=retry, bit4=seek)
 *   D2 = (N<<24)|(cyl<<16)|(head<<8)|sector   (N=3 for 1024B, sector 1-8)
 *   D3 = byte count
 *   A1 = buffer
 *   return D0 = ST0<<24|ST1<<16|ST2<<8|C; success when ST0 IC bits (31-30) are 0.
 *
 * Drives 0 (A:) and 1 (B:) are the floppies FD0 and FD1.  Drives 2
 * (C:) and up are Human68k partitions on SCSI hard disks; each one
 * is presented to FatFs as a drive of its own, starting at sector 0.
 */
#include "../fatfs/ff.h"
#include "../fatfs/diskio.h"
#include "drives.h"


#define SECTOR_SIZE    1024
#define TOTAL_SECTORS    1232        /* 77 cyl * 2 head * 8 sec */

/* Drive letters are fixed to the physical drives, as in
 * Human68k: A: is FD0 and B: is FD1, whichever drive the
 * system was booted from. */
static int pda_of(BYTE pdrv)
{
    return pdrv == 0 ? 0x90 : 0x91;
}

static int iocs_disk(int fn, int pda_mode, int pos, int size, void *buf)
{
    register int _d0 __asm__("d0") = fn;
    register int _d1 __asm__("d1") = pda_mode;
    register int _d2 __asm__("d2") = pos;
    register int _d3 __asm__("d3") = size;
    register void *_a1 __asm__("a1") = buf;
    __asm__ __volatile__("trap #15"
                 : "+d"(_d0), "+d"(_d1), "+d"(_d2), "+d"(_d3),
                   "+a"(_a1)
                 :
                 : "cc", "memory");
    return _d0;
}

static DRESULT rw_sectors(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count,
              int write)
{
    int pda_mode = (pda_of(pdrv) << 8) | 0x70;
    UINT i;

    if (pdrv >= FD_DRIVES)
        return RES_PARERR;
    /* Read/write a whole track remainder in one IOCS call:
     * one call per sector can miss the next sector header on
     * real hardware and cost a full revolution each time. */
    for (i = 0; i < count; ) {
        LBA_t lba = sector + i;
        int cyl = (int)(lba >> 4);
        int head = (int)((lba >> 3) & 1);
        int sec = (int)(lba & 7) + 1;
        UINT chunk = 8 - (UINT)(lba & 7);
        int pos, ret;
        if (chunk > count - i)
            chunk = count - i;
        pos = (3 << 24) | (cyl << 16) | (head << 8) | sec;
        ret = iocs_disk(write ? 0x45 : 0x46, pda_mode, pos,
                (int)chunk * SECTOR_SIZE, buff + i * SECTOR_SIZE);
        if (ret & 0xC0000000)
            return RES_ERROR;
        i += chunk;
    }
    return RES_OK;
}


/* Sector read cache: FatFs re-reads FAT and directory sectors
 * on every file open through its 1-sector window, which costs
 * a floppy revolution each time on real hardware.  Cache the
 * most recently used sectors (16 x 1KB).  Writes go through
 * immediately and update any cached copy; the cache for a
 * drive is dropped when a disk swap is detected. */
#define CACHE_ENTRIES 16
static struct {
    BYTE pdrv;
    LBA_t sector;
    unsigned long used;
    BYTE data[SECTOR_SIZE];
} cache[CACHE_ENTRIES];
static unsigned long cache_clock;

void disk_cache_invalidate(BYTE pdrv)
{
    int i;
    for (i = 0; i < CACHE_ENTRIES; i++)
        if (cache[i].pdrv == pdrv)
            cache[i].used = 0;
}

static int cache_find(BYTE pdrv, LBA_t sector)
{
    int i;
    for (i = 0; i < CACHE_ENTRIES; i++)
        if (cache[i].used && cache[i].pdrv == pdrv &&
            cache[i].sector == sector)
            return i;
    return -1;
}

static void cache_store(BYTE pdrv, LBA_t sector, const BYTE *data)
{
    int i, victim = 0;
    for (i = 0; i < CACHE_ENTRIES; i++) {
        if (cache[i].used && cache[i].pdrv == pdrv &&
            cache[i].sector == sector) {
            victim = i;
            break;
        }
        if (cache[i].used < cache[victim].used)
            victim = i;
    }
    cache[victim].pdrv = pdrv;
    cache[victim].sector = sector;
    cache[victim].used = ++cache_clock;
    __builtin_memcpy(cache[victim].data, data, SECTOR_SIZE);
}

/* ---------- SCSI hard disks ---------- */

/* SCSI IOCS (_SCSIDRV, $F5) sub-functions.  D1 = sub-function,
 * D2 = block, D3 = count, D4 = SCSI ID, A1 = buffer,
 * D5 = block length code (0:256 1:512 2:1024 bytes).
 * D0 = 0 on success. */
#define S_INQUIRY    0x20
#define S_READ        0x21
#define S_WRITE        0x22
#define S_TESTUNIT    0x24
#define S_READCAP    0x25
#define S_READEXT    0x26
#define S_WRITEEXT    0x27

/* Limits of the 6-byte commands behind _S_READ / _S_WRITE */
#define S_MAX_BLOCK    0x200000UL
#define S_MAX_COUNT    255

/* Human68k partition table: at byte 2048 of the disk, "X68K" plus
 * 12 bytes, then 15 entries of 16 bytes (all big-endian):
 *   +0 "Human68k", +8 flag (bit 0 set: unusable),
 *   +9 start (24 bits), +12 size, both in 1KB units. */
#define PT_SECTOR    2
#define PT_ENTRIES    15

static struct {
    BYTE id;        /* SCSI ID */
    BYTE shift;        /* 1KB sector = 1 << shift device blocks */
    DWORD start;        /* first 1KB sector on the disk */
    DWORD size;        /* 1KB sectors */
} parts[MAX_DRIVES - FD_DRIVES];
static int nparts;

int drive_count(void)
{
    return FD_DRIVES + nparts;
}

static int scsi_call(int fn, DWORD block, DWORD count, int id, int code,
             void *buf)
{
    register int _d0 __asm__("d0") = 0xF5;
    register int _d1 __asm__("d1") = fn;
    register DWORD _d2 __asm__("d2") = block;
    register DWORD _d3 __asm__("d3") = count;
    register int _d4 __asm__("d4") = id;
    register int _d5 __asm__("d5") = code;
    register void *_a1 __asm__("a1") = buf;
    __asm__ __volatile__("trap #15"
                 : "+d"(_d0), "+d"(_d1), "+d"(_d2), "+d"(_d3),
                   "+d"(_d4), "+d"(_d5), "+a"(_a1)
                 :
                 : "cc", "memory");
    return _d0;
}

/* Read/write 1KB sectors counted from the start of the disk. */
static DRESULT scsi_rw(int id, int shift, BYTE *buff, DWORD sector,
               UINT count, int write)
{
    while (count > 0) {
        UINT n = S_MAX_COUNT >> shift;
        DWORD block = sector << shift;
        int ext, fn;
        if (n > count)
            n = count;
        ext = block + (n << shift) > S_MAX_BLOCK;
        fn = write ? (ext ? S_WRITEEXT : S_WRITE)
                   : (ext ? S_READEXT : S_READ);
        if (scsi_call(fn, block, n << shift, id, 2 - shift, buff) != 0)
            return RES_ERROR;
        buff += n * SECTOR_SIZE;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

/* The range check keeps a corrupt FAT from reaching the partition
 * table or a neighbouring partition. */
static DRESULT hdd_rw(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count,
              int write)
{
    int i = pdrv - FD_DRIVES;

    if (i >= nparts || sector >= parts[i].size ||
        count > parts[i].size - sector)
        return RES_PARERR;
    return scsi_rw(parts[i].id, parts[i].shift, buff,
               parts[i].start + sector, count, write);
}

static DWORD be32(const BYTE *p)
{
    return ((DWORD)p[0] << 24) | ((DWORD)p[1] << 16) |
           ((DWORD)p[2] << 8) | p[3];
}

static void scan_disk(int id)
{
    static BYTE buf[SECTOR_SIZE];
    DWORD total, blen;
    int i, shift;

    /* The first command after a reset may only report the reset
     * (unit attention), so try a few times. */
    for (i = 0; ; i++) {
        int r = scsi_call(S_TESTUNIT, 0, 0, id, 0, 0);
        if (r == 0)
            break;
        if (r == -1 || i == 3)
            return;
    }
    /* Fixed direct-access devices only: there is no media change
     * handling for removable ones. */
    if (scsi_call(S_INQUIRY, 0, 36, id, 0, buf) != 0 ||
        buf[0] != 0 || (buf[1] & 0x80))
        return;
    if (scsi_call(S_READCAP, 0, 0, id, 0, buf) != 0)
        return;
    total = be32(buf);        /* last block number */
    blen = be32(buf + 4);
    for (shift = 0; shift < 3 && blen != (DWORD)(SECTOR_SIZE >> shift); )
        shift++;
    if (shift == 3)
        return;
    total = (total >> shift) + (((total + 1) & ((1 << shift) - 1)) == 0);

    if (scsi_rw(id, shift, buf, 0, 1, 0) != RES_OK ||
        __builtin_memcmp(buf, "X68SCSI1", 8) != 0)
        return;
    if (scsi_rw(id, shift, buf, PT_SECTOR, 1, 0) != RES_OK ||
        __builtin_memcmp(buf, "X68K", 4) != 0)
        return;
    for (i = 1; i <= PT_ENTRIES; i++) {
        const BYTE *e = buf + i * 16;
        DWORD start = be32(e + 8) & 0xFFFFFF;
        DWORD size = be32(e + 12);
        if (nparts >= MAX_DRIVES - FD_DRIVES)
            return;
        if (__builtin_memcmp(e, "Human68k", 8) != 0 || (e[8] & 1))
            continue;
        if (start <= PT_SECTOR || size == 0 || start >= total ||
            size > total - start)
            continue;
        parts[nparts].id = (BYTE)id;
        parts[nparts].shift = (BYTE)shift;
        parts[nparts].start = start;
        parts[nparts].size = size;
        nparts++;
    }
}

void hdd_init(void)
{
    /* The IPL fills unused IOCS vectors with the function number in
     * the top byte; calling one of those stops in an error screen.
     * SRAM $ED0070 holds our own SCSI ID when $ED006F is 'V'. */
    unsigned long vec_addr = 0x400 + 0xF5 * 4, sram_addr = 0xED006F;
    const volatile BYTE *sram;
    int id, own = 7;

    __asm__ volatile ("" : "+r" (vec_addr), "+r" (sram_addr));
    nparts = 0;
    if ((*(volatile unsigned long *)vec_addr >> 24) == 0xF5)
        return;
    sram = (const volatile BYTE *)sram_addr;
    if (sram[0] == 'V')
        own = sram[1] & 7;
    for (id = 0; id < 8; id++)
        if (id != own)
            scan_disk(id);
}

DSTATUS disk_status(BYTE pdrv)
{
    return pdrv < drive_count() ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    return disk_status(pdrv);
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    UINT i;
    DRESULT r;
    if (pdrv >= FD_DRIVES)
        return hdd_rw(pdrv, buff, sector, count, 0);
    for (i = 0; i < count; i++) {
        int e = cache_find(pdrv, sector + i);
        if (e < 0)
            break;
        cache[e].used = ++cache_clock;
        __builtin_memcpy(buff + i * SECTOR_SIZE, cache[e].data,
                 SECTOR_SIZE);
    }
    if (i == count)
        return RES_OK;
    r = rw_sectors(pdrv, buff + i * SECTOR_SIZE, sector + i,
               count - i, 0);
    if (r != RES_OK)
        return r;
    for (; i < count; i++)
        cache_store(pdrv, sector + i, buff + i * SECTOR_SIZE);
    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    DRESULT r;
    UINT i;
    if (pdrv >= FD_DRIVES)
        return hdd_rw(pdrv, (BYTE *)buff, sector, count, 1);
    r = rw_sectors(pdrv, (BYTE *)buff, sector, count, 1);
    if (r != RES_OK)
        return r;
    for (i = 0; i < count; i++)
        if (cache_find(pdrv, sector + i) >= 0)
            cache_store(pdrv, sector + i, buff + i * SECTOR_SIZE);
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv >= drive_count())
        return RES_PARERR;
    switch (cmd) {
    case CTRL_SYNC:
        return RES_OK;
    case GET_SECTOR_COUNT:
        *(LBA_t *)buff = pdrv < FD_DRIVES ? TOTAL_SECTORS :
                 parts[pdrv - FD_DRIVES].size;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)buff = SECTOR_SIZE;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

/* Timestamp for FatFs from the IOCS RTC.
 * _DATEGET/_TIMEGET return BCD; _DATEBIN/_TIMEBIN convert to the
 * packed binary form (same layout as FAT date/time fields). */
static int iocs0(int fn)
{
    register int _d0 __asm__("d0") = fn;
    __asm__ __volatile__("trap #15" : "+d"(_d0) : : "cc", "memory");
    return _d0;
}

static int iocs1(int fn, int d1)
{
    register int _d0 __asm__("d0") = fn;
    register int _d1 __asm__("d1") = d1;
    __asm__ __volatile__("trap #15"
                 : "+d"(_d0), "+d"(_d1)
                 :
                 : "cc", "memory");
    return _d0;
}

DWORD get_fattime(void)
{
    /* _DATEBIN: wwwwyyyy yyyyyyyy mmmmmmmm dddddddd
     * _TIMEBIN: 00000000 hhhhhhhh mmmmmmmm ssssssss */
    int date = iocs1(0x55, iocs0(0x54));    /* _DATEBIN(_DATEGET) */
    int time = iocs1(0x57, iocs0(0x56));    /* _TIMEBIN(_TIMEGET) */
    int year = ((date >> 16) & 0xFFF) - 1980;
    int mon = (date >> 8) & 0xFF;
    int day = date & 0xFF;
    int hour = (time >> 16) & 0xFF;
    int min = (time >> 8) & 0xFF;
    int sec = time & 0xFF;

    if (mon < 1 || mon > 12 || day < 1 || day > 31 ||
        year < 0 || year > 127)
        return ((DWORD)(2026 - 1980) << 25) | (12 << 21) | (12 << 16);
    return ((DWORD)year << 25) | ((DWORD)mon << 21) | ((DWORD)day << 16)
        | ((DWORD)hour << 11) | ((DWORD)min << 5) | (DWORD)(sec / 2);
}
