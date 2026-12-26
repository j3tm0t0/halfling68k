/* Drive numbering shared by the disk driver, DOS layer and shell.
 * A: and B: are the floppy drives; C: and up are the Human68k
 * partitions found on SCSI hard disks at startup. */
#ifndef DRIVES_H
#define DRIVES_H

#define FD_DRIVES    2
#define MAX_DRIVES    8    /* A:-H:; must match FF_VOLUMES */

/* Scan the SCSI bus for hard disk partitions.  Call once at startup. */
void hdd_init(void);

/* Number of drives in use: the floppies plus the partitions found. */
int drive_count(void);

/* Forget cached sectors of a drive (floppy swapped). */
void disk_cache_invalidate(unsigned char pdrv);

#endif
