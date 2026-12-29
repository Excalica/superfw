/*
 * Copyright (C) 2024 David Guillen Fandos <david@davidgf.net>
 *
 * This program is free software: you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.	 See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "gbahw.h"
#include "util.h"
#include "compiler.h"
#include "settings.h"
#include "supercard_driver.h"
#include "fatfs/ff.h"
#include "common.h"
#include "save.h"
#include "nanoprintf.h"

#pragma GCC optimize ("Os")

// All reading/writing of SRAM should be centralized here, except for IGM/DirSav/Patches.

#define SRAM_BASE_U8        ((volatile uint8_t *)(0x0E000000))
#define SRAM_BANK_SIZE      ( 64*1024)
#define SRAM_CHIP_SIZE      (128*1024)

// SuperChis maps SRAM bank separatedly (not shared with read/write bit)
#ifdef SUPERCHIS_IO
  #define SRAM_MAP_BANK(bank) sram_superchis_bank((bank))
#else
  #define SRAM_MAP_BANK(bank) set_supercard_mode(MAPPED_SDRAM, (bank) ? true : false, true)
#endif

// Writes data to SRAM, write may not cross a bank boundary.
void write_sram_buffer(const uint8_t *buffer, unsigned offset, unsigned len) {
  SRAM_MAP_BANK(offset / SRAM_BANK_SIZE);
  offset &= (SRAM_BANK_SIZE - 1);

  for (unsigned i = 0; i < len; i++)
    SRAM_BASE_U8[offset + i] = buffer[i];

  set_supercard_mode(MAPPED_SDRAM, true, true);
}

void read_sram_buffer(uint8_t *buffer, unsigned offset, unsigned len) {
  SRAM_MAP_BANK(offset / SRAM_BANK_SIZE);
  offset &= (SRAM_BANK_SIZE - 1);

  for (unsigned i = 0; i < len; i++)
    buffer[i] = SRAM_BASE_U8[offset + i];

  set_supercard_mode(MAPPED_SDRAM, true, true);
}

bool load_save_sram(const char *savefn) {
  FIL fd;
  FRESULT res = f_open(&fd, savefn, FA_READ);
  if (res != FR_OK)
    return false;

  // Proceed to load the file, up to 128KB
  erase_sram();

  uint8_t buf[4*1024];
  for (unsigned i = 0; i < SRAM_CHIP_SIZE; i += sizeof(buf)) {
    UINT rdbytes = 0;
    if (FR_OK != f_read(&fd, buf, sizeof(buf), &rdbytes)) {
      f_close(&fd);
      return false;
    }

    write_sram_buffer(buf, i, rdbytes);
    set_supercard_mode(MAPPED_SDRAM, true, true);

    if (rdbytes < sizeof(buf))
      break;   // EOF
  }

  f_close(&fd);
  return true;
}

bool wipe_sav_file(const char *fn) {
  FIL fd;
  FRESULT res = f_open(&fd, fn, FA_WRITE | FA_CREATE_ALWAYS);
  if (res != FR_OK)
    return false;

  uint16_t tmpbuf[4096/2];
  dma_memset16(tmpbuf, 0xFFFF, sizeof(tmpbuf) / 2);

  for (unsigned i = 0; i < SRAM_CHIP_SIZE; i += sizeof(tmpbuf)) {
    UINT wrbytes = 0;
    res = f_write(&fd, tmpbuf, sizeof(tmpbuf), &wrbytes);
    if (res != FR_OK || wrbytes != sizeof(tmpbuf)) {
      f_close(&fd);
      return false;
    }
  }

  WRITE_LOG("Wiped save file: %s", fn);

  return f_close(&fd) == FR_OK;
}

// Writes the first "size" bytes of the SRAM to an open file.
static bool write_sram(FIL *fd, unsigned size) {
  bool ok = true;
  for (unsigned i = 0; i < size && ok; i += 1024) {
    uint8_t tmpbuf[1024];
    UINT wrbytes;
    const unsigned towrite = MIN(sizeof(tmpbuf), size - i);
    read_sram_buffer(tmpbuf, i, towrite);
    ok = FR_OK == f_write(fd, tmpbuf, towrite, &wrbytes) && wrbytes == towrite;
  }
  return ok;
}

bool write_save_sram(const char *fn) {
  char savetmpl[MAX_FN_LEN];
  strcpy(savetmpl, fn);
  replace_extension(savetmpl, "");
  return write_save_sram_rotate(savetmpl, 0);
}

// Compares the first "size" bytes of the SRAM to a save file.
bool compare_save_sram(const char *fn, unsigned size) {
  FIL fd;
  FRESULT res = f_open(&fd, fn, FA_READ);
  if (res != FR_OK)
    return false;

  bool mism = false;
  for (unsigned i = 0; i < size && !mism; i += 1024) {
    UINT rdbytes = 0;
    uint8_t tmpbuf[1024];
    res = f_read(&fd, tmpbuf, sizeof(tmpbuf), &rdbytes);
    if (res != FR_OK || rdbytes == 0) {
      f_close(&fd);
      return false;
    }

    // Read SRAM and compare read values
    volatile uint8_t *sram_ptr = &SRAM_BASE_U8[i % SRAM_BANK_SIZE];
    unsigned bank = i / SRAM_BANK_SIZE;
    SRAM_MAP_BANK(bank);
    for (unsigned j = 0; j < 1024 && i + j < size; j++)
      if (tmpbuf[j] != sram_ptr[j])
        mism = true;
    set_supercard_mode(MAPPED_SDRAM, true, true);
  }
  f_close(&fd);

  WRITE_LOG("Compared file '%s' to SRAM contents: %s", fn, mism ? "mismatch" : "identical");

  return !mism;
}

// Removes the read-only attribute of a save file (if set), so that it can be overwritten.
static void make_writable(const char *fn) {
  FILINFO info;
  if (FR_OK == f_stat(fn, &info) && (info.fattrib & AM_RDO))
    f_chmod(fn, 0, AM_RDO);
}

// Checks for a file with some data (it's empty if the power failed while creating it).
static bool check_file_data(const char *fn) {
  FILINFO info;
  return FR_OK == f_stat(fn, &info) && info.fsize;
}

// Opens a file to overwrite it in place: an existing file keeps its clusters, so neither the
// filesystem nor any other file can get damaged if the power fails. The missing space (if any)
// is allocated beforehand, a file is left as it was if it does not fit in the card.
static bool open_overwrite(FIL *fd, const char *fn, FSIZE_t size) {
  if (FR_OK != f_open(fd, fn, FA_READ | FA_WRITE | FA_OPEN_ALWAYS))
    return false;

  const FSIZE_t osize = f_size(fd);
  if (FR_OK == f_lseek(fd, MAX(size, osize)) && f_tell(fd) >= size && FR_OK == f_lseek(fd, 0))
    return true;

  f_lseek(fd, osize);
  f_truncate(fd);
  f_close(fd);
  if (!osize)
    f_unlink(fn);
  return false;
}

// Copies some data between two open files.
static bool copy_data(FIL *fsrc, FIL *fdst, unsigned size) {
  bool ok = true;
  for (unsigned i = 0; i < size && ok; i += 1024) {
    uint8_t buffer[1024];
    UINT rdbytes, wrbytes;
    const unsigned tocopy = MIN(sizeof(buffer), size - i);
    ok = FR_OK == f_read(fsrc, buffer, tocopy, &rdbytes) && rdbytes == tocopy &&
         FR_OK == f_write(fdst, buffer, tocopy, &wrbytes) && wrbytes == tocopy;
  }
  return ok;
}

// Overwrites (or creates) a file with a copy of another one.
static bool copy_file(const char *srcfn, const char *dstfn) {
  FIL fsrc, fdst;
  if (FR_OK != f_open(&fsrc, srcfn, FA_READ))
    return false;

  bool ok = open_overwrite(&fdst, dstfn, f_size(&fsrc));
  if (ok) {
    ok = copy_data(&fsrc, &fdst, f_size(&fsrc)) && FR_OK == f_truncate(&fdst);
    ok = FR_OK == f_close(&fdst) && ok;
  }

  f_close(&fsrc);
  return ok;
}

// Makes a backup: copies .sav to .1.sav, or .1.sav to .2.sav (and so on). These are copies since
// a power failure during a rename can leave two files that share the same clusters.
static bool backup_savefile(const char *templ_fn, unsigned num) {
  char srcfn[MAX_FN_LEN], dstfn[MAX_FN_LEN];

  WRITE_LOG("Making backup #%d of save file '%s'", num, templ_fn);

  npf_snprintf(dstfn, sizeof(dstfn), "%s.%u.sav", templ_fn, num);
  if (num > 1)
    npf_snprintf(srcfn, sizeof(srcfn), "%s.%u.sav", templ_fn, num - 1);
  else
    npf_snprintf(srcfn, sizeof(srcfn), "%s.sav", templ_fn);

  return !check_file_data(srcfn) || copy_file(srcfn, dstfn);
}

// Save files are overwritten in place. The new data goes to a journal file first, so there is a
// complete save in the card all the time: if the power fails the next boot takes it from there.
// The journal is never deleted. Its header is a single sector, that tells if it is in use.
typedef struct {
  uint32_t magic;
  uint32_t size;                // Size of the save (it comes after this header)
  uint32_t backups;             // Number of backups left to do
  char templ_fn[MAX_FN_LEN];    // File to write, without .sav
  uint32_t padding[60];
  uint32_t magic_end;           // Discard the header if just half of it was written
} t_save_journal;

_Static_assert (sizeof(t_save_journal) == 512, "t_save_journal must be a sector");

static bool write_journal_header(FIL *fd, const t_save_journal *hdr) {
  UINT wrbytes;
  return FR_OK == f_lseek(fd, 0) &&
         FR_OK == f_write(fd, hdr, sizeof(*hdr), &wrbytes) && wrbytes == sizeof(*hdr) &&
         FR_OK == f_sync(fd);
}

// Writes the first "size" bytes of the SRAM to the journal.
static bool write_journal(const char *templ_fn, unsigned size, unsigned backups) {
  FIL fd;
  t_save_journal hdr;

  finish_save_journal();     // It's not in use, unless some error happened.
  f_mkdir(SUPERFW_DIR);
  if (!open_overwrite(&fd, SAVE_JOURNAL_FILEPATH, sizeof(hdr) + SRAM_CHIP_SIZE))
    return false;

  // Write an empty header, and a valid one once all the data is there.
  memset(&hdr, 0, sizeof(hdr));
  bool ok = write_journal_header(&fd, &hdr) && write_sram(&fd, size);
  if (ok) {
    hdr.magic = hdr.magic_end = SAVE_JOURNAL_MAGIC;
    hdr.size = size;
    hdr.backups = backups;
    strcpy(hdr.templ_fn, templ_fn);
    ok = write_journal_header(&fd, &hdr);
  }

  return FR_OK == f_close(&fd) && ok;
}

// Writes the save file using the journal (if it's in use), after making the backups.
bool finish_save_journal() {
  FIL fd, fsave;
  UINT rdbytes;
  t_save_journal hdr;
  char savefn[MAX_FN_LEN];

  if (FR_OK != f_open(&fd, SAVE_JOURNAL_FILEPATH, FA_READ | FA_WRITE))
    return true;

  if (FR_OK != f_read(&fd, &hdr, sizeof(hdr), &rdbytes) || rdbytes != sizeof(hdr) ||
      hdr.magic != SAVE_JOURNAL_MAGIC || hdr.magic_end != SAVE_JOURNAL_MAGIC) {
    f_close(&fd);
    return true;
  }

  // Make the backups, the oldest one first. Only the last one (a copy of the current save) counts
  // as an error, the older ones might not fit in the card.
  bool backup_ok = true;
  while (hdr.backups) {
    backup_ok = backup_savefile(hdr.templ_fn, hdr.backups--);
    write_journal_header(&fd, &hdr);
  }

  // Now overwrite the save. The journal remains in use if there is any error.
  npf_snprintf(savefn, sizeof(savefn), "%s.sav", hdr.templ_fn);
  create_basepath(savefn);
  make_writable(savefn);
  bool ok = open_overwrite(&fsave, savefn, hdr.size);
  if (ok) {
    ok = FR_OK == f_lseek(&fd, sizeof(hdr)) && copy_data(&fd, &fsave, hdr.size);
    ok = FR_OK == f_close(&fsave) && ok;
  }

  if (ok) {
    memset(&hdr, 0, sizeof(hdr));
    ok = write_journal_header(&fd, &hdr);
  }

  f_close(&fd);
  return ok && backup_ok;
}

// Checks whether a save file exists. Older versions could leave just a ".tmp.sav" file if the
// power failed, use a copy of it in that case.
bool find_save_file(const char *savefn) {
  char tmpfn[MAX_FN_LEN + 4];
  strcpy(tmpfn, savefn);
  replace_extension(tmpfn, ".tmp.sav");

  finish_save_journal();     // It's not in use, unless some error happened.
  return check_file_data(savefn) || (check_file_data(tmpfn) && copy_file(tmpfn, savefn));
}

// Writes the SRAM to the save file, after making as many backups as requested.
// No other file is ever renamed, deleted nor overwritten.
bool write_save_sram_rotate(const char *templ_fn, unsigned max_backups) {
  return write_journal(templ_fn, SRAM_CHIP_SIZE, max_backups) && finish_save_journal();
}

bool write_save_sram_safe_overwrite(const char *templ_fn) {
  return write_save_sram_rotate(templ_fn, 0);
}

// The SRAM loses its data if the battery is dead, and the next boot would overwrite a good save with
// garbage. Satoru only uses the lower half of the SRAM, so there is room for a mark at the end of the
// upper half. It is placed before the game starts: if it is gone, so is the save.
#define SRAM_MARK_SIZE      16
#define SRAM_MARK_OFFSET    (SRAM_CHIP_SIZE - SRAM_MARK_SIZE)
static const uint8_t sram_mark[SRAM_MARK_SIZE] = "SuperFW SRAM OK";

static bool sram_equals(unsigned offset, const uint8_t *data) {
  uint8_t tmp[SRAM_MARK_SIZE];
  read_sram_buffer(tmp, offset, sizeof(tmp));
  return !memcmp(tmp, data, sizeof(tmp));
}

// Places the mark, unless this cart has no upper half (it would be a mirror of the lower one).
static bool place_sram_mark() {
  const unsigned mirror_offset = SRAM_MARK_OFFSET - SRAM_BANK_SIZE;
  uint8_t low[SRAM_MARK_SIZE], high[SRAM_MARK_SIZE];
  read_sram_buffer(low, mirror_offset, sizeof(low));
  read_sram_buffer(high, SRAM_MARK_OFFSET, sizeof(high));
  write_sram_buffer(sram_mark, SRAM_MARK_OFFSET, sizeof(sram_mark));

  if (sram_equals(mirror_offset, low) && sram_equals(SRAM_MARK_OFFSET, sram_mark))
    return true;

  write_sram_buffer(high, SRAM_MARK_OFFSET, sizeof(high));
  return false;
}

// Checks whether the SRAM still has the data of the last game. Should the mark be gone for any other
// reason, the magic number of the Goomba/Satoru saves is good enough (MBC30 games do not have it).
static bool check_sram_data() {
  uint32_t magic;
  read_sram_buffer((uint8_t*)&magic, 0, sizeof(magic));
  return sram_equals(SRAM_MARK_OFFSET, sram_mark) || (magic & ~1U) == 0x57A731D8;
}

// Keeps the contents of the SRAM in a file of its own (it is not an error if that is not possible).
static void write_rejected_sram() {
  FIL fd;
  if (open_overwrite(&fd, REJECTED_SRAM_FILEPATH, SRAM_CHIP_SIZE)) {
    write_sram(&fd, SRAM_CHIP_SIZE);
    f_close(&fd);
  }
}

// The mark is not part of the save: these get and restore the contents of the save file at its place.
static void read_save_tail(const char *fn, uint8_t *tail) {
  FIL fd;
  UINT rdbytes;
  memset(tail, 0xFF, SRAM_MARK_SIZE);
  if (FR_OK == f_open(&fd, fn, FA_READ)) {
    if (FR_OK == f_lseek(&fd, SRAM_MARK_OFFSET))
      f_read(&fd, tail, SRAM_MARK_SIZE, &rdbytes);
    f_close(&fd);
  }
}

static void write_save_tail(const char *fn, const uint8_t *tail) {
  FIL fd;
  UINT wrbytes;
  if (FR_OK == f_open(&fd, fn, FA_READ | FA_WRITE)) {
    if (FR_OK == f_lseek(&fd, SRAM_MARK_OFFSET))
      f_write(&fd, tail, SRAM_MARK_SIZE, &wrbytes);
    f_close(&fd);
  }
}

// Writes a save game from SRAM using a pending file sentinel as input.
unsigned flush_pending_sram() {
  FIL fd;
  FRESULT res = f_open(&fd, PENDING_SAVE_FILEPATH, FA_READ);
  if (res != FR_OK)
    return ERR_SAVE_FLUSH_NOSENTINEL;

  // The file contains the save filename template, plus options.
  UINT rdbytes = 0;
  char content[512];
  if (FR_OK != f_read(&fd, content, sizeof(content) - 1, &rdbytes)) {
    f_close(&fd);
    return ERR_SAVE_FLUSH_NOSENTINEL;
  }
  content[rdbytes] = 0;

  // Separate options using NULL.
  unsigned l = strlen(content);
  for (unsigned i = 0; i < l; i++)
    if (content[i] == '\n')
      content[i] = 0;

  // Extract the filename and options
  const char *savefn = content;
  const char *bkpn = NULL;
  bool marked = false;
  for (unsigned i = strlen(content) + 1; i < l + 1; ) {
    if (!strncmp(&content[i], "backup_count=", 13))
      bkpn = &content[i + 13];
    else if (!strcmp(&content[i], "check_sram=1"))
      marked = true;
    i += strlen(&content[i]) + 1;
  }

  // Parse options.
  unsigned backup_num = 0;
  if (bkpn)
    backup_num = parseuint(bkpn);

  // Validate the filename! Should start with "/". Let the FatFS check it too.
  if (savefn[0] != '/')
    return ERR_SAVE_FLUSH_NOSENTINEL;

  // Do not touch the save file if the SRAM lost its data.
  if (marked && !check_sram_data()) {
    WRITE_LOG("SRAM contents lost, save file '%s' not written", savefn);
    write_rejected_sram();
    return ERR_SAVE_FLUSH_SRAMLOST;
  }

  char tmpfn[MAX_FN_LEN];
  uint8_t tail[SRAM_MARK_SIZE];
  strcpy(tmpfn, savefn);
  strcat(tmpfn, ".sav");
  if (marked)
    read_save_tail(tmpfn, tail);

  // Check if the save file exists and contains the same data.
  // Do not write nor rotate backups if the SRAM did not change!
  if (compare_save_sram(tmpfn, marked ? SRAM_MARK_OFFSET : SRAM_CHIP_SIZE))
    return 0;

  // Create the base dir (since in some cases like /SAVES/ it won't exist).
  create_basepath(savefn);

  // Use the rotate function to ensure we write this properly.
  if (!write_save_sram_rotate(savefn, backup_num))
    return ERR_SAVE_FLUSH_WRITEFAIL;

  if (marked)
    write_save_tail(tmpfn, tail);

  return 0;
}

static bool write_sentinel(const char *save_filename, unsigned backup_cnt, const char *options) {
  // Create the directory (just in case it doesn't exist)
  f_mkdir(SUPERFW_DIR);

  // Write filename along with backup count.
  char content[512];
  npf_snprintf(content, sizeof(content), "%s\nbackup_count=%u%s", save_filename, backup_cnt, options);

  FIL fd;
  if (FR_OK != f_open(&fd, PENDING_SAVE_FILEPATH, FA_WRITE | FA_CREATE_ALWAYS))
    return false;
  UINT wrbytes;
  FRESULT res = f_write(&fd, content, strlen(content), &wrbytes);
  f_close(&fd);

  return FR_OK == res && wrbytes == strlen(content);
}

// The mark is there before the sentinel file, that asks for it from the very beginning.
bool program_checked_sram_dump(const char *savefn) {
  char savetmpl[MAX_FN_LEN];
  strcpy(savetmpl, savefn);
  replace_extension(savetmpl, "");
  return write_sentinel(savetmpl, backup_sram_default, place_sram_mark() ? "\ncheck_sram=1" : "");
}

// Writes/Clears a sentinel file to indicate that SRAM must be dumped and
// stored during the next boot, to preserve the current game save storage.
// The file contains one or more lines: filename template (without .sav),
// options (ie. backup_count=N)
bool program_sram_dump(const char *save_filename, unsigned backup_cnt) {
  if (!save_filename) {
    if (check_file_exists(PENDING_SAVE_FILEPATH)) {
      if (FR_OK != f_unlink(PENDING_SAVE_FILEPATH))
        return false;
    }
    return true;
  }
  return write_sentinel(save_filename, backup_cnt, "");
}

// Erases the SRAM (using ones since it seems to be the most common mem type)
void erase_sram() {
  WRITE_LOG("Erasing SRAM");

  // Erase both 64KB banks (ensure we leave on bank 1, for write-enable)
  for (unsigned bankn = 0; bankn < 2; bankn++) {
    SRAM_MAP_BANK(bankn);
    for (unsigned i = 0; i < SRAM_BANK_SIZE; i++)
      SRAM_BASE_U8[i] = 0xFF;
  }
  set_supercard_mode(MAPPED_SDRAM, true, true);
}

bool file_is_contiguous(const char *fn, LBA_t *lba) {
  FIL fd;
  if (FR_OK != f_open(&fd, fn, FA_READ))
    return false;

  int iscont = 0;
  if (FR_OK != test_contiguous_file(&fd, &iscont))
    return false;

  if (iscont) {
    LBA_t lbaoff = fd.obj.fs->database + fd.obj.fs->csize * (fd.obj.sclust - 2);
    if (lba)
      *lba = lbaoff;
    WRITE_LOG("File '%s' is contiguous with LBA %u", fn, lbaoff);
  } else {
    WRITE_LOG("File '%s' is non-contiguous", fn);
  }

  f_close(&fd);
  return iscont;
}

// Checks whether a save file can be created again. The journal might not exist yet, and if the power
// fails the clusters of both the old and the new file are lost, but the next boot needs some.
static bool check_free_space() {
  FATFS *fs;
  DWORD free_clusters;
  if (FR_OK != f_getfree("", &free_clusters, &fs))
    return false;

  return free_clusters >= 4 * ((SRAM_CHIP_SIZE / 512 + fs->csize - 1) / fs->csize);
}

// Writes the SRAM to a new contiguous file, that replaces any existing one.
static bool write_save_sram_contiguous(const char *fn, unsigned size) {
  // Ensure the out path exists, create it!
  create_basepath(fn);
  make_writable(fn);

  FIL fd;
  if (FR_OK != f_open(&fd, fn, FA_WRITE | FA_CREATE_ALWAYS))
    return false;

  const bool ok = FR_OK == f_expand(&fd, size, 1) && write_sram(&fd, size);
  if (FR_OK == f_close(&fd) && ok)
    return true;

  f_unlink(fn);
  return false;
}

NOINLINE
unsigned prepare_sram_based_savegame(t_sram_load_policy loadp, t_sram_save_policy savep, const char *savefn) {
  WRITE_LOG("Preparing SRAM-based save game. LdPol: %d SvPol: %d Save file: '%s'", loadp, savep, savefn);

  // Clear the SRAM before loading any data (avoid random garbage!), unless in manual mode ofc.
  if (loadp != SaveLoadDisable)
    erase_sram();

  // Process the loading part first:
  if (loadp == SaveLoadSav) {
    if (!load_save_sram(savefn))
      return ERR_SAVE_BADSAVE;
  }

  // Now proceed to program / de-program the saving on reboot aspect.
  if (savep == SaveReboot) {
    // Program auto-save on reboot, write basename to the config file
    char savetmpl[MAX_FN_LEN];
    strcpy(savetmpl, savefn);
    replace_extension(savetmpl, "");
    if (!program_sram_dump(savetmpl, backup_sram_default))
      return ERR_SAVE_CANTWRITE;
  }
  else { /* Save disabled */
    if (!program_sram_dump(NULL, 0))   // Remove sentinel file, no save on reboot.
      return ERR_SAVE_CANTWRITE;
  }

  return 0;
}

NOINLINE
unsigned prepare_savegame(t_sram_load_policy loadp, t_sram_save_policy savep, EnumSavetype stype, t_dirsave_info *dsinfo, const char *savefn) {

  // Ensure the main superfw dir exists
  f_mkdir(SUPERFW_DIR);

  WRITE_LOG("Preparing save game. LdPol: %d SvPol: %d SavType: %d Uses DirSav: %d Save file: '%s'",
            loadp, savep, stype, dsinfo ? 1 : 0, savefn);

  // Branch on the two main saving modes: DirectSave and SRAM-based saving.
  if (savep == SaveDirect) {
    if (loadp == SaveLoadDisable)
      return ERR_SAVE_BADARG;         // This option is invalid, this should never happen.

    if (!program_sram_dump(NULL, 0))   // Remove sentinel file, no save on reboot!
      return ERR_SAVE_CANTWRITE;

    unsigned ssize = savetype_size(stype);
    dsinfo->save_size = ssize;

    // Proceed to perform a backup of the save file if necessary.
    char savetmpl[MAX_FN_LEN];
    strcpy(savetmpl, savefn);
    replace_extension(savetmpl, "");
    bool backup_ok = true;
    for (unsigned i = backup_sram_default; i >= 1; i--)
      backup_ok = backup_savefile(savetmpl, i);
    if (!backup_ok)
      return ERR_SAVE_CANTWRITE;

    // The save file must be contiguous (and big enough). Nothing is written if it already is,
    // otherwise create it again.
    FILINFO info;
    const bool found = loadp == SaveLoadSav && FR_OK == f_stat(savefn, &info);
    if (!found || info.fsize < ssize || !file_is_contiguous(savefn, NULL)) {
      erase_sram();
      if (loadp == SaveLoadSav && !load_save_sram(savefn))
        return ERR_SAVE_BADSAVE;

      // Use the journal if there is some data to keep. It also puts the file back if there is not
      // enough contiguous space.
      const unsigned nsize = found ? MAX(ssize, MIN(info.fsize, SRAM_CHIP_SIZE)) : ssize;
      if (found && (!check_free_space() || !write_journal(savetmpl, nsize, 0)))
        return ERR_SAVE_CANTWRITE;

      const bool ok = write_save_sram_contiguous(savefn, nsize);
      if (!finish_save_journal() || !ok)
        return ERR_SAVE_CANTWRITE;
    }

    // Clear SRAM (since config bits are also stored there)
    erase_sram();

    // For EEPROM based DirSave we only flush, so the save needs to be loaded
    if (stype == SaveTypeEEPROM4K || stype == SaveTypeEEPROM64K) {
      // Proceed to load the current save, to SRAM. Or clear it all if necessary.
      if (loadp == SaveLoadSav) {
        if (!load_save_sram(savefn))
          return ERR_SAVE_BADSAVE;
      }
    }

    // Proceed with the saving magic. Validate that the file is contiguous to ensure
    // we do not bork the FAT partition (even tho we know it is!). Calculate the LBA
    // and return it along with the save size.
    LBA_t lba;
    if (!file_is_contiguous(savefn, &lba))
      return ERR_SAVE_CANTALLOC;

    dsinfo->sector_lba = lba;
  } else {
    // SRAM-based (on reboot/manual) saving!
    return prepare_sram_based_savegame(loadp, savep, savefn);
  }

  return 0;
}

