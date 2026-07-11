/*
 * ABStorageTest - power-loss-safe A/B storage unit tests.
 *
 * Exercises AP_PageEEPROM_AB against a RAM-backed fake flash, including:
 *   1. First-boot format
 *   2. Normal write-commit-reload cycle
 *   3. Power cut during WRITING  (inactive bank partially written)
 *   4. Power cut during COMMITTING (metadata write corrupted)
 *   5. Newest metadata slot (slot 1) wins over the older one
 *   6. Bank CRC mismatch falls back to the other bank
 *   7. Dirty tracking across multiple pages
 *   8. A failed write is retried; repeated failures stop the storage
 *   9. Rotation across regions keeps the data, over many commits and reboots
 *  10. Power cut while copying to the next region (WRITING)
 *  11. Power cut while committing in the next region (metadata write corrupted)
 *  12. Newest record in the next region fails its CRC: fall back to the old region
 *  13. Recovery status: none after a normal boot, older copy after a CRC
 *      fallback, reformatted when no bank is usable
 *  14. A reformat starts above the records left in other regions, so they
 *      cannot win at the next boot
 *  15. A page that did not program correctly is written again before the
 *      commit; a page that keeps failing halts the storage
 *  16. An unreadable record fails init(), and nothing is written over it
 *  17. A steady stream of edits is still saved
 *  18. An unreadable bank fails init(), and no older bank is loaded or
 *      copied over it
 *  19. A flush commits a pending edit without waiting for the settle period
 *  20. A page that did not program is caught when written, even if it is
 *      edited again before the commit
 *  21. A record with valid magic but a torn tail, or another region's
 *      record, is rejected and the previous commit loads
 *
 * Build: ./waf configure --board sitl
 *        ./waf --targets examples/ABStorageTest
 * Run:   ./build/sitl/examples/ABStorageTest
 * A failure panics; on success the test idles.
 */

#include <AP_HAL/AP_HAL.h>
#include <AP_PageEEPROM_AB/AP_PageEEPROM_AB.h>
#include <AP_Math/crc.h>
#include <stdio.h>
#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_PAGEEEPROM_AB_ENABLED

// ---------------------------------------------------------------------------
// fake flash: three regions of REGION_PAGES pages. Tests that do not pass the
// size to init() use region 0 only.
// ---------------------------------------------------------------------------
static const uint32_t FAKE_REGIONS = 3;
static const uint32_t FAKE_SIZE    = FAKE_REGIONS * AP_PageEEPROM_AB::REGION_SIZE;

class ABStorageTest : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop()  override;

private:
    uint8_t       fake_flash[FAKE_SIZE];
    uint8_t       buf[HAL_STORAGE_SIZE];
    uint8_t       shadow[HAL_STORAGE_SIZE];
    HAL_Semaphore sem;

    // chip size passed to init(); 0 keeps a single region
    uint32_t chip_size;

    // when true, meta-page writes are silently corrupted (power-cut simulation)
    bool corrupt_meta_writes;
    // data/record writes that report failure, counting down (255: all)
    uint8_t fail_data_writes;
    uint8_t fail_meta_writes;
    // record writes that report success without programming, counting down
    uint8_t ignore_meta_writes;
    // number of following non-meta writes that report success but store a
    // flipped byte (page that did not program correctly)
    uint8_t bad_data_writes;
    // offset within the write of the byte a bad write flips
    uint16_t bad_write_byte;
    // when true, reads of any meta page fail (unreadable record)
    bool fail_meta_reads;
    // reads starting at this offset fail; UINT32_MAX for none
    uint32_t fail_read_at;
    // when true, whole-bank reads fail
    bool fail_bank_reads;

    bool fake_read(uint32_t offset, uint8_t *data, uint32_t size);
    bool fake_write(uint32_t offset, const uint8_t *data, uint32_t size);

    AP_PageEEPROM_AB ab{buf, sem,
        FUNCTOR_BIND_MEMBER(&ABStorageTest::fake_read,  bool, uint32_t, uint8_t *,       uint32_t),
        FUNCTOR_BIND_MEMBER(&ABStorageTest::fake_write, bool, uint32_t, const uint8_t *, uint32_t)};

    void erase_flash();

    // drain the state machine to AB_IDLE (at most 200 ticks)
    void run_to_idle();

    // tick n times, stopping only on a fault; unlike run_to_idle() this goes
    // on past an AB_IDLE reached without a commit
    void run_ticks(uint16_t n);

    // reinitialise after a simulated reboot; clears buf so stale RAM can't mask failures
    void reboot();

    void test_first_boot();
    void test_normal_cycle();
    void test_powercut_writing();
    void test_powercut_committing();
    void test_slot1_wins();
    void test_bank_crc_fallback();
    void test_multipage_dirty();
    void test_write_fault();
    void test_rotation_cycle();
    void test_powercut_rotation_writing();
    void test_powercut_rotation_committing();
    void test_rotation_crc_fallback();
    void test_recovery_status();
    void test_reformat_above_old_records();
    void test_readback_mismatch();
    void test_meta_read_error();
    void test_steady_edits();
    void test_bank_read_error();
    void test_flush();
    void test_bad_page_edited_again();
    void test_torn_record();
    void test_edit_during_save();

    static bool is_meta_offset(uint32_t offset);

    // enable rotation every 4 commits across the fake regions
    void rotation_on();
    void rotation_off();
    // commit the same change twice-over so the store sits at seq=3 in region 0,
    // one commit before the first rotation
    void commit_baseline(uint16_t off, const uint8_t *v1, const uint8_t *v2, uint32_t len);

    void pass(const char *name);
    void fail(const char *name, const char *reason);
};

// ---------------------------------------------------------------------------

bool ABStorageTest::is_meta_offset(uint32_t offset)
{
    uint32_t in_region = offset % AP_PageEEPROM_AB::REGION_SIZE;
    return in_region >= (uint32_t)AP_PageEEPROM_AB::META_PAGE_0 * AP_PageEEPROM_AB::PAGE_BYTES;
}

bool ABStorageTest::fake_read(uint32_t offset, uint8_t *data, uint32_t size)
{
    if (offset + size > FAKE_SIZE) {
        return false;
    }
    if ((fail_meta_reads && is_meta_offset(offset)) || offset == fail_read_at ||
        (fail_bank_reads && size == HAL_STORAGE_SIZE)) {
        return false;
    }
    memcpy(data, &fake_flash[offset], size);
    return true;
}

bool ABStorageTest::fake_write(uint32_t offset, const uint8_t *data, uint32_t size)
{
    if (offset + size > FAKE_SIZE) {
        return false;
    }
    // simulate power loss during metadata PGWR: write garbage instead of the real record
    bool is_meta = is_meta_offset(offset);
    if (corrupt_meta_writes && is_meta) {
        memset(&fake_flash[offset], 0xA5, size);
        return true;
    }
    if (is_meta ? fail_meta_writes > 0 : fail_data_writes > 0) {
        uint8_t &n = is_meta ? fail_meta_writes : fail_data_writes;
        if (n != 255) {
            n--;
        }
        return false;
    }
    if (is_meta && ignore_meta_writes > 0) {
        ignore_meta_writes--;
        return true;
    }
    memcpy(&fake_flash[offset], data, size);
    if (bad_data_writes > 0 && !is_meta) {
        // the device reports success but the page holds something else
        bad_data_writes--;
        fake_flash[offset + bad_write_byte] ^= 0xFF;
    }
    return true;
}

void ABStorageTest::erase_flash()
{
    memset(fake_flash, 0xFF, sizeof(fake_flash));
}

void ABStorageTest::run_to_idle()
{
    for (int i = 0; i < 200; i++) {
        ab.timer_tick();
        if (ab.idle()) {
            return;
        }
        if (ab.fault()) {
            return;
        }
    }
}

void ABStorageTest::run_ticks(uint16_t n)
{
    for (uint16_t i = 0; i < n; i++) {
        ab.timer_tick();
        if (ab.fault()) {
            return;
        }
    }
}

void ABStorageTest::reboot()
{
    memset(buf, 0, sizeof(buf));
    ab.init(chip_size);
}

void ABStorageTest::pass(const char *name)
{
    ::printf("  PASS: %s\n", name);
}

void ABStorageTest::fail(const char *name, const char *reason)
{
    ::printf("  FAIL: %s - %s\n", name, reason);
    AP_HAL::panic("FAIL: %s - %s", name, reason);
}

// ---------------------------------------------------------------------------
// Test 1: first-boot formats Bank A with all-zero content and writes meta
// slot 1 (seq=1), so that the commit of seq=2 goes to the other slot
// ---------------------------------------------------------------------------
void ABStorageTest::test_first_boot()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    // meta slot 1 should be valid with seq=1, active_bank=0
    struct PACKED { uint8_t magic[4]; uint8_t ver; uint8_t bank; uint16_t pad;
                    uint32_t seq; uint32_t bank_crc; uint32_t rec_crc; } meta;
    uint32_t meta1_off = (uint32_t)(AP_PageEEPROM_AB::META_PAGE_0 + 1) * AP_PageEEPROM_AB::PAGE_BYTES;
    memcpy(&meta, &fake_flash[meta1_off], sizeof(meta));

    if (memcmp(meta.magic, "ABPE", 4) != 0) {
        fail("first_boot", "bad magic in slot 1");
    }
    if (meta.ver != 1) {
        fail("first_boot", "wrong version");
    }
    if (meta.bank != 0) {
        fail("first_boot", "expected active_bank=0");
    }
    if (meta.seq != 1) {
        fail("first_boot", "expected seq=1");
    }

    // buf should be all zeros
    for (uint32_t i = 0; i < sizeof(buf); i++) {
        if (buf[i] != 0) {
            fail("first_boot", "buf not zeroed after first boot");
        }
    }

    pass("first_boot");
}

// ---------------------------------------------------------------------------
// Test 2: dirty some bytes, commit, reboot, verify data survived
// ---------------------------------------------------------------------------
void ABStorageTest::test_normal_cycle()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    // write a known pattern into buf and mark it dirty
    const uint16_t test_off = 42;
    const uint8_t  pattern[] = {0xDE, 0xAD, 0xBE, 0xEF};
    memcpy(&buf[test_off], pattern, sizeof(pattern));
    ab.mark_dirty(test_off, sizeof(pattern));

    run_to_idle();

    if (ab.fault()) {
        fail("normal_cycle", "fault after first commit");
    }

    // simulate reboot: clear RAM, reload from flash
    reboot();

    if (memcmp(&buf[test_off], pattern, sizeof(pattern)) != 0) {
        fail("normal_cycle", "data not recovered after reboot");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("normal_cycle", "recovery reported after a normal boot");
    }

    pass("normal_cycle");
}

// ---------------------------------------------------------------------------
// Test 3: power cut mid-WRITING - inactive bank partially written, prior data survives
// ---------------------------------------------------------------------------
void ABStorageTest::test_powercut_writing()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    // commit a baseline so we have a valid Bank B to fall back to
    const uint16_t test_off = 100;
    const uint8_t  baseline[] = {0x11, 0x22, 0x33, 0x44};
    memcpy(&buf[test_off], baseline, sizeof(baseline));
    ab.mark_dirty(test_off, sizeof(baseline));
    run_to_idle();   // commits Bank B, seq=2

    // now dirty new data and start a new cycle toward Bank A
    const uint8_t newer[] = {0x55, 0x66, 0x77, 0x88};
    memcpy(&buf[test_off], newer, sizeof(newer));
    ab.mark_dirty(test_off, sizeof(newer));

    // cut after the page is written, before the record
    for (int i = 0; i < 3; i++) {
        ab.timer_tick();
    }

    // "power cut": stop here and reboot
    reboot();

    // must recover the baseline (Bank B, seq=2), not the partial newer write
    if (memcmp(&buf[test_off], baseline, sizeof(baseline)) != 0) {
        fail("powercut_writing", "partial write data appeared after reboot - prior bank not recovered");
    }

    pass("powercut_writing");
}

// ---------------------------------------------------------------------------
// Test 4: power cut during COMMITTING - metadata write corrupted, prior bank survives
// ---------------------------------------------------------------------------
void ABStorageTest::test_powercut_committing()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    // commit a baseline to Bank B (seq=2)
    const uint16_t test_off = 200;
    const uint8_t  baseline[] = {0xAA, 0xBB, 0xCC, 0xDD};
    memcpy(&buf[test_off], baseline, sizeof(baseline));
    ab.mark_dirty(test_off, sizeof(baseline));
    run_to_idle();  // seq=2, active_bank=1

    // dirty new data, then corrupt the metadata write during COMMITTING
    const uint8_t newer[] = {0xFF, 0xEE, 0xDD, 0xCC};
    memcpy(&buf[test_off], newer, sizeof(newer));
    ab.mark_dirty(test_off, sizeof(newer));

    corrupt_meta_writes = true;
    run_to_idle();  // WRITING completes OK; COMMITTING writes garbage to meta slot
    corrupt_meta_writes = false;

    // reboot: corrupted meta slot loses, prior seq=2 (Bank B) wins
    reboot();

    if (memcmp(&buf[test_off], baseline, sizeof(baseline)) != 0) {
        fail("powercut_committing", "corrupted commit was accepted - prior bank not recovered");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("powercut_committing", "a cut commit was reported as a recovery");
    }

    pass("powercut_committing");
}

// ---------------------------------------------------------------------------
// Test 5: two full commits - second commit goes to slot 1 (seq=3, Bank A).
// Reboot must pick slot 1 over slot 0, exercising the seq-comparison branch.
// ---------------------------------------------------------------------------
void ABStorageTest::test_slot1_wins()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);   // first boot: slot 1 = seq=1, Bank A

    // commit 1: slot 0 gets seq=2, Bank B
    const uint16_t test_off = 300;
    const uint8_t  v1[] = {0x01, 0x02, 0x03, 0x04};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2 -> slot (1+1)%2 = 0, active=Bank B

    // commit 2: slot 1 gets seq=3, Bank A
    const uint8_t  v2[] = {0x05, 0x06, 0x07, 0x08};
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3 -> slot (2+1)%2 = 1, active=Bank A

    if (ab.fault()) {
        fail("slot1_wins", "fault after second commit");
    }

    // reboot: slot 1 (seq=3) must beat slot 0 (seq=2)
    reboot();

    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("slot1_wins", "slot 1 (higher seq) was not selected on reboot");
    }

    pass("slot1_wins");
}

// ---------------------------------------------------------------------------
// Test 6: active bank data corrupted after commit - init() falls back to the
// previous bank via the bank_crc mismatch path.
// ---------------------------------------------------------------------------
void ABStorageTest::test_bank_crc_fallback()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);   // first boot: Bank A, seq=1

    // commit 1: Bank B, seq=2
    const uint16_t test_off = 400;
    const uint8_t  v1[] = {0xAB, 0xCD, 0xEF, 0x01};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2, active=Bank B

    // commit 2: Bank A, seq=3 (slot 1)
    const uint8_t  v2[] = {0x02, 0x03, 0x04, 0x05};
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3, active=Bank A

    // corrupt one byte in the middle of active Bank A so its CRC fails
    // Bank A occupies offset 0 .. BANK_SIZE-1
    fake_flash[256] ^= 0xFF;

    // reboot: slot 1 (seq=3, Bank A) is tried first; CRC fails; slot 0 (seq=2, Bank B)
    // is the fallback - buf must contain v1
    reboot();

    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0) {
        fail("bank_crc_fallback", "did not fall back to prior bank after CRC mismatch");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_OLDER_COPY) {
        fail("bank_crc_fallback", "fallback not reported");
    }

    pass("bank_crc_fallback");
}

// ---------------------------------------------------------------------------
// Test 7: dirty range spanning a page boundary - both pages must survive reload.
// Tests the mark_dirty formula: end_page = (loc + length - 1) / PAGE_BYTES.
// ---------------------------------------------------------------------------
void ABStorageTest::test_multipage_dirty()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    // write 4 bytes straddling the boundary between page 0 and page 1
    // (byte 511 is last byte of page 0, byte 512 is first byte of page 1)
    const uint16_t test_off = AP_PageEEPROM_AB::PAGE_BYTES - 2;  // 510
    const uint8_t  pattern[] = {0x11, 0x22, 0x33, 0x44};        // spans pages 0 and 1
    memcpy(&buf[test_off], pattern, sizeof(pattern));
    ab.mark_dirty(test_off, sizeof(pattern));

    run_to_idle();

    if (ab.fault()) {
        fail("multipage_dirty", "fault during commit");
    }

    reboot();

    if (memcmp(&buf[test_off], pattern, sizeof(pattern)) != 0) {
        fail("multipage_dirty", "cross-page-boundary data not recovered after reboot");
    }

    pass("multipage_dirty");
}

// ---------------------------------------------------------------------------
// Test 8: a failed write is retried; one that keeps failing stops the
// storage (healthy() false, later ticks do nothing) without touching the
// committed copy. The same for the format.
// ---------------------------------------------------------------------------
void ABStorageTest::test_write_fault()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    run_to_idle();   // finish the post-format copy to Bank B

    const uint16_t test_off = 100;
    const uint8_t  v1[] = {0xCA, 0xFE};
    const uint8_t  v2[] = {0xBE, 0xEF};

    // one failed page write and one failed record write: both retried
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    fail_data_writes = 1;
    fail_meta_writes = 1;
    run_ticks(200);
    if (ab.fault() || !ab.synced()) {
        fail("write_fault", "a single failed write was not retried");
    }
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0) {
        fail("write_fault", "retried save lost");
    }

    // a record write the chip ignores is caught by its read-back and retried
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    ignore_meta_writes = 1;
    run_ticks(200);
    reboot();
    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("write_fault", "ignored record write reported as committed");
    }
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_ticks(200);

    // every write fails: the storage stops, the committed copy stays
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    fail_data_writes = 255;
    run_ticks(200);
    if (!ab.fault() || ab.healthy()) {
        fail("write_fault", "repeated write failures did not stop the storage");
    }
    run_ticks(10);
    fail_data_writes = 0;
    if (!ab.fault()) {
        fail("write_fault", "AB_FAULT did not persist across timer_tick() calls");
    }
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0) {
        fail("write_fault", "committed copy changed by failed writes");
    }

    // a format write that fails once is retried; one that always fails
    // makes init() return false instead of panicking
    erase_flash();
    fail_data_writes = 1;
    if (!ab.init(chip_size)) {
        fail("write_fault", "a single failed format write was not retried");
    }
    erase_flash();
    fail_data_writes = 255;
    if (ab.init(chip_size)) {
        fail("write_fault", "init() succeeded with a format that never writes");
    }
    fail_data_writes = 0;

    // a format that did not program past the driver's 32-byte check is
    // written again; one that never programs fails init()
    erase_flash();
    bad_data_writes = 1;
    bad_write_byte = 100;
    if (!ab.init(chip_size) || fake_flash[100] != 0) {
        fail("write_fault", "bad format write not written again");
    }
    erase_flash();
    bad_data_writes = 255;
    if (ab.init(chip_size)) {
        fail("write_fault", "init() succeeded with a format that never programs");
    }
    bad_data_writes = 0;
    bad_write_byte = 0;

    pass("write_fault");
}

// ---------------------------------------------------------------------------
// Rotation tests: three regions, a new one every 4 commits. After the first
// boot (seq=1) commits 2 and 3 stay in region 0, commit 4 moves to region 1,
// commit 8 to region 2 and commit 12 back to region 0.
// ---------------------------------------------------------------------------
void ABStorageTest::rotation_on()
{
    chip_size = FAKE_SIZE;
    ab.set_rotate_commits(4);
}

void ABStorageTest::rotation_off()
{
    chip_size = 0;
    ab.set_rotate_commits(1024);
}

void ABStorageTest::commit_baseline(uint16_t off, const uint8_t *v1, const uint8_t *v2, uint32_t len)
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    memcpy(&buf[off], v1, len);
    ab.mark_dirty(off, len);
    run_to_idle();   // seq=2, Bank B

    memcpy(&buf[off], v2, len);
    ab.mark_dirty(off, len);
    run_to_idle();   // seq=3, Bank A
}

// ---------------------------------------------------------------------------
// Test 9: 30 commits touching different pages, with reboots; every region is
// used and the data always comes back.
// ---------------------------------------------------------------------------
void ABStorageTest::test_rotation_cycle()
{
    rotation_on();
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    memset(shadow, 0, sizeof(shadow));

    uint8_t visited = 1u << ab.region();
    for (uint32_t i = 1; i <= 30; i++) {
        uint16_t off = (uint16_t)((i * 1237U) % (sizeof(buf) - 4));
        for (uint8_t j = 0; j < 4; j++) {
            buf[off + j] = shadow[off + j] = (uint8_t)(i + j);
        }
        ab.mark_dirty(off, 4);
        run_to_idle();
        if (ab.fault()) {
            fail("rotation_cycle", "fault during commit");
        }
        visited |= 1u << ab.region();

        if (i % 3 == 0) {
            reboot();
            if (memcmp(buf, shadow, sizeof(buf)) != 0) {
                fail("rotation_cycle", "data lost after reboot");
            }
        }
    }

    if (visited != (1u << FAKE_REGIONS) - 1) {
        fail("rotation_cycle", "not every region was used");
    }

    rotation_off();
    pass("rotation_cycle");
}

// ---------------------------------------------------------------------------
// Test 10: power cut while the store is being copied to the next region
// ---------------------------------------------------------------------------
void ABStorageTest::test_powercut_rotation_writing()
{
    rotation_on();
    const uint16_t test_off = 100;
    const uint8_t  v1[] = {0x11, 0x22, 0x33, 0x44};
    const uint8_t  v2[] = {0x55, 0x66, 0x77, 0x88};
    const uint8_t  v3[] = {0x99, 0xAA, 0xBB, 0xCC};
    commit_baseline(test_off, v1, v2, sizeof(v1));

    // the next commit rotates; stop after a few pages of the copy
    memcpy(&buf[test_off], v3, sizeof(v3));
    ab.mark_dirty(test_off, sizeof(v3));
    for (int i = 0; i < 6; i++) {
        ab.timer_tick();
    }

    reboot();

    if (ab.region() != 0 || memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("powercut_rotation_writing", "old region not recovered");
    }

    rotation_off();
    pass("powercut_rotation_writing");
}

// ---------------------------------------------------------------------------
// Test 11: the first record in the next region is corrupted
// ---------------------------------------------------------------------------
void ABStorageTest::test_powercut_rotation_committing()
{
    rotation_on();
    const uint16_t test_off = 200;
    const uint8_t  v1[] = {0xAA, 0xBB, 0xCC, 0xDD};
    const uint8_t  v2[] = {0xFF, 0xEE, 0xDD, 0xCC};
    const uint8_t  v3[] = {0x01, 0x02, 0x03, 0x04};
    commit_baseline(test_off, v1, v2, sizeof(v1));

    memcpy(&buf[test_off], v3, sizeof(v3));
    ab.mark_dirty(test_off, sizeof(v3));
    corrupt_meta_writes = true;
    run_to_idle();   // copy completes, record written as garbage
    corrupt_meta_writes = false;

    reboot();

    if (ab.region() != 0 || memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("powercut_rotation_committing", "corrupted rotation record was accepted");
    }

    rotation_off();
    pass("powercut_rotation_committing");
}

// ---------------------------------------------------------------------------
// Test 12: rotation completed, then its bank is damaged: boot falls back to
// the last commit in the previous region
// ---------------------------------------------------------------------------
void ABStorageTest::test_rotation_crc_fallback()
{
    rotation_on();
    const uint16_t test_off = 300;
    const uint8_t  v1[] = {0x01, 0x02, 0x03, 0x04};
    const uint8_t  v2[] = {0x05, 0x06, 0x07, 0x08};
    const uint8_t  v3[] = {0x09, 0x0A, 0x0B, 0x0C};
    commit_baseline(test_off, v1, v2, sizeof(v1));

    memcpy(&buf[test_off], v3, sizeof(v3));
    ab.mark_dirty(test_off, sizeof(v3));
    run_to_idle();   // seq=4, region 1, Bank A

    if (ab.region() != 1) {
        fail("rotation_crc_fallback", "store did not move to region 1");
    }

    fake_flash[AP_PageEEPROM_AB::REGION_SIZE + 256] ^= 0xFF;

    reboot();

    if (ab.region() != 0 || memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("rotation_crc_fallback", "did not fall back to the previous region");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_OLDER_COPY) {
        fail("rotation_crc_fallback", "fallback not reported");
    }

    rotation_off();
    pass("rotation_crc_fallback");
}

// ---------------------------------------------------------------------------
// Test 13: recovery status. A first boot is not a recovery, a CRC fallback is
// reported as an older copy, and records without a usable bank are reported
// as a reformat.
// ---------------------------------------------------------------------------
void ABStorageTest::test_recovery_status()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("recovery_status", "first boot reported as a recovery");
    }

    const uint16_t test_off = 64;
    const uint8_t  v1[] = {0x10, 0x20, 0x30, 0x40};
    const uint8_t  v2[] = {0x50, 0x60, 0x70, 0x80};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2, Bank B
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3, Bank A

    // damage both banks: records are valid but nothing can be loaded
    fake_flash[256] ^= 0xFF;
    fake_flash[HAL_STORAGE_SIZE + 256] ^= 0xFF;
    reboot();

    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_REFORMATTED) {
        fail("recovery_status", "reformat not reported");
    }
    for (uint32_t i = 0; i < sizeof(buf); i++) {
        if (buf[i] != 0) {
            fail("recovery_status", "buf not zeroed after reformat");
        }
    }

    // no valid record but a slot that is not erased: a reset, not a first boot
    erase_flash();
    const uint32_t meta0_off = (uint32_t)AP_PageEEPROM_AB::META_PAGE_0 * AP_PageEEPROM_AB::PAGE_BYTES;
    fake_flash[meta0_off + 5] = 0x00;
    reboot();
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_REFORMATTED) {
        fail("recovery_status", "reset over invalid records not reported");
    }

    pass("recovery_status");
}

// ---------------------------------------------------------------------------
// Test 14: both newest banks (region 1) are damaged while region 0 still holds
// older records with intact banks. The reformat must start above those
// records, or they would win at the next boot and bring back old data.
// ---------------------------------------------------------------------------
void ABStorageTest::test_reformat_above_old_records()
{
    rotation_on();
    const uint16_t test_off = 600;
    const uint8_t  v1[] = {0x21, 0x22, 0x23, 0x24};
    const uint8_t  v2[] = {0x31, 0x32, 0x33, 0x34};
    const uint8_t  v3[] = {0x41, 0x42, 0x43, 0x44};
    const uint8_t  v4[] = {0x51, 0x52, 0x53, 0x54};
    const uint8_t  v5[] = {0x61, 0x62, 0x63, 0x64};
    commit_baseline(test_off, v1, v2, sizeof(v1));   // region 0: seq=2 Bank B, seq=3 Bank A

    memcpy(&buf[test_off], v3, sizeof(v3));
    ab.mark_dirty(test_off, sizeof(v3));
    run_to_idle();   // seq=4, region 1, Bank A
    memcpy(&buf[test_off], v4, sizeof(v4));
    ab.mark_dirty(test_off, sizeof(v4));
    run_to_idle();   // seq=5, region 1, Bank B
    if (ab.region() != 1) {
        fail("reformat_above_old_records", "store did not move to region 1");
    }

    // damage both banks of region 1
    fake_flash[AP_PageEEPROM_AB::REGION_SIZE + 256] ^= 0xFF;
    fake_flash[AP_PageEEPROM_AB::REGION_SIZE + HAL_STORAGE_SIZE + 256] ^= 0xFF;
    reboot();
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_REFORMATTED) {
        fail("reformat_above_old_records", "reformat not reported");
    }

    // the reformatted store must win over region 0 at the next boot
    reboot();
    const uint8_t zero[sizeof(v1)] = {};
    if (memcmp(&buf[test_off], zero, sizeof(zero)) != 0) {
        fail("reformat_above_old_records", "old record outranked the reformatted store");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("reformat_above_old_records", "recovery reported after the reformat was opened");
    }

    // and the store carries on normally from there
    memcpy(&buf[test_off], v5, sizeof(v5));
    ab.mark_dirty(test_off, sizeof(v5));
    run_to_idle();
    reboot();
    if (memcmp(&buf[test_off], v5, sizeof(v5)) != 0) {
        fail("reformat_above_old_records", "data lost after the reformat");
    }

    rotation_off();
    pass("reformat_above_old_records");
}

// ---------------------------------------------------------------------------
// Test 15: the device reports a successful write but the page holds other
// data. The readback must catch it and write the page again before the
// commit; a page that keeps failing must halt the storage.
// ---------------------------------------------------------------------------
void ABStorageTest::test_readback_mismatch()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    const uint16_t test_off = 700;
    const uint8_t  v1[] = {0x71, 0x72, 0x73, 0x74};
    const uint8_t  v2[] = {0x81, 0x82, 0x83, 0x84};

    // one bad write: rewritten, then committed
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    bad_data_writes = 1;
    run_ticks(200);
    if (ab.fault() || !ab.idle()) {
        fail("readback_mismatch", "single bad write was not recovered");
    }
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0) {
        fail("readback_mismatch", "data lost after a rewritten page");
    }
    if (ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("readback_mismatch", "a bad page was committed");
    }

    // every write bad: storage halts without committing
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    bad_data_writes = 255;
    run_ticks(400);   // three attempts at the first page
    bad_data_writes = 0;
    if (!ab.fault()) {
        fail("readback_mismatch", "repeated bad writes did not halt the storage");
    }
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0 ||
        ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("readback_mismatch", "a bad bank was committed");
    }

    pass("readback_mismatch");
}

// ---------------------------------------------------------------------------
// Test 16: an unreadable record fails init() even when another record is
// readable, since it may be the newest. Nothing is written over it.
// ---------------------------------------------------------------------------
void ABStorageTest::test_meta_read_error()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    const uint16_t test_off = 800;
    const uint8_t  v1[] = {0x91, 0x92, 0x93, 0x94};
    const uint8_t  v2[] = {0xA1, 0xA2, 0xA3, 0xA4};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2, slot 0, Bank B
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3, slot 1, Bank A

    // the newest record (slot 1) cannot be read: init fails
    fail_read_at = (uint32_t)(AP_PageEEPROM_AB::META_PAGE_0 + 1) * AP_PageEEPROM_AB::PAGE_BYTES;
    memset(buf, 0, sizeof(buf));
    if (ab.init(chip_size)) {
        fail("meta_read_error", "init succeeded with an unreadable record");
    }
    fail_read_at = UINT32_MAX;

    // once readable again the newest store loads
    reboot();
    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0 ||
        ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("meta_read_error", "newest store not loaded after the read error");
    }

    // no record can be read: init fails and Bank A is left as it was
    reboot();   // back to seq=3, Bank A holds v2
    fail_meta_reads = true;
    memset(buf, 0, sizeof(buf));
    const bool ok = ab.init(chip_size);
    fail_meta_reads = false;
    if (ok) {
        fail("meta_read_error", "init succeeded with no readable record");
    }
    if (memcmp(&fake_flash[test_off], v2, sizeof(v2)) != 0) {
        fail("meta_read_error", "storage was formatted over unreadable records");
    }

    pass("meta_read_error");
}

// ---------------------------------------------------------------------------
// Test 17: edits arriving faster than the settle period are still saved
// ---------------------------------------------------------------------------
void ABStorageTest::test_steady_edits()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    ab.set_settle_ms(100);

    // one edit every 10 ms: the settle period never runs out
    const uint16_t off = 7;
    for (uint8_t i = 1; i <= 60 + AP_PageEEPROM_AB::BANK_PAGES; i++) {
        {
            WITH_SEMAPHORE(sem);
            buf[off] = i;
            ab.mark_dirty(off, 1);
        }
        ab.timer_tick();
        hal.scheduler->delay(10);
    }
    ab.set_settle_ms(0);

    // power cut: whatever was committed during the stream must be there
    reboot();
    if (buf[off] == 0) {
        fail("steady_edits", "nothing was saved while edits kept arriving");
    }

    pass("steady_edits");
}

// ---------------------------------------------------------------------------
// Test 18: an unreadable bank fails init() instead of loading the older bank,
// which would later be copied over it
// ---------------------------------------------------------------------------
void ABStorageTest::test_bank_read_error()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    const uint16_t test_off = 900;
    const uint8_t  v1[] = {0xB1, 0xB2, 0xB3, 0xB4};
    const uint8_t  v2[] = {0xC1, 0xC2, 0xC3, 0xC4};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2, Bank B
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3, Bank A

    // the newest bank (A) cannot be read: init fails
    fail_read_at = 0;
    memset(buf, 0, sizeof(buf));
    if (ab.init(chip_size)) {
        fail("bank_read_error", "init succeeded with an unreadable bank");
    }
    fail_read_at = UINT32_MAX;

    // once readable again the newest store loads
    reboot();
    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0 ||
        ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("bank_read_error", "newest store not loaded after the read error");
    }

    // no bank can be read: init fails and nothing is formatted
    erase_flash();
    ab.init(chip_size);
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();
    fail_bank_reads = true;
    memset(buf, 0, sizeof(buf));
    const bool ok = ab.init(chip_size);
    fail_bank_reads = false;
    if (ok) {
        fail("bank_read_error", "init succeeded with no readable bank");
    }
    reboot();
    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("bank_read_error", "storage was formatted over unreadable banks");
    }

    pass("bank_read_error");
}

// ---------------------------------------------------------------------------
// Test 19: a flush (as before a reboot) commits without the settle wait
// ---------------------------------------------------------------------------
void ABStorageTest::test_flush()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    run_to_idle();   // finish the post-format copy to Bank B
    ab.set_settle_ms(10000);

    const uint16_t test_off = 1000;
    const uint8_t  pattern[] = {0xF1, 0xF2, 0xF3};
    memcpy(&buf[test_off], pattern, sizeof(pattern));
    ab.mark_dirty(test_off, sizeof(pattern));
    if (ab.synced()) {
        fail("flush", "synced with an edit pending");
    }

    ab.request_flush();
    for (uint16_t i = 0; i < 200 && !ab.synced() && !ab.fault(); i++) {
        ab.timer_tick();
    }
    ab.set_settle_ms(0);
    if (!ab.synced()) {
        fail("flush", "edit not committed after a flush");
    }

    // power cut right after the flush
    reboot();
    if (memcmp(&buf[test_off], pattern, sizeof(pattern)) != 0) {
        fail("flush", "flushed edit lost");
    }

    pass("flush");
}

// ---------------------------------------------------------------------------
// Test 20: a page that did not program past the driver's 32-byte check, and
// is edited again before the commit, must not be committed
// ---------------------------------------------------------------------------
void ABStorageTest::test_bad_page_edited_again()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    run_to_idle();   // finish the post-format copy to Bank B

    const uint16_t page_off = 2 * AP_PageEEPROM_AB::PAGE_BYTES;
    buf[page_off + 100] = 0x5A;
    ab.mark_dirty(page_off + 100, 1);
    bad_data_writes = 1;
    bad_write_byte = 100;
    ab.timer_tick();   // IDLE -> WRITING
    ab.timer_tick();   // page 2 written with byte 100 wrong

    // edit the same page before the commit
    buf[page_off + 10] = 0x11;
    ab.mark_dirty(page_off + 10, 1);
    run_to_idle();
    bad_write_byte = 0;
    if (ab.fault()) {
        fail("bad_page_edited_again", "single bad write halted the storage");
    }

    // power cut right after the commit
    reboot();
    if (buf[page_off + 100] != 0x5A) {
        fail("bad_page_edited_again", "a page that did not program was committed");
    }

    pass("bad_page_edited_again");
}

// ---------------------------------------------------------------------------
// Test 21: records that pass the magic check but not the CRC or region check
// ---------------------------------------------------------------------------
void ABStorageTest::test_torn_record()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);

    const uint16_t test_off = 1200;
    const uint8_t  v1[] = {0xD1, 0xD2, 0xD3, 0xD4};
    const uint8_t  v2[] = {0xE1, 0xE2, 0xE3, 0xE4};
    memcpy(&buf[test_off], v1, sizeof(v1));
    ab.mark_dirty(test_off, sizeof(v1));
    run_to_idle();   // seq=2, slot 0, Bank B
    memcpy(&buf[test_off], v2, sizeof(v2));
    ab.mark_dirty(test_off, sizeof(v2));
    run_to_idle();   // seq=3, slot 1, Bank A

    struct PACKED Record { uint8_t magic[4]; uint8_t ver; uint8_t bank; uint16_t region;
                           uint32_t seq; uint32_t bank_crc; uint32_t rec_crc; } meta, good;
    const uint32_t meta1_off = (uint32_t)(AP_PageEEPROM_AB::META_PAGE_0 + 1) * AP_PageEEPROM_AB::PAGE_BYTES;
    memcpy(&good, &fake_flash[meta1_off], sizeof(good));

    // a cut mid-record: header intact, seq and CRCs torn
    meta = good;
    for (uint8_t i = 8; i < sizeof(meta); i++) {
        ((uint8_t *)&meta)[i] ^= 0x5A;
    }
    memcpy(&fake_flash[meta1_off], &meta, sizeof(meta));
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0 ||
        ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("torn_record", "torn record not rejected by its CRC");
    }

    // a well-formed record for another region
    meta = good;
    meta.region++;
    meta.rec_crc = crc_crc32(0, (const uint8_t *)&meta, offsetof(Record, rec_crc));
    memcpy(&fake_flash[meta1_off], &meta, sizeof(meta));
    reboot();
    if (memcmp(&buf[test_off], v1, sizeof(v1)) != 0 ||
        ab.recovery() != AP_PageEEPROM_AB::RECOVERY_NONE) {
        fail("torn_record", "record for another region accepted");
    }

    // the intact record still wins
    memcpy(&fake_flash[meta1_off], &good, sizeof(good));
    reboot();
    if (memcmp(&buf[test_off], v2, sizeof(v2)) != 0) {
        fail("torn_record", "intact record not loaded");
    }

    pass("torn_record");
}

// ---------------------------------------------------------------------------
// Test 22: an edit to two pages during a save, one of them not part of the
// save, is committed whole
// ---------------------------------------------------------------------------
void ABStorageTest::test_edit_during_save()
{
    erase_flash();
    ab.set_settle_ms(0);
    ab.init(chip_size);
    run_to_idle();   // finish the post-format copy to Bank B

    const uint16_t off2 = 2 * AP_PageEEPROM_AB::PAGE_BYTES + 10;
    const uint16_t off3 = 3 * AP_PageEEPROM_AB::PAGE_BYTES + 10;
    buf[off2] = 0x11;
    ab.mark_dirty(off2, 1);
    ab.timer_tick();   // IDLE -> WRITING, page 2 only

    // like a new parameter: header on page 2, value on page 3
    buf[off2] = 0x22;
    buf[off3] = 0x22;
    ab.mark_dirty(off2, 1);
    ab.mark_dirty(off3, 1);
    run_to_idle();

    // power cut right after the commit
    reboot();
    if (buf[off2] != 0x22 || buf[off3] != 0x22) {
        fail("edit_during_save", "edit committed in part");
    }

    pass("edit_during_save");
}

void ABStorageTest::setup()
{
    ::printf("AP_PageEEPROM_AB storage test\n");
}

void ABStorageTest::loop()
{
    corrupt_meta_writes = false;
    fail_data_writes = 0;
    fail_meta_writes = 0;
    ignore_meta_writes = 0;
    bad_data_writes = 0;
    bad_write_byte = 0;
    fail_meta_reads = false;
    fail_bank_reads = false;
    fail_read_at = UINT32_MAX;
    chip_size = 0;
    ab.set_settle_ms(0);

    test_first_boot();
    test_normal_cycle();
    test_powercut_writing();
    test_powercut_committing();
    test_slot1_wins();
    test_bank_crc_fallback();
    test_multipage_dirty();
    test_write_fault();
    test_rotation_cycle();
    test_powercut_rotation_writing();
    test_powercut_rotation_committing();
    test_rotation_crc_fallback();
    test_recovery_status();
    test_reformat_above_old_records();
    test_readback_mismatch();
    test_meta_read_error();
    test_steady_edits();
    test_bank_read_error();
    test_flush();
    test_bad_page_edited_again();
    test_torn_record();
    test_edit_during_save();

    ::printf("ALL TESTS PASSED\n");
    while (true) {
        hal.scheduler->delay(10000);
    }
}

ABStorageTest storagetest;
AP_HAL_MAIN_CALLBACKS(&storagetest);

#else  // AP_PAGEEEPROM_AB_ENABLED

void setup();
void loop();

void setup()
{
}

void loop()
{
    hal.console->printf("ABStorageTest: AP_PAGEEEPROM_AB_ENABLED is 0\n");
    hal.scheduler->delay(1000);
}

AP_HAL_MAIN();

#endif  // AP_PAGEEEPROM_AB_ENABLED
