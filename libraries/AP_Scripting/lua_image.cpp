/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   An image of the compiled code of every script and module, kept in
   spare flash.
 */

#include "lua_image.h"

#if AP_SCRIPTING_LUA_IMAGE_ENABLED

#include <AP_Common/AP_FWVersion.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>
#include "AP_Scripting.h"
#include "lua_common_defs.h"

extern const AP_HAL::HAL& hal;

uint32_t lua_image::first_page;
uintptr_t lua_image::region;
size_t lua_image::region_size;

// the image holds modules down to this many directories below a modules
// directory; require() finds deeper ones, which compile into the heap
static constexpr uint8_t MODULE_DIR_DEPTH = 3;

// the build's collector starts each cycle as the last ends, rather than
// waiting for memory to double: functions handed to the image are garbage
// at once, and this halved the peak heap compiling a 200KB file
static constexpr int BUILD_GC_PAUSE = 100;

// one string table bucket per this many bytes of source keeps chains short:
// typical scripting code has a distinct string every 100 bytes or so
static constexpr uint32_t SOURCE_BYTES_PER_BUCKET = 128;
static constexpr uint32_t MIN_BUCKETS = 64;
static constexpr uint32_t MAX_BUCKETS = 4096;

namespace
{

// true if a directory entry, at path, is itself a directory
bool is_directory(const char *path, const struct dirent *de)
{
#if AP_FILESYSTEM_HAVE_DIRENT_DTYPE
    if (de->d_type == DT_DIR) {
        return true;
    }
    if (de->d_type == DT_REG) {
        return false;
    }
#endif
    // the filesystem did not say, so ask it
    struct stat st;
    return AP::FS().stat(path, &st) == 0 && (st.st_mode & S_IFMT) == S_IFDIR;
}

// visit the .lua files in a directory, and in its subdirectories to depth
// levels, calling fn with each file's path; returns false once fn has
// returned false
template <typename F>
bool walk_dir(const char *dirname, uint8_t depth, F &fn)
{
    auto *d = AP::FS().opendir(dirname);
    if (d == nullptr) {
        return true;
    }
    bool more = true;
    for (struct dirent *de = AP::FS().readdir(d); more && de != nullptr; de = AP::FS().readdir(d)) {
        if (de->d_name[0] == '.') {
            continue;
        }
        char path[128];
        const int n = snprintf(path, sizeof(path), "%s/%s", dirname, de->d_name);
        if (n < 0 || size_t(n) >= sizeof(path)) {
            continue;
        }
        if (is_directory(path, de)) {
            if (depth > 0) {
                more = walk_dir(path, depth - 1, fn);
            }
            continue;
        }
        const size_t len = strlen(de->d_name);
        if (len < 5 || strcmp(&de->d_name[len - 4], ".lua") != 0) {
            continue;
        }
        more = fn(path);
    }
    AP::FS().closedir(d);
    return more;
}

// a file's contents CRC, or 0 if it cannot be read, as both passes over
// the files and the loader must agree on it
uint32_t file_crc(const char *name)
{
    uint32_t crc;
    return AP::FS().crc32(name, crc) ? crc : 0;
}

}  // namespace

// the loader's check that a file is unchanged since its image was built
extern "C" unsigned int lua_image_file_key(const char *filename)
{
    return file_crc(filename);
}

namespace
{

// the image's string table size for this much source: a power of 2
uint32_t bucket_count(uint32_t source_bytes)
{
    uint32_t n = MIN_BUCKETS;
    while (n < MAX_BUCKETS && n < source_bytes / SOURCE_BYTES_PER_BUCKET) {
        n <<= 1;
    }
    return n;
}

/*
  Writes an image into erased flash a chunk at a time. Flash takes whole,
  aligned words, each written once after an erase, so bytes are gathered
  into an aligned chunk and the chunk is written when the image moves past
  it; gaps between objects are left erased. Pages are erased as the image
  reaches them, so a build that fails before writing anything erases
  nothing, and the first, holding the old image's header, goes before
  anything is written. The builder appends in order and writes the header
  last, at the start, where nothing has been written.
  Erasing can stall the processor, and writing can hold interrupts off on
  some boards, so the build stops at the next chunk once the vehicle arms,
  as parameter storage only erases while disarmed.
 */
class flash_writer
{
public:
    flash_writer(uint32_t _first_page, uintptr_t _base) :
        first_page(_first_page),
        base(_base),
        chunk_offset(0),
        dirty(false),
        armed(false),
        erased_pages(0),
        erased_bytes(0)
    {
        memset(chunk, 0xFF, sizeof(chunk));
    }

    // write the chunk in hand
    bool flush()
    {
        if (!dirty) {
            return true;
        }
        if (hal.util->get_soft_armed()) {
            armed = true;
            return false;
        }
        if (!erase_through(chunk_offset + CHUNK_SIZE - 1)) {
            return false;
        }
        // the vehicle can arm during an erase
        if (hal.util->get_soft_armed()) {
            armed = true;
            return false;
        }
        if (!hal.flash->write(uint32_t(base + chunk_offset), chunk, CHUNK_SIZE)) {
            return false;
        }
        dirty = false;
        return true;
    }

    // true if the build stopped because the vehicle was armed
    bool stopped_armed() const
    {
        return armed;
    }

    // lua_ImageWriter callbacks
    static int write(void *ud, size_t offset, const void *data, size_t len)
    {
        return ((flash_writer *)ud)->write_bytes(offset, (const uint8_t *)data, len) ? 0 : 1;
    }
    static const void *read(void *ud, size_t offset, size_t len)
    {
        return ((flash_writer *)ud)->read_bytes(offset, len);
    }

private:
    // a multiple of every flash's write size - 32 bytes on an STM32H7, 256
    // on an RP2350 - and LUA_IMAGE_HEADER_SPACE is a multiple of it, so the
    // header, written last, has chunks of its own
    static constexpr size_t CHUNK_SIZE = 256;
    static_assert(LUA_IMAGE_HEADER_SPACE % CHUNK_SIZE == 0, "header must have chunks of its own");

    bool write_bytes(size_t offset, const uint8_t *data, size_t len)
    {
        while (len > 0) {
            const size_t start = offset & ~(CHUNK_SIZE - 1);
            if (start != chunk_offset) {
                if (!flush()) {
                    return false;
                }
                chunk_offset = start;
                memset(chunk, 0xFF, sizeof(chunk));
            }
            const size_t n = MIN(len, CHUNK_SIZE - (offset - start));
            memcpy(&chunk[offset - start], data, n);
            dirty = true;
            offset += n;
            data += n;
            len -= n;
        }
        return true;
    }

    // the builder only reads back what it has written, and never more than
    // a short string at once, so a read lies in flash, in the chunk in hand,
    // or across the boundary between them
    const void *read_bytes(size_t offset, size_t len)
    {
        if (!dirty || offset + len <= chunk_offset) {
            return (const void *)(base + offset);
        }
        if (offset >= chunk_offset) {
            return &chunk[offset - chunk_offset];
        }
        if (len > sizeof(joined)) {
            return nullptr;
        }
        const size_t in_flash = chunk_offset - offset;
        memcpy(joined, (const void *)(base + offset), in_flash);
        memcpy(&joined[in_flash], chunk, len - in_flash);
        return joined;
    }

    // erase the pages up to and including the one holding offset
    bool erase_through(size_t offset)
    {
        while (erased_bytes <= offset) {
            const uint32_t page = first_page + erased_pages;
            if (!hal.flash->erasepage(page)) {
                return false;
            }
            erased_bytes += hal.flash->getpagesize(page);
            erased_pages++;
        }
        return true;
    }

    const uint32_t first_page;
    const uintptr_t base;
    uint8_t chunk[CHUNK_SIZE];  // bytes gathered for the next write
    size_t chunk_offset;        // image offset of chunk[0]
    bool dirty;                 // chunk holds bytes not yet written
    bool armed;                 // a chunk needed writing while armed
    uint32_t erased_pages;      // pages erased from first_page on
    size_t erased_bytes;        // bytes in those pages
    uint8_t joined[64];         // a read that spans flash and the chunk
};

// what build_in_state() works from and reports back
struct build_context {
    uint16_t dir_disable;
    uint32_t file_count;
    uint32_t source_bytes;
    uint32_t build_id;
    uint32_t heap_size;
    lua_ImageWriter writer;
    size_t size;
    uint32_t compiled;      // files whose code is in the image
    uint32_t no_memory;     // files there was no memory to compile
    uint32_t no_room;       // files left out once the flash was full
};

// protected-mode naming of a file in the image, with the builder at
// index 1 and the file name, as a light userdata, at 2
int name_file(lua_State *L)
{
    lua_imagefile(L, 1, (const char *)lua_touserdata(L, 2));
    return 0;
}

/*
  Protected-mode compile of one file into the image, with the builder at
  index 1, the file name as a light userdata at 2, its contents CRC at 3
  and the build context at 4.
  A file whose code is not in the image - it has an error, there was no
  memory to compile it, or no room left for it - compiles into the heap
  when it is loaded, as it would have without the image. It is not
  compiled for the image again until it changes, or, if there was no
  memory for it, until the heap grows. A file that could not be read, or
  changed while it was compiled, is recorded with a check value of 0 and
  no code, so the image is rebuilt at the next start if it can be read.
 */
int add_file(lua_State *L)
{
    const char *name = (const char *)lua_touserdata(L, 2);
    uint32_t crc = uint32_t(lua_tointeger(L, 3));
    auto *ctx = (build_context *)lua_touserdata(L, 4);
    int status = LUA_ERRFILE;
    if (crc == 0 || lua_imagefull(L, 1)) {
        lua_pushnil(L);
    } else {
        status = luaL_loadfilex(L, name, "t");
        if (status == LUA_OK && file_crc(name) != crc) {
            // it changed while it was compiled, so its code must not run
            status = LUA_ERRFILE;
        }
        if (status != LUA_OK) {
            lua_pop(L, 1);
            lua_pushnil(L);
        }
        if (status == LUA_ERRFILE) {
            crc = 0;
        }
    }
    const bool was_full = lua_imagefull(L, 1);
    if (lua_imageadd(L, 1, name, crc)) {
        ctx->compiled++;
    } else if (was_full || lua_imagefull(L, 1)) {
        ctx->no_room++;
    } else if (status == LUA_OK || status == LUA_ERRMEM) {
        // no memory to compile it, or to write its code out
        ctx->no_memory++;
    }
    lua_gc(L, LUA_GCCOLLECT, 0);
    return 0;
}

}  // namespace

/*
  The loader takes scripts from the top of each scripts directory, and
  require() takes modules from below its modules directory, so the image
  holds both, named as each of them opens the file.
 */
template <typename F>
void lua_image::for_each_file(uint16_t dir_disable, F fn)
{
    if ((dir_disable & uint16_t(AP_Scripting::SCR_DIR::SCRIPTS)) == 0) {
        if (!walk_dir(SCRIPTING_DIRECTORY, 0, fn) ||
            !walk_dir(SCRIPTING_DIRECTORY "/modules", MODULE_DIR_DEPTH, fn)) {
            return;
        }
    }
#ifdef HAL_HAVE_AP_ROMFS_EMBEDDED_LUA
    if ((dir_disable & uint16_t(AP_Scripting::SCR_DIR::ROMFS)) == 0) {
        if (!walk_dir("@ROMFS/scripts", 0, fn) ||
            !walk_dir("@ROMFS/scripts/modules", MODULE_DIR_DEPTH, fn)) {
            return;
        }
    }
#endif
}

/*
  The image takes the run of spare pages at consecutive addresses, as it
  is read in place.
 */
bool lua_image::find_region()
{
    if (region != 0) {
        return true;
    }
    uint32_t num_pages;
    // QURT has no flash driver at all
    if (hal.flash == nullptr || !hal.flash->get_spare_pages(first_page, num_pages)) {
        return false;
    }
    const uintptr_t base = hal.flash->getpageaddr(first_page);
    size_t size = 0;
    for (uint32_t i = 0; i < num_pages; i++) {
        if (hal.flash->getpageaddr(first_page + i) != base + size) {
            break;
        }
        size += hal.flash->getpagesize(first_page + i);
    }
    if (size <= LUA_IMAGE_HEADER_SPACE) {
        return false;
    }
    region = base;
    region_size = size;
    return true;
}

/*
  Count the files and their size, and check each against the image: the
  image is current if it was built by this firmware and holds every file,
  unchanged, and nothing else, and if no file was short of memory, or the
  heap has not grown since. The image's note is the heap size a build was
  short of memory in, or 0.
 */
lua_image::file_summary lua_image::summarise(uint16_t dir_disable, uint32_t heap_size)
{
    file_summary s {};
    const void *image = (const void *)region;
    s.image_current = lua_imagevalid(image, build_id(), region_size) &&
                      (lua_imagenote(image) == 0 || heap_size <= lua_imagenote(image));
    for_each_file(dir_disable, [&](const char *name) {
        unsigned int key;
        if (s.image_current &&
            (!lua_imagekey(image, name, &key) || key != file_crc(name))) {
            s.image_current = false;
        }
        struct stat st;
        if (AP::FS().stat(name, &st) == 0) {
            s.bytes += st.st_size;
        }
        s.count++;
        return true;
    });
    if (s.image_current && s.count != lua_imagecount(image)) {
        s.image_current = false;
    }
    return s;
}

/*
  Compile every file in a state of its own, which takes the scripting heap
  only while it runs, and write the result into the spare flash. The
  compiler hands each function to the image as it finishes it, so the heap
  needs room for a file's strings and the functions still open in it, not
  for the whole file compiled.
 */
bool lua_image::build(lua_Alloc alloc, uint16_t dir_disable, const file_summary &files, uint32_t heap_size)
{
    lua_State *L = lua_newimagestate(alloc, nullptr, nullptr);
    if (L == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: no memory to build image, increase SCR_HEAP_SIZE");
        return false;
    }
    flash_writer writer(first_page, region);
    build_context ctx {};
    ctx.dir_disable = dir_disable;
    ctx.file_count = files.count;
    ctx.source_bytes = files.bytes;
    ctx.build_id = build_id();
    ctx.heap_size = heap_size;
    ctx.writer = { (const void *)region, region_size, flash_writer::write, flash_writer::read, &writer };
    lua_pushcfunction(L, build_in_state);
    lua_pushlightuserdata(L, &ctx);
    const bool built = (lua_pcall(L, 1, 0, 0) == LUA_OK);
    if (!built && !writer.stopped_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: image not built: %s", lua_tostring(L, -1));
    }
    lua_close(L);
    // the header is in the last chunk written, so the image is valid only
    // once that chunk is
    const bool written = built && writer.flush();
    if (writer.stopped_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: image not built, vehicle armed");
    } else if (built && !written) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: image not built: flash write failed");
    }
    if (!written) {
        return false;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Lua: image of %u/%u files, %u KB",
                  unsigned(ctx.compiled), unsigned(files.count), unsigned((ctx.size + 1023) / 1024));
    if (ctx.no_memory > 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: %u files short of memory, increase SCR_HEAP_SIZE",
                      unsigned(ctx.no_memory));
    }
    if (ctx.no_room > 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: flash full, %u files compile into heap",
                      unsigned(ctx.no_room));
    }
    return lua_imagevalid((const void *)region, build_id(), region_size);
}

/*
  Runs in protected mode with the build context as its argument. Every
  file is named first, then each is compiled and added, in the same
  order. Each is named or added in a protected call of its own, and the
  values passed to it are pushed without allocating, so an error stops the
  walk through the directories, which closes them, before it is raised
  again.
 */
int lua_image::build_in_state(lua_State *L)
{
    auto *ctx = (build_context *)lua_touserdata(L, 1);
    lua_settop(L, 0);
    lua_gc(L, LUA_GCSETPAUSE, BUILD_GC_PAUSE);
    lua_imagebegin(L, &ctx->writer, bucket_count(ctx->source_bytes), ctx->file_count, ctx->build_id);
    int status = LUA_OK;
    for_each_file(ctx->dir_disable, [&](const char *name) {
        lua_pushcfunction(L, name_file);
        lua_pushvalue(L, 1);
        lua_pushlightuserdata(L, (void *)name);
        status = lua_pcall(L, 2, 0, 0);
        return status == LUA_OK;
    });
    if (status != LUA_OK) {
        return lua_error(L);
    }
    for_each_file(ctx->dir_disable, [&](const char *name) {
        lua_pushcfunction(L, add_file);
        lua_pushvalue(L, 1);
        lua_pushlightuserdata(L, (void *)name);
        lua_pushinteger(L, lua_Integer(file_crc(name)));
        lua_pushlightuserdata(L, ctx);
        status = lua_pcall(L, 4, 0, 0);
        return status == LUA_OK;
    });
    if (status != LUA_OK) {
        return lua_error(L);
    }
    ctx->size = lua_imagefinish(L, 1, ctx->no_memory > 0 ? ctx->heap_size : 0);
    return 0;
}

// an image belongs to the firmware that built it
uint32_t lua_image::build_id()
{
    return AP::fwversion().fw_hash;
}

/*
  Rebuilding erases flash, which can stall the processor for as long as
  an erase takes, so it waits until the vehicle is disarmed. Until then
  the files the old image holds unchanged run from it, and the rest are
  compiled into the heap as before.
 */
const void *lua_image::prepare(lua_Alloc alloc, uint16_t dir_disable, uint32_t heap_size)
{
    if (!find_region()) {
        // an H7 has none unless its hwdef reserves it with SPARE_FLASH_KB
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: no spare flash, scripts compile into heap");
        return nullptr;
    }
    const file_summary files = summarise(dir_disable, heap_size);
    if (files.count == 0) {
        return nullptr;
    }
    if (files.image_current) {
        return (const void *)region;
    }
    if (hal.util->get_soft_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Lua: image out of date, not rebuilt while armed");
        // the files unchanged since it was built can still run from it
        return lua_imagevalid((const void *)region, build_id(), region_size) ? (const void *)region : nullptr;
    }
    if (!build(alloc, dir_disable, files, heap_size)) {
        return nullptr;
    }
    return (const void *)region;
}

#endif  // AP_SCRIPTING_LUA_IMAGE_ENABLED
