/*
** Images of compiled Lua code in read-only memory
** See Copyright Notice in lua.h
*/

#ifndef limage_h
#define limage_h

#include "lobject.h"
#include "lstate.h"

#if LUA_IMAGE_ENABLED

/*
** An image holds the compiled functions of a set of files, with every
** string and constant they use, laid out at the address it is read at.
** Its objects are permanently black, so the collector never marks, moves
** or frees them, and its short strings form a read-only string table
** that string interning consults first, so a string has one object
** whether it was created at run time or read from the image.
*/

#define LUA_IMAGE_MAGIC     0x4d49554cU  /* "LUIM" */
#define LUA_IMAGE_VERSION   1

/* string hash seed of every image and of the states that build or use one */
#define LUA_IMAGE_SEED      0x2545f491U

/* one compiled file in an image */
typedef struct LuaImageEntry {
  TString *name;  /* name the file is loaded by */
  Proto *main;  /* the file's main function, NULL if it did not compile */
  unsigned int key;  /* the builder's check value for the file's contents */
} LuaImageEntry;

/*
** start of an image, written after everything else, in address order: the
** magic number comes last, so an image whose header was cut short by a
** reset or a failed write is not valid, and the check value covers the
** rest, so one damaged since it was written is not valid either
*/
typedef struct LuaImageHeader {
  unsigned int layout;  /* format version and object sizes */
  unsigned int buildid;  /* the builder's identity, such as a firmware version */
  unsigned int seed;  /* string hash seed of every hash in the image */
  unsigned int note;  /* the builder's own value, kept for it */
  size_t size;  /* bytes used, header included */
  const void *base;  /* address the image was built to be read at */
  unsigned int nbuckets;  /* size of the string table, a power of 2 */
  unsigned int nentries;  /* number of files */
  TString **buckets;  /* string table, chained through 'u.hnext' */
  LuaImageEntry *entries;  /* the files */
  unsigned int check;  /* FNV-1a of the fields above and the image after the header space */
  unsigned int magic;  /* LUA_IMAGE_MAGIC */
} LuaImageHeader;

/* true if 'o' is an object of the state's image */
#define luaI_isimage(g,o) \
  ((g)->image != NULL && \
   cast(const char *, (o)) >= cast(const char *, (g)->image) && \
   cast(const char *, (o)) < cast(const char *, (g)->image) + (g)->image->size)

/*
** true if 'o' is in an image the state is building or has built: until
** the image is finished its objects may still be on their way to the
** memory they will be read from, which holds erased bytes meanwhile
*/
#define luaI_isbuilding(g,o) \
  (cast(const char *, (o)) >= cast(const char *, (g)->imagebuildbase) && \
   cast(const char *, (o)) < cast(const char *, (g)->imagebuildbase) + \
                             (g)->imagebuildsize)

/* the image's short string with these contents, or NULL */
LUAI_FUNC TString *luaI_findshrstr (global_State *g, const char *str,
                                    size_t l, unsigned int h);


/* give an image being built a function the compiler has just finished,
   which is the 'i'th function defined in 'parent'; true if one took it */
LUAI_FUNC int luaI_imagefunction (lua_State *L, Proto *parent, int i);

/* size the compiler's scanner table reaches before it is emptied of the
   strings of functions already in an image: 256 nodes is 5KB on a 32-bit
   build. Growing it to 512 first took 3KB more heap to build a 79KB file
   on an RP2350, and 128 took no less than 256 */
#define LUA_IMAGE_TRIM_NODES  256

#endif

#endif
