/*
** Images of compiled Lua code in read-only memory
** See Copyright Notice in lua.h
*/

#define limage_c
#define LUA_CORE

#include "lprefix.h"


#include <string.h>

#include "lua.h"

#include "lapi.h"
#include "lcode.h"
#include "ldebug.h"
#include "ldo.h"
#include "lfunc.h"
#include "lgc.h"
#include "limage.h"
#include "lmem.h"
#include "lopcodes.h"
#include "lparser.h"
#include "lstate.h"
#include "lstring.h"
#include "ltable.h"
#include "lvm.h"

#if LUA_IMAGE_ENABLED

/* every object in an image starts on this boundary */
#define IMAGE_ALIGN   (sizeof(L_Umaxalign))

/* the most files and string table buckets an image can have */
#define IMAGE_MAX_ENTRIES  4096
#define IMAGE_MAX_BUCKETS  65536


/*
** A fingerprint of everything an image's contents depend on besides the
** source: the format, object layouts, number types and limits, the hash
** the image's strings were placed by, and the distances between some of
** the compiler's and the VM's functions, which change when their code
** does, so a rebuilt VM does not run an image the last one compiled, even
** where the build has the same identity.
*/
static unsigned int imagelayout (void) {
  /* long enough that each LUAI_HASHLIMIT up to 8 hashes it differently */
  char hashed[256];
  const size_t facts[] = {
    LUA_IMAGE_VERSION, LUA_VERSION_NUM, LUA_FLOAT_TYPE, LUA_INT_TYPE,
    sizeof(lua_Number), sizeof(lua_Integer), sizeof(Instruction),
    sizeof(Proto), sizeof(UTString), sizeof(TValue), sizeof(LocVar),
    sizeof(Upvaldesc), sizeof(LuaImageHeader), sizeof(LuaImageEntry),
    LUAI_MAXSHORTLEN, NUM_OPCODES,
    cast(size_t, &luaV_execute) - cast(size_t, &luaY_parser),
    cast(size_t, &luaK_codeABC) - cast(size_t, &luaY_parser),
    cast(size_t, &luaD_precall) - cast(size_t, &luaY_parser)
  };
  unsigned int h = 2166136261U;  /* FNV-1a */
  size_t i;
  for (i = 0; i < sizeof(facts) / sizeof(facts[0]); i++) {
    h ^= cast(unsigned int, facts[i]);
    h *= 16777619U;
  }
  for (i = 0; i < sizeof(hashed); i++)
    hashed[i] = cast(char, 'a' + i % 26);
  h ^= luaS_hash(hashed, sizeof(hashed), LUA_IMAGE_SEED);
  h *= 16777619U;
  return h;
}

/* an image object's 'marked': black forever, so the collector skips it */
#define IMAGE_MARKED  bitmask(BLACKBIT)

/* longest source name the builder writes once for all of a file's
   functions; a longer one is written for each */
#define LUA_IMAGE_SOURCE_MAX  136


/*
** {======================================================
** Reading an image
** =======================================================
*/

/* the image's entry for a file, or NULL */
static const LuaImageEntry *findentry (const LuaImageHeader *img,
                                       const char *name) {
  size_t l = strlen(name);
  unsigned int i;
  for (i = 0; i < img->nentries; i++) {
    const TString *n = img->entries[i].name;
    if (tsslen(n) == l && memcmp(getstr(n), name, l) == 0)
      return &img->entries[i];
  }
  return NULL;
}


TString *luaI_findshrstr (global_State *g, const char *str, size_t l,
                          unsigned int h) {
  TString *ts;
  for (ts = g->image->buckets[lmod(h, g->image->nbuckets)];
       ts != NULL;
       ts = ts->u.hnext) {
    if (ts->hash == h && ts->shrlen == l &&
        memcmp(getstr(ts), str, l * sizeof(char)) == 0)
      return ts;
  }
  return NULL;
}


/* FNV-1a of 'len' bytes at 'p', continuing from 'h' */
static unsigned int imagecheck (unsigned int h, const void *p, size_t len) {
  const unsigned char *c = cast(const unsigned char *, p);
  size_t i;
  for (i = 0; i < len; i++) {
    h ^= c[i];
    h *= 16777619U;
  }
  return h;
}

#define IMAGE_CHECK_START  2166136261U

/* the header's fields the check value covers: every one before it */
#define IMAGE_CHECKED_HEADER  offsetof(LuaImageHeader, check)


/* true if 'p' to 'p'+'len' lies in the image after its header */
static int inimage (const LuaImageHeader *img, const void *p, size_t len) {
  const char *start = cast(const char *, img) + LUA_IMAGE_HEADER_SPACE;
  const char *end = cast(const char *, img) + img->size;
  return cast(const char *, p) >= start && len <= cast(size_t, end - start) &&
         cast(const char *, p) <= end - len;
}


/*
** The header is checked before anything it locates is read, and the check
** value last, as it reads the whole image.
*/
LUA_API int lua_imagevalid (const void *image, unsigned int buildid,
                            size_t capacity) {
  const LuaImageHeader *img = cast(const LuaImageHeader *, image);
  return img != NULL &&
         img->magic == LUA_IMAGE_MAGIC &&
         img->layout == imagelayout() &&
         img->buildid == buildid &&
         img->base == image &&
         img->seed == LUA_IMAGE_SEED &&
         img->size >= LUA_IMAGE_HEADER_SPACE && img->size <= capacity &&
         img->nbuckets > 0 && (img->nbuckets & (img->nbuckets - 1)) == 0 &&
         img->nbuckets <= IMAGE_MAX_BUCKETS &&
         img->nentries <= IMAGE_MAX_ENTRIES &&
         inimage(img, img->buckets, img->nbuckets * sizeof(TString *)) &&
         inimage(img, img->entries, img->nentries * sizeof(LuaImageEntry)) &&
         imagecheck(imagecheck(IMAGE_CHECK_START, img, IMAGE_CHECKED_HEADER),
                    cast(const char *, img) + LUA_IMAGE_HEADER_SPACE,
                    img->size - LUA_IMAGE_HEADER_SPACE) == img->check;
}


LUA_API unsigned int lua_imagenote (const void *image) {
  return cast(const LuaImageHeader *, image)->note;
}


LUA_API int lua_imagekey (const void *image, const char *name,
                          unsigned int *key) {
  const LuaImageEntry *e = findentry(cast(const LuaImageHeader *, image), name);
  if (e == NULL)
    return 0;
  *key = e->key;
  return 1;
}


LUA_API unsigned int lua_imagecount (const void *image) {
  return cast(const LuaImageHeader *, image)->nentries;
}


LUA_API size_t lua_imagesize (const void *image) {
  return cast(const LuaImageHeader *, image)->size;
}


LUA_API int lua_imageload (lua_State *L, const char *name, lua_ImageKey key) {
  const LuaImageEntry *e;
  LClosure *cl;
  if (G(L)->image == NULL)
    return 0;
  e = findentry(G(L)->image, name);
  if (e == NULL || e->main == NULL)
    return 0;
  if (key != NULL && key(name) != e->key)  /* the file has changed */
    return 0;
  if (!lua_checkstack(L, 1))  /* a slot for the closure before making it */
    return 0;
  lua_lock(L);
  cl = luaF_newLclosure(L, e->main->sizeupvalues);
  setclLvalue(L, L->top, cl);
  api_incr_top(L);
  cl->p = e->main;
  luaF_initupvals(L, cl);
  if (cl->nupvalues >= 1) {  /* as lua_load: globals are the first upvalue */
    Table *reg = hvalue(&G(L)->l_registry);
    const TValue *gt = luaH_getint(reg, LUA_RIDX_GLOBALS);
    setobj(L, cl->upvals[0]->v, gt);
    luaC_upvalbarrier(L, cl->upvals[0]);
  }
  lua_unlock(L);
  return 1;
}

/* }====================================================== */




/*
** {======================================================
** Building an image
** =======================================================
*/

typedef struct ImageBuild {
  lua_ImageWriter w;
  size_t offset;  /* first byte not yet used */
  /* where the files' code must stop: what follows is kept for the string
     table and the file list, so a full image can still be finished */
  size_t limit;
  unsigned int buildid;
  unsigned int nbuckets;
  unsigned int nentries;  /* files named */
  unsigned int nadded;  /* files added, in the order they were named */
  unsigned int maxentries;
  TString **buckets;  /* image addresses of each chain's first string */
  LuaImageEntry *entries;
  /* the source name of the file being compiled, which every function in
     it shares and which, being a long string for most paths, is not
     shared through the string table: its contents and image address */
  char source[LUA_IMAGE_SOURCE_MAX];
  size_t sourcelen;
  TString *sourceaddr;  /* NULL when no name is cached */
  int full;  /* the files' code has reached 'limit' */
  int failed;  /* a write failed */
} ImageBuild;


static void *imageaddr (ImageBuild *b, size_t offset) {
  return cast(char *, cast(const char *, b->w.base) + offset);
}


static size_t imageoffset (ImageBuild *b, const void *addr) {
  return cast(size_t, cast(const char *, addr) - cast(const char *, b->w.base));
}


static l_noret imagefull (lua_State *L, ImageBuild *b) {
  b->full = 1;
  luaG_runerror(L, LUA_IMAGEFULL " after %d bytes", cast_int(b->offset));
}


/* append bytes straight after the last ones written */
static void emitraw (lua_State *L, ImageBuild *b, const void *data, size_t len) {
  if (len == 0)
    return;
  if (len > b->limit - b->offset)
    imagefull(L, b);
  if (b->w.write(b->w.ud, b->offset, data, len) != 0) {
    b->failed = 1;
    luaG_runerror(L, "image write failed at %d", cast_int(b->offset));
  }
  b->offset += len;
}


/* move to the next object boundary and return the image address there */
static void *startobject (lua_State *L, ImageBuild *b) {
  size_t aligned = (b->offset + IMAGE_ALIGN - 1) & ~(IMAGE_ALIGN - 1);
  if (aligned > b->limit)
    imagefull(L, b);
  b->offset = aligned;
  return imageaddr(b, aligned);
}


/* append an object or array, returning its image address (NULL if empty) */
static void *emit (lua_State *L, ImageBuild *b, const void *data, size_t len) {
  void *addr;
  if (len == 0)
    return NULL;
  addr = startobject(L, b);
  emitraw(L, b, data, len);
  return addr;
}


/* the most the builder reads back at once, within what a writer serves */
#define READBACK_MAX  32

/* true if 'ts', a string written to the image, holds 'l' bytes of 'str' */
static int writtenequals (ImageBuild *b, TString *ts, const char *str,
                          size_t l) {
  UTString hdr;
  size_t off = imageoffset(b, ts);
  size_t done;
  memcpy(&hdr, b->w.read(b->w.ud, off, sizeof(UTString)), sizeof(UTString));
  if ((hdr.tsv.tt == LUA_TSHRSTR ? hdr.tsv.shrlen : hdr.tsv.u.lnglen) != l)
    return 0;
  off += sizeof(UTString);
  for (done = 0; done < l; done += READBACK_MAX) {
    size_t n = (l - done < READBACK_MAX) ? l - done : READBACK_MAX;
    if (memcmp(b->w.read(b->w.ud, off + done, n), str + done, n) != 0)
      return 0;
  }
  return 1;
}


/* the image's copy of a short string the builder has already written */
static TString *findwritten (ImageBuild *b, const TString *s) {
  TString *ts = b->buckets[lmod(s->hash, b->nbuckets)];
  while (ts != NULL) {
    UTString hdr;
    memcpy(&hdr, b->w.read(b->w.ud, imageoffset(b, ts), sizeof(UTString)),
           sizeof(UTString));
    if (hdr.tsv.hash == s->hash &&
        writtenequals(b, ts, getstr(s), s->shrlen))
      return ts;
    ts = hdr.tsv.u.hnext;
  }
  return NULL;
}


/* the image address of a string, writing it if it is not there yet */
static TString *writestring (lua_State *L, ImageBuild *b, TString *s) {
  UTString hdr;
  TString *addr;
  size_t len;
  if (s == NULL)
    return NULL;
  if (s->tt == LUA_TSHRSTR) {
    TString *found = findwritten(b, s);
    if (found != NULL)
      return found;
  }
  memset(&hdr, 0, sizeof(hdr));
  hdr.tsv.tt = s->tt;
  hdr.tsv.marked = IMAGE_MARKED;
  if (s->tt == LUA_TSHRSTR) {
    len = s->shrlen;
    hdr.tsv.extra = s->extra;  /* reserved word number */
    hdr.tsv.shrlen = s->shrlen;
    hdr.tsv.hash = s->hash;
    hdr.tsv.u.hnext = b->buckets[lmod(s->hash, b->nbuckets)];
  }
  else {  /* long strings are not interned; give them their hash now */
    len = s->u.lnglen;
    hdr.tsv.extra = 1;
    hdr.tsv.hash = luaS_hash(getstr(s), len, G(L)->seed);
    hdr.tsv.u.lnglen = len;
  }
  addr = cast(TString *, startobject(L, b));
  emitraw(L, b, &hdr, sizeof(hdr));
  emitraw(L, b, getstr(s), len + 1);  /* contents and their terminating zero */
  if (s->tt == LUA_TSHRSTR)
    b->buckets[lmod(s->hash, b->nbuckets)] = addr;
  return addr;
}


/* true if 'p' is in the image being built */
static int isbuilt (ImageBuild *b, const void *p) {
  return cast(const char *, p) >= cast(const char *, b->w.base) &&
         cast(const char *, p) < cast(const char *, b->w.base) + b->w.capacity;
}


/*
** The image address of a function's source name: once for all of a
** file's functions, matched by contents, as the compiler may have freed
** the last file's name and reused its address for this one's.
*/
static TString *writesource (lua_State *L, ImageBuild *b, TString *s) {
  TString *addr;
  size_t l;
  if (s == NULL)
    return NULL;
  l = tsslen(s);
  if (b->sourceaddr != NULL && b->sourcelen == l &&
      memcmp(b->source, getstr(s), l) == 0)
    return b->sourceaddr;
  addr = writestring(L, b, s);
  b->sourceaddr = NULL;  /* nothing cached unless it fits */
  if (l <= sizeof(b->source)) {
    memcpy(b->source, getstr(s), l);
    b->sourcelen = l;
    b->sourceaddr = addr;
  }
  return addr;
}


/*
** Write a function after the functions it defines, so every pointer in
** it is to something already in the image, and return its image address.
** The arrays are assembled in a userdata, which an error frees.
*/
static Proto *writeproto (lua_State *L, ImageBuild *b, Proto *f) {
  Proto img;
  TValue *k;
  LocVar *locvars;
  Upvaldesc *upvalues;
  Proto **p;
  int i;
  if (!lua_checkstack(L, 1))
    luaG_runerror(L, "functions nested too deeply for an image");
  k = cast(TValue *, lua_newuserdata(L,
        f->sizek * sizeof(TValue) + f->sizelocvars * sizeof(LocVar) +
        f->sizeupvalues * sizeof(Upvaldesc) + f->sizep * sizeof(Proto *)));
  locvars = cast(LocVar *, k + f->sizek);
  upvalues = cast(Upvaldesc *, locvars + f->sizelocvars);
  p = cast(Proto **, upvalues + f->sizeupvalues);
  for (i = 0; i < f->sizep; i++)
    p[i] = isbuilt(b, f->p[i]) ? f->p[i] : writeproto(L, b, f->p[i]);
  for (i = 0; i < f->sizek; i++) {
    k[i] = f->k[i];
    if (ttisstring(&f->k[i]))
      k[i].value_.gc = cast(GCObject *, writestring(L, b, tsvalue(&f->k[i])));
  }
  for (i = 0; i < f->sizelocvars; i++) {
    memset(&locvars[i], 0, sizeof(LocVar));
    locvars[i].varname = writestring(L, b, f->locvars[i].varname);
    locvars[i].startpc = f->locvars[i].startpc;
    locvars[i].endpc = f->locvars[i].endpc;
  }
  for (i = 0; i < f->sizeupvalues; i++) {
    memset(&upvalues[i], 0, sizeof(Upvaldesc));
    upvalues[i].name = writestring(L, b, f->upvalues[i].name);
    upvalues[i].instack = f->upvalues[i].instack;
    upvalues[i].idx = f->upvalues[i].idx;
  }
  memset(&img, 0, sizeof(img));
  img.source = writesource(L, b, f->source);
  img.tt = LUA_TPROTO;
  img.marked = IMAGE_MARKED;
  img.numparams = f->numparams;
  img.is_vararg = f->is_vararg;
  img.maxstacksize = f->maxstacksize;
  img.sizeupvalues = f->sizeupvalues;
  img.sizek = f->sizek;
  img.sizecode = f->sizecode;
  img.sizelineinfo = f->sizelineinfo;
  img.sizep = f->sizep;
  img.sizelocvars = f->sizelocvars;
  img.linedefined = f->linedefined;
  img.lastlinedefined = f->lastlinedefined;
  img.code = cast(Instruction *, emit(L, b, f->code, f->sizecode * sizeof(Instruction)));
  img.lineinfo = cast(int *, emit(L, b, f->lineinfo, f->sizelineinfo * sizeof(int)));
  img.k = cast(TValue *, emit(L, b, k, f->sizek * sizeof(TValue)));
  img.locvars = cast(LocVar *, emit(L, b, locvars, f->sizelocvars * sizeof(LocVar)));
  img.upvalues = cast(Upvaldesc *, emit(L, b, upvalues, f->sizeupvalues * sizeof(Upvaldesc)));
  img.p = cast(Proto **, emit(L, b, p, f->sizep * sizeof(Proto *)));
  lua_pop(L, 1);  /* the arrays' userdata */
  return cast(Proto *, emit(L, b, &img, sizeof(img)));
}


static ImageBuild *tobuilder (lua_State *L, int idx) {
  ImageBuild *b = cast(ImageBuild *, lua_touserdata(L, idx));
  api_check(L, b != NULL, "image builder expected");
  return b;
}


LUA_API void lua_imagebegin (lua_State *L, const lua_ImageWriter *w,
                             unsigned int nbuckets, unsigned int maxentries,
                             unsigned int buildid) {
  ImageBuild *b;
  GCObject *o;
  size_t trailer;
  unsigned int i;
  api_check(L, nbuckets > 0 && (nbuckets & (nbuckets - 1)) == 0,
            "bucket count must be a power of 2");
  api_check(L, G(L)->seed == LUA_IMAGE_SEED, "state must use the image seed");
  if (nbuckets > IMAGE_MAX_BUCKETS || maxentries > IMAGE_MAX_ENTRIES)
    luaG_runerror(L, "too many files or strings for an image");
  if (point2uint(w->base) % IMAGE_ALIGN != 0)
    luaG_runerror(L, "image address not aligned");
  b = cast(ImageBuild *, lua_newuserdata(L, sizeof(ImageBuild) +
        nbuckets * sizeof(TString *) + maxentries * sizeof(LuaImageEntry)));
  b->w = *w;
  b->offset = LUA_IMAGE_HEADER_SPACE;  /* the header is written last */
  b->buildid = buildid;
  b->nbuckets = nbuckets;
  b->nentries = 0;
  b->nadded = 0;
  b->maxentries = maxentries;
  b->buckets = cast(TString **, b + 1);
  b->entries = cast(LuaImageEntry *, b->buckets + nbuckets);
  b->sourcelen = 0;
  b->sourceaddr = NULL;
  b->full = 0;
  b->failed = 0;
  for (i = 0; i < nbuckets; i++)
    b->buckets[i] = NULL;
  if (sizeof(LuaImageHeader) > LUA_IMAGE_HEADER_SPACE)
    luaG_runerror(L, "image header too large");
  trailer = nbuckets * sizeof(TString *) + maxentries * sizeof(LuaImageEntry) +
            2 * IMAGE_ALIGN;
  if (b->w.capacity < b->offset + trailer)
    luaG_runerror(L, LUA_IMAGEFULL " before it started");
  b->limit = b->w.capacity - trailer;
  /* the state's own permanent strings, so a state using the image takes
     them from it rather than creating copies the image's code cannot see */
  for (o = G(L)->fixedgc; o != NULL; o = o->next) {
    if (o->tt == LUA_TSHRSTR || o->tt == LUA_TLNGSTR)
      writestring(L, b, gco2ts(o));
  }
  G(L)->imagebuild = b;
  G(L)->imagebuildbase = w->base;
  G(L)->imagebuildsize = w->capacity;
}


int luaI_imagefunction (lua_State *L, Proto *parent, int i) {
  ImageBuild *b = cast(ImageBuild *, G(L)->imagebuild);
  if (b == NULL)
    return 0;
  if (b->full)  /* stop compiling: this file goes in the heap instead */
    luaG_runerror(L, LUA_IMAGEFULL);
  parent->p[i] = writeproto(L, b, parent->p[i]);
  return 1;
}


LUA_API void lua_imagefile (lua_State *L, int idx, const char *name) {
  ImageBuild *b = tobuilder(L, idx);
  LuaImageEntry *e;
  if (b->nadded > 0)
    luaG_runerror(L, "image files named after one was added");
  if (b->nentries >= b->maxentries)
    luaG_runerror(L, "too many files for the image");
  e = &b->entries[b->nentries];
  e->name = writestring(L, b, luaS_new(L, name));
  e->main = NULL;
  e->key = 0;
  b->nentries++;
}


LUA_API int lua_imagefull (lua_State *L, int idx) {
  return tobuilder(L, idx)->full;
}


/* what 'writemain' writes, and its result */
typedef struct WriteMain {
  ImageBuild *b;
  Proto *f;
  Proto *main;
} WriteMain;


static void writemain (lua_State *L, void *ud) {
  WriteMain *wm = cast(WriteMain *, ud);
  wm->main = writeproto(L, wm->b, wm->f);
}


LUA_API int lua_imageadd (lua_State *L, int idx, const char *name,
                          unsigned int key) {
  ImageBuild *b = tobuilder(L, idx);
  LuaImageEntry *e;
  if (b->failed)  /* a write failed while compiling */
    luaG_runerror(L, "image write failed while compiling %s", name);
  if (b->nadded >= b->nentries ||
      !writtenequals(b, b->entries[b->nadded].name, name, strlen(name)))
    luaG_runerror(L, "files changed while the image was built");
  e = &b->entries[b->nadded++];
  e->key = key;
  if (!b->full && lua_isfunction(L, -1) && !lua_iscfunction(L, -1)) {
    WriteMain wm;
    int status;
    wm.b = b;
    wm.f = getproto(L->top - 1);
    wm.main = NULL;
    status = luaD_pcall(L, writemain, &wm, savestack(L, L->top), L->errfunc);
    if (status == LUA_OK)
      e->main = wm.main;
    else if (b->full || status == LUA_ERRMEM)
      L->top--;  /* the error: the file goes in the heap instead */
    else
      luaD_throw(L, status);
  }
  lua_pop(L, 1);
  return e->main != NULL;
}


LUA_API size_t lua_imagefinish (lua_State *L, int idx, unsigned int note) {
  ImageBuild *b = tobuilder(L, idx);
  LuaImageHeader hdr;
  size_t off, n;
  b->limit = b->w.capacity;  /* the room kept for these */
  memset(&hdr, 0, sizeof(hdr));
  hdr.buckets = cast(TString **, emit(L, b, b->buckets, b->nbuckets * sizeof(TString *)));
  hdr.entries = cast(LuaImageEntry *, emit(L, b, b->entries, b->nentries * sizeof(LuaImageEntry)));
  hdr.layout = imagelayout();
  hdr.note = note;
  hdr.buildid = b->buildid;
  hdr.seed = G(L)->seed;
  hdr.size = b->offset;
  hdr.base = b->w.base;
  hdr.nbuckets = b->nbuckets;
  hdr.nentries = b->nentries;
  /* the check value covers the header's fields before it, and what was
     written, read back as it will be */
  hdr.check = imagecheck(IMAGE_CHECK_START, &hdr, IMAGE_CHECKED_HEADER);
  for (off = LUA_IMAGE_HEADER_SPACE; off < b->offset; off += n) {
    n = (b->offset - off < READBACK_MAX) ? b->offset - off : READBACK_MAX;
    hdr.check = imagecheck(hdr.check, b->w.read(b->w.ud, off, n), n);
  }
  hdr.magic = LUA_IMAGE_MAGIC;
  if (b->w.write(b->w.ud, 0, &hdr, sizeof(hdr)) != 0)
    luaG_runerror(L, "image write failed at 0");
  G(L)->imagebuild = NULL;
  return hdr.size;
}

/* }====================================================== */

#endif
