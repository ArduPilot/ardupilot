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
   spare flash and rebuilt when scripting starts if the scripts have
   changed, so that what a script holds in the scripting heap is its data
   rather than its code.
 */
#pragma once

#include "AP_Scripting_config.h"

#if AP_SCRIPTING_LUA_IMAGE_ENABLED

#include <stddef.h>
#include <stdint.h>
#include "lua/src/lua.hpp"

class lua_image
{
public:
    // return an image of the scripts and modules in the enabled
    // directories, building it first if it is missing or out of date (or,
    // while armed, the old image, for the files it still holds unchanged),
    // or nullptr if there is no spare flash, nothing to build, or the
    // build failed or could not run
    static const void *prepare(lua_Alloc alloc, uint16_t dir_disable, uint32_t heap_size);

private:
    // what a pass over the files found
    struct file_summary {
        uint32_t count;       // number of files
        uint32_t bytes;       // their total size
        bool image_current;   // every file is in the image, unchanged
    };

    // visit every file the loader or require could load, calling fn with
    // its name; fn returns false to stop
    template <typename F>
    static void for_each_file(uint16_t dir_disable, F fn);

    // find the spare flash pages the image is kept in
    static bool find_region();

    // summarise the files, comparing them with the image in the region
    static file_summary summarise(uint16_t dir_disable, uint32_t heap_size);

    // build a new image of the files into the region
    static bool build(lua_Alloc alloc, uint16_t dir_disable, const file_summary &files, uint32_t heap_size);

    // protected-mode body of build()
    static int build_in_state(lua_State *L);

    // identity of the firmware an image is built by
    static uint32_t build_id();

    static uint32_t first_page;   // first spare flash page
    static uintptr_t region;      // address of the first page, 0 if none
    static size_t region_size;    // bytes in the spare pages
};

#endif  // AP_SCRIPTING_LUA_IMAGE_ENABLED
