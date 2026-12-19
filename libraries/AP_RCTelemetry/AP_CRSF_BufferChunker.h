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
*/
#pragma once

#include <stdint.h>
#include <AP_Math/AP_Math.h>

// class that picks one chunk out of a stream of data too long to hold at
// once.  The caller puts the whole stream through it; the bytes of the chunk
// asked for are written to the buffer, and the rest are only counted, so
// that the number of chunks after the one asked for is known
class BufferChunker {
public:
    BufferChunker(uint8_t* buf, uint16_t chunk_size, uint16_t chunk) :
        _buf(buf),
        _chunk_start(chunk * chunk_size),
        _chunk_size(chunk_size)
    { }

    // accumulate a string, writing to the underlying buffer as required
    void put_string(const char* str, uint16_t str_len) {
        for (uint16_t i = 0; i < str_len; i++) {
            put_byte(str[i]);
        }
    }

    // accumulate a byte, writing to the underlying buffer as required
    void put_byte(uint8_t b) {
        if (_len >= _chunk_start && _len - _chunk_start < _chunk_size) {
            _buf[_len - _chunk_start] = b;
        }
        _len++;
    }

    // the number of chunks after the one asked for
    uint8_t chunks_remaining() const {
        if (_len <= _chunk_start + _chunk_size) {
            return 0;
        }
        return (_len - _chunk_start - 1) / _chunk_size;
    }

    // the number of bytes in the chunk asked for
    uint8_t bytes_written() const {
        if (_len <= _chunk_start) {
            return 0;
        }
        return MIN(_len - _chunk_start, _chunk_size);
    }

private:
    uint8_t* _buf;
    uint16_t _len = 0;  // the number of bytes of the stream put so far
    const uint16_t _chunk_start;  // the offset in the stream of the chunk asked for
    const uint16_t _chunk_size;
};
