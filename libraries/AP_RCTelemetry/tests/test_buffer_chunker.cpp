/*
  test that BufferChunker returns each chunk of a stream and counts the
  chunks after it, whatever the length of the stream
 */
#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_RCTelemetry/AP_CRSF_BufferChunker.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static const uint8_t CHUNK_SIZE = 56;  // as a CRSF text selection uses

// the byte at offset i of the stream; never 0, as strings are put without one
static uint8_t stream_byte(uint16_t i)
{
    return 'A' + i % 50;
}

// put the first len bytes of the stream through a chunker as strings of
// string_len bytes, each followed by a single byte, as a text selection's
// names are followed by separators
static void put_stream(BufferChunker &chunker, uint16_t len, uint8_t string_len)
{
    char str[17] {};
    uint16_t i = 0;
    while (i < len) {
        const uint16_t n = MIN(uint16_t(string_len), uint16_t(len - i));
        for (uint16_t j = 0; j < n; j++) {
            str[j] = stream_byte(i + j);
        }
        str[n] = 0;
        chunker.put_string(str, n);
        i += n;
        if (i < len) {
            chunker.put_byte(stream_byte(i));
            i++;
        }
    }
}

TEST(BufferChunker, Chunks)
{
    for (const uint8_t string_len : {1, 5, 16}) {
        for (uint16_t len = 1; len <= 4 * CHUNK_SIZE; len++) {
            const uint8_t chunks = (len + CHUNK_SIZE - 1) / CHUNK_SIZE;
            for (uint8_t chunk = 0; chunk < chunks; chunk++) {
                // bytes after the chunk show any write past its end
                uint8_t buf[CHUNK_SIZE + 8];
                memset(buf, 0xEE, sizeof(buf));
                BufferChunker chunker(buf, CHUNK_SIZE, chunk);
                put_stream(chunker, len, string_len);

                const uint16_t offset = chunk * CHUNK_SIZE;
                const uint8_t want_bytes = MIN(uint16_t(CHUNK_SIZE), uint16_t(len - offset));
                ASSERT_EQ(chunks - 1 - chunk, chunker.chunks_remaining())
                    << "stream of " << len << " bytes, chunk " << unsigned(chunk)
                    << ", strings of " << unsigned(string_len);
                ASSERT_EQ(want_bytes, chunker.bytes_written())
                    << "stream of " << len << " bytes, chunk " << unsigned(chunk)
                    << ", strings of " << unsigned(string_len);
                for (uint8_t j = 0; j < want_bytes; j++) {
                    ASSERT_EQ(stream_byte(offset + j), buf[j])
                        << "stream of " << len << " bytes, chunk " << unsigned(chunk) << ", byte " << unsigned(j);
                }
                for (uint8_t j = CHUNK_SIZE; j < sizeof(buf); j++) {
                    ASSERT_EQ(0xEE, buf[j]) << "write past the chunk, stream of " << len << " bytes";
                }
            }
        }
    }
}

AP_GTEST_MAIN()
