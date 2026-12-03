module Kino::MP3
  # MSB-first bitstream writer for MPEG Layer III headers, side info, and main_data.
  class BitWriter
    @buf : IO::Memory
    @acc : UInt64 = 0_u64
    @bits : Int32 = 0
    getter total_bits : Int32 = 0

    def initialize(capacity : Int32 = 1024)
      @buf = IO::Memory.new(capacity)
    end

    def write_bits(value : UInt32 | Int32 | UInt64, count : Int32) : Nil
      return if count == 0
      mask = count == 64 ? UInt64::MAX : ((1_u64 << count) - 1_u64)
      v = value.to_u64 & mask
      @acc = (@acc << count) | v
      @bits += count
      @total_bits += count
      while @bits >= 8
        @bits -= 8
        @buf.write_byte(((@acc >> @bits) & 0xFF_u64).to_u8)
      end
      @acc &= @bits > 0 ? ((1_u64 << @bits) - 1_u64) : 0_u64
    end

    def write_bytes(bytes : Bytes) : Nil
      align_to_byte
      @buf.write(bytes)
      @total_bits += bytes.size * 8
    end

    def align_to_byte : Nil
      rem = @bits & 7
      write_bits(0_u64, 8 - rem) if rem != 0
    end

    def pad_to_bytes(target_bytes : Int32) : Nil
      align_to_byte
      while @buf.pos < target_bytes
        @buf.write_byte(0_u8)
        @total_bits += 8
      end
    end

    def to_slice : Bytes
      align_to_byte
      @buf.to_slice
    end

    def clear : Nil
      @buf.clear
      @acc = 0_u64
      @bits = 0
      @total_bits = 0
    end
  end

  # Zero-allocation MSB-first bit reader over a contiguous byte slice (for side info
  # and bit-reservoir main_data). Reference type so sub-readers advance shared state.
  class SliceBitReader
    getter bit_pos : Int32
    getter bit_end : Int32

    def initialize(@data : Bytes, @bit_pos : Int32 = 0, bit_length : Int32? = nil)
      max_bits = @data.size * 8
      @bit_end = bit_length ? Math.min(max_bits, @bit_pos + bit_length) : max_bits
    end

    def bits_left : Int32
      @bit_end - @bit_pos
    end

    def read_bits(count : Int32) : UInt32
      return 0_u32 if count <= 0
      val = 0_u32
      rem = count
      while rem > 0
        if @bit_pos >= @bit_end
          return val << rem
        end
        byte_idx = @bit_pos >> 3
        bit_off = @bit_pos & 7
        avail = 8 - bit_off
        take = rem < avail ? rem : avail
        b = @data.unsafe_fetch(byte_idx).to_u32
        chunk = (b >> (avail - take)) & ((1_u32 << take) - 1_u32)
        val = (val << take) | chunk
        @bit_pos += take
        rem -= take
      end
      val
    end

    def read_bit : UInt32
      return 0_u32 if @bit_pos >= @bit_end
      b = @data.unsafe_fetch(@bit_pos >> 3).to_u32
      bit = (b >> (7 - (@bit_pos & 7))) & 1_u32
      @bit_pos += 1
      bit
    end

    def peek_bits(count : Int32) : UInt32
      saved = @bit_pos
      v = read_bits(count)
      @bit_pos = saved
      v
    end

    def skip(bits : Int32) : Nil
      @bit_pos = Math.min(@bit_end, @bit_pos + bits)
    end
  end
end
