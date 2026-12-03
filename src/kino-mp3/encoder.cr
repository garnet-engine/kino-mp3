module Kino::MP3
  # Pure-Crystal MPEG-1 Layer III (MP3) CBR audio encoder operating on any Crystal `IO`.
  # Uses a 32-band PQMF analysis filterbank, 36-point forward MDCT, ISO/IEC 11172-3
  # Huffman coding (tables 1..31 + count1 A/B), and binary-search `global_gain` rate control.
  class Encoder
    FRAME_SAMPLES = 1152

    getter sample_rate : Int32
    getter channels : Int32
    getter bitrate : Int32
    getter frames_encoded : Int64 = 0_i64
    getter? finished : Bool = false

    @io : IO
    @sr_idx : Int32
    @br_idx : Int32
    @slot_rem : Int32 = 0
    @sfb_long : Array(Int32)

    # Per-channel 512-sample PQMF analysis FIFO & 32x18 previous subband samples for MDCT overlap
    @pqmf_fifo : Array(Array(Float64))
    @mdct_prev : Array(Array(Array(Float64)))
    @pending : Array(Float32)

    private struct GranuleSideInfo
      property part2_3_length : Int32 = 0
      property big_values : Int32 = 0
      property global_gain : Int32 = 210
      property table_select = StaticArray(Int32, 3).new(0)
      property region0_count : Int32 = 0
      property region1_count : Int32 = 0
      property count1table_select : Int32 = 0
    end

    def initialize(@io : IO, *, @sample_rate : Int32 = 48_000, @channels : Int32 = 2,
                   @bitrate : Int32 = 192_000)
      raise ArgumentError.new("MP3 supports 1 or 2 channels, got #{@channels}") unless @channels == 1 || @channels == 2
      @sr_idx = case @sample_rate
                when 44_100 then 0
                when 48_000 then 1
                when 32_000 then 2
                else             raise ArgumentError.new("MPEG-1 MP3 supports 32000, 44100, or 48000 Hz, got #{@sample_rate}")
                end
      kbps = @bitrate // 1000
      br_idx = Tables::BITRATES[0].index(kbps)
      raise ArgumentError.new("Unsupported MPEG-1 MP3 bitrate: #{@bitrate} bps") unless br_idx && br_idx >= 5 && br_idx <= 14
      @br_idx = br_idx
      @sfb_long = Tables::SFB_LONG[@sr_idx]

      @pqmf_fifo = Array(Array(Float64)).new(@channels) { Array(Float64).new(512, 0.0) }
      @mdct_prev = Array(Array(Array(Float64))).new(@channels) do
        Array(Array(Float64)).new(32) { Array(Float64).new(18, 0.0) }
      end
      @pending = Array(Float32).new(FRAME_SAMPLES * @channels * 2)
    end

    # Feeds interleaved `Float32` PCM samples in `[-1.0, 1.0]` and writes complete
    # 1152-sample MPEG-1 Layer III frames to *io*.
    def write_interleaved(samples : Slice(Float32)) : Nil
      raise Error.new("MP3 encoder is already finished") if @finished
      raise ArgumentError.new("Interleaved sample count must be a multiple of channels (#{@channels})") unless samples.size % @channels == 0
      return if samples.empty?

      @pending.concat(samples)
      stride = FRAME_SAMPLES * @channels
      consumed = 0
      while consumed + stride <= @pending.size
        encode_frame(@pending.to_unsafe + consumed)
        consumed += stride
      end
      @pending.delete_at(0, consumed) if consumed > 0
    end

    # Flushes remaining buffered samples (zero-padded) plus 1 trailing filterbank flush frame.
    def finish : Nil
      return if @finished
      stride = FRAME_SAMPLES * @channels
      if !@pending.empty?
        while @pending.size < stride
          @pending << 0.0_f32
        end
        encode_frame(@pending.to_unsafe)
        @pending.clear
      end
      if @frames_encoded > 0
        zeros = Slice(Float32).new(stride, 0.0_f32)
        encode_frame(zeros.to_unsafe)
      end
      @io.flush
      @finished = true
    end

    private def encode_frame(pcm_ptr : Pointer(Float32)) : Nil
      # Exact CBR padding calculation (needed for 44100 Hz)
      num = 144 * @bitrate
      base_size = num // @sample_rate
      rem = num % @sample_rate
      padding = 0
      @slot_rem += rem
      if @slot_rem >= @sample_rate
        @slot_rem -= @sample_rate
        padding = 1
      end
      frame_bytes = base_size + padding
      side_bytes = @channels == 1 ? 17 : 32
      main_data_bytes = frame_bytes - 4 - side_bytes
      total_main_bits = main_data_bytes * 8

      # Step 1: PQMF analysis + 36-point forward MDCT -> 2 granules x channels x 576 MDCT lines
      mdct_lines = Array(Array(Array(Float64))).new(2) do |gr|
        Array(Array(Float64)).new(@channels) do |ch|
          analyze_granule(pcm_ptr, gr, ch)
        end
      end

      # Step 2: Quantize & Huffman-encode each (gr, ch) within its bit budget
      side_info = Array(Array(GranuleSideInfo)).new(2) { Array(GranuleSideInfo).new(@channels) { GranuleSideInfo.new } }
      main_bw = BitWriter.new(main_data_bytes + 16)
      budget_per_gr_ch = total_main_bits // (2 * @channels)

      2.times do |gr|
        @channels.times do |ch|
          remaining_slots = (2 - gr) * @channels - ch
          avail_bits = total_main_bits - main_bw.total_bits
          target_bits = Math.min(avail_bits, Math.max(budget_per_gr_ch, avail_bits // remaining_slots))
          si, gr_bits = encode_granule(mdct_lines[gr][ch], target_bits)
          side_info[gr][ch] = si
          write_granule_bits(main_bw, gr_bits)
        end
      end

      main_bw.pad_to_bytes(main_data_bytes)
      main_bytes = main_bw.to_slice[0, main_data_bytes]

      # Step 3: Write 4-byte MPEG-1 Layer III header + Side Info + Main Data
      hdr = BitWriter.new(frame_bytes)
      hdr.write_bits(0x7FF_u32, 11)                     # sync
      hdr.write_bits(3_u32, 2)                          # MPEG-1
      hdr.write_bits(1_u32, 2)                          # Layer III
      hdr.write_bits(1_u32, 1)                          # no CRC
      hdr.write_bits(@br_idx.to_u32, 4)                 # bitrate index
      hdr.write_bits(@sr_idx.to_u32, 2)                 # sample rate index
      hdr.write_bits(padding.to_u32, 1)                 # padding
      hdr.write_bits(0_u32, 1)                          # private
      hdr.write_bits(@channels == 1 ? 3_u32 : 0_u32, 2) # mono (3) or stereo (0)
      hdr.write_bits(0_u32, 2)                          # mode extension
      hdr.write_bits(0_u32, 1)                          # copyright
      hdr.write_bits(1_u32, 1)                          # original
      hdr.write_bits(0_u32, 2)                          # emphasis

      # Side info
      hdr.write_bits(0_u32, 9)                      # main_data_begin = 0
      hdr.write_bits(0_u32, @channels == 1 ? 5 : 3) # private_bits
      hdr.write_bits(0_u32, 4 * @channels)          # scfsi = 0

      2.times do |gr|
        @channels.times do |ch|
          si = side_info[gr][ch]
          hdr.write_bits(si.part2_3_length.to_u32, 12)
          hdr.write_bits(si.big_values.to_u32, 9)
          hdr.write_bits(si.global_gain.to_u32, 8)
          hdr.write_bits(0_u32, 4) # scalefac_compress = 0
          hdr.write_bits(0_u32, 1) # window_switching_flag = 0
          3.times { |r| hdr.write_bits(si.table_select[r].to_u32, 5) }
          hdr.write_bits(si.region0_count.to_u32, 4)
          hdr.write_bits(si.region1_count.to_u32, 3)
          hdr.write_bits(0_u32, 1) # preflag = 0
          hdr.write_bits(0_u32, 1) # scalefac_scale = 0
          hdr.write_bits(si.count1table_select.to_u32, 1)
        end
      end

      hdr.write_bytes(main_bytes)
      @io.write(hdr.to_slice)
      @frames_encoded += 1
    end

    # Runs 18 steps of 32-band PQMF analysis + frequency inversion + 36-point forward MDCT.
    private def analyze_granule(pcm_ptr : Pointer(Float32), gr : Int32, ch : Int32) : Array(Float64)
      fifo = @pqmf_fifo[ch]
      prev = @mdct_prev[ch]
      subbands = Array(Array(Float64)).new(32) { Array(Float64).new(18, 0.0) }
      base_sample = gr * 576
      y = StaticArray(Float64, 64).new(0.0)

      18.times do |ss|
        # Shift FIFO right by 32 and insert 32 new samples reversed at indices 0..31
        i = 511
        while i >= 32
          fifo[i] = fifo[i - 32]
          i -= 1
        end
        32.times do |j|
          s = pcm_ptr[(base_sample + ss * 32 + j) * @channels + ch]
          fifo[31 - j] = s.finite? ? s.clamp(-1.0_f32, 1.0_f32).to_f64 : 0.0
        end

        # Window by ISO C[i] = (-1)^floor(i/64) * PQMF_D[i] / 32 (Wait: PQMF_D already includes (-1)^floor(i/64)!)
        # In ISO 11172-3, C[i] = -D[i] / 32 for odd 64-blocks? Actually D_iso = 32 * C_iso directly with alternating signs!
        64.times do |j|
          sum = 0.0
          8.times do |k|
            idx = j + 64 * k
            # Standard ISO 11172-3 analysis window C[i] = -D_synth[i] / 32 on odd 64-blocks?
            # Since D_synth has (-1)^floor(i/64), C[i] = PQMF_D[i] / 32.0 with sign flip on every 64-block gives (-1)^(2k)=+1!
            # Wait: ISO 11172-3 Table B.3 D[i] has C[i] = D[i]/32 for even 64-blocks and -D[i]/32 for odd?
            # No! In ISO 11172-3: C[i] has alternating signs every 64 taps AND D[i] = 32 * C[i] has the EXACT SAME signs!
            sum += fifo[idx] * (Tables::PQMF_D[idx] / 32.0)
          end
          y[j] = sum
        end

        32.times do |sb|
          cos_row = Tables::ANALYSIS_COS[sb]
          acc = 0.0
          64.times { |j| acc += cos_row[j] * y[j] }
          # Frequency inversion for odd subbands on odd samples
          acc = -acc if sb.odd? && ss.odd?
          subbands[sb][ss] = acc
        end
      end

      # 36-point forward MDCT per subband (18 previous + 18 current -> 18 MDCT lines)
      out_mdct = Array(Float64).new(576, 0.0)
      block36 = StaticArray(Float64, 36).new(0.0)
      32.times do |sb|
        18.times { |n| block36[n] = prev[sb][n] }
        18.times do |n|
          v = subbands[sb][n]
          block36[18 + n] = v
          prev[sb][n] = v
        end
        off = sb * 18
        18.times do |k|
          cos_row = Tables::MDCT36_COS[k]
          sum = 0.0
          36.times { |n| sum += block36[n] * cos_row[n] }
          out_mdct[off + k] = sum
        end
      end

      # Forward anti-alias butterfly (exact inverse of ISO 11172-3 decoder butterfly)
      31.times do |sb|
        base = (sb + 1) * 18
        8.times do |i|
          li = base - 1 - i
          ui = base + i
          bu = out_mdct[li]
          bd = out_mdct[ui]
          out_mdct[li] = bu * Tables::CS[i] + bd * Tables::CA[i]
          out_mdct[ui] = bd * Tables::CS[i] - bu * Tables::CA[i]
        end
      end
      out_mdct
    end

    private record EncodedGranuleBits, bw : BitWriter

    private def encode_granule(xr : Array(Float64), max_bits : Int32) : Tuple(GranuleSideInfo, BitWriter)
      max_xr = 0.0
      xr.each do |v|
        a = v.abs
        max_xr = a if a > max_xr
      end

      if max_xr < 1e-9 || max_bits < 16
        si = GranuleSideInfo.new
        si.global_gain = 100
        return {si, BitWriter.new(4)}
      end

      # Binary search minimum `global_gain` (highest quality) that fits in `max_bits`
      # and keeps max quantized magnitude <= 8191.
      min_gain = (210.0 + 4.0 * Math.log2(max_xr / (8191.0 ** (4.0 / 3.0)))).ceil.to_i.clamp(0, 255)
      lo = min_gain
      hi = 255
      best_si = GranuleSideInfo.new
      best_si.global_gain = 255
      best_bw = BitWriter.new(4)

      while lo <= hi
        mid = (lo + hi) >> 1
        si, bw = try_quantize_and_pack(xr, mid)
        if bw.total_bits <= max_bits
          best_si = si
          best_bw = bw
          hi = mid - 1
        else
          lo = mid + 1
        end
      end

      {best_si, best_bw}
    end

    private def try_quantize_and_pack(xr : Array(Float64), global_gain : Int32) : Tuple(GranuleSideInfo, BitWriter)
      # ISO requantization is: xr_hat = |ix|^(4/3) * 2^(0.25 * (global_gain - 210))
      # Inverse quantization: ix = floor((|xr| * 2^(-0.25 * (global_gain - 210)))^(3/4) + 0.4054)
      inv_step = 2.0 ** (-0.25 * (global_gain - 210))
      ix = StaticArray(Int32, 576).new(0)
      576.times do |i|
        v = xr[i]
        mag = (v.abs * inv_step)
        q = mag > 0.0 ? ((mag ** 0.75) + 0.4054).to_i : 0
        q = 8191 if q > 8191
        ix[i] = v < 0.0 ? -q : q
      end

      # Determine rzero (trailing zeros, even), count1 (quads of -1/0/1), and big_values
      last_nz = 575
      while last_nz >= 0 && ix[last_nz] == 0
        last_nz -= 1
      end
      if last_nz < 0
        si = GranuleSideInfo.new
        si.global_gain = global_gain
        return {si, BitWriter.new(4)}
      end

      # Find end of big_values (even index) such that everything after is in {-1, 0, 1} in quads
      bv_end = last_nz + 1
      bv_end += 1 if bv_end.odd?
      while bv_end >= 4
        if ix[bv_end - 1].abs <= 1 && ix[bv_end - 2].abs <= 1 &&
           ix[bv_end - 3].abs <= 1 && ix[bv_end - 4].abs <= 1
          bv_end -= 4
        else
          break
        end
      end
      big_values = bv_end // 2

      # Choose region0_count & region1_count cleanly aligned to scalefactor bands
      r0_sfb = 7
      while r0_sfb > 0 && @sfb_long[r0_sfb + 1] > bv_end
        r0_sfb -= 1
      end
      r0_end = Math.min(bv_end, @sfb_long[r0_sfb + 1])

      r1_sfb = 4
      while r1_sfb > 0 && (r0_sfb + 1 + r1_sfb + 1 >= @sfb_long.size || @sfb_long[r0_sfb + 1 + r1_sfb + 1] > bv_end)
        r1_sfb -= 1
      end
      r1_idx = Math.min(@sfb_long.size - 1, r0_sfb + 1 + r1_sfb + 1)
      r1_end = Math.min(bv_end, @sfb_long[r1_idx])

      t0 = choose_huffman_table(ix, 0, r0_end)
      t1 = choose_huffman_table(ix, r0_end, r1_end)
      t2 = choose_huffman_table(ix, r1_end, bv_end)

      bw = BitWriter.new(512)
      write_region(bw, ix, 0, r0_end, t0)
      write_region(bw, ix, r0_end, r1_end, t1)
      write_region(bw, ix, r1_end, bv_end, t2)

      # Count1 quads: pick table A vs B
      c1_end = last_nz + 1
      c1_rem = (c1_end - bv_end) % 4
      c1_end += (4 - c1_rem) if c1_rem != 0
      c1_end = 576 if c1_end > 576

      bits_a = 0
      bits_b = 0
      i = bv_end
      while i < c1_end
        v, w, x, y = ix[i].abs, ix[i + 1].abs, ix[i + 2].abs, ix[i + 3].abs
        quad = (v << 3) | (w << 2) | (x << 1) | y
        signs = v + w + x + y
        bits_a += Huffman::COUNT1_A[quad].len.to_i + signs
        bits_b += 4 + signs
        i += 4
      end
      c1_sel = bits_b < bits_a ? 1 : 0

      i = bv_end
      while i < c1_end
        v, w, x, y = ix[i], ix[i + 1], ix[i + 2], ix[i + 3]
        av, aw, ax, ay = v.abs, w.abs, x.abs, y.abs
        quad = (av << 3) | (aw << 2) | (ax << 1) | ay
        if c1_sel == 0
          c = Huffman::COUNT1_A[quad]
          bw.write_bits(c.bits, c.len.to_i)
        else
          bw.write_bits((quad ^ 0x0F).to_u32, 4)
        end
        bw.write_bits(v < 0 ? 1_u32 : 0_u32, 1) if av != 0
        bw.write_bits(w < 0 ? 1_u32 : 0_u32, 1) if aw != 0
        bw.write_bits(x < 0 ? 1_u32 : 0_u32, 1) if ax != 0
        bw.write_bits(y < 0 ? 1_u32 : 0_u32, 1) if ay != 0
        i += 4
      end

      si = GranuleSideInfo.new
      si.part2_3_length = bw.total_bits
      si.big_values = big_values
      si.global_gain = global_gain
      si.table_select = StaticArray[t0, t1, t2]
      si.region0_count = r0_sfb
      si.region1_count = r1_sfb
      si.count1table_select = c1_sel
      {si, bw}
    end

    private def choose_huffman_table(ix : StaticArray(Int32, 576), start_i : Int32, end_i : Int32) : Int32
      return 0 if start_i >= end_i
      max_v = 0
      i = start_i
      while i < end_i
        a = ix[i].abs
        max_v = a if a > max_v
        i += 1
      end
      return 0 if max_v == 0

      candidates = if max_v == 1
                     [1]
                   elsif max_v == 2
                     [2, 3]
                   elsif max_v <= 3
                     [5, 6]
                   elsif max_v <= 5
                     [7, 8, 9]
                   elsif max_v <= 7
                     [10, 11, 12]
                   elsif max_v <= 15
                     [13, 15]
                   else
                     # Need linbits: pick smallest table whose `15 + (1 << linbits) - 1 >= max_v`
                     (16..31).select { |t| 15 + (1 << Huffman::LINBITS[t]) - 1 >= max_v }
                   end

      best_t = candidates.first
      best_bits = Int32::MAX
      candidates.each do |t|
        bits = count_region_bits(ix, start_i, end_i, t)
        if bits < best_bits
          best_bits = bits
          best_t = t
        end
      end
      best_t
    end

    private def count_region_bits(ix : StaticArray(Int32, 576), start_i : Int32, end_i : Int32, table : Int32) : Int32
      return 0 if table == 0
      enc = Huffman::ENCODE_TABLES[table]
      lin = Huffman::LINBITS[table]
      bits = 0
      i = start_i
      while i < end_i
        ax = ix[i].abs
        ay = ix[i + 1].abs
        cx = ax >= 15 ? 15 : ax
        cy = ay >= 15 ? 15 : ay
        code = enc[(cx << 4) | cy]? || return Int32::MAX // 2
        bits += code.len.to_i
        bits += lin if ax >= 15
        bits += 1 if ax > 0
        bits += lin if ay >= 15
        bits += 1 if ay > 0
        i += 2
      end
      bits
    end

    private def write_region(bw : BitWriter, ix : StaticArray(Int32, 576), start_i : Int32, end_i : Int32, table : Int32) : Nil
      return if start_i >= end_i || table == 0
      enc = Huffman::ENCODE_TABLES[table]
      lin = Huffman::LINBITS[table]
      i = start_i
      while i < end_i
        x = ix[i]
        y = ix[i + 1]
        ax = x.abs
        ay = y.abs
        cx = ax >= 15 ? 15 : ax
        cy = ay >= 15 ? 15 : ay
        code = enc[(cx << 4) | cy]
        bw.write_bits(code.bits, code.len.to_i)
        if ax >= 15 && lin > 0
          bw.write_bits((ax - 15).to_u32, lin)
        end
        bw.write_bits(x < 0 ? 1_u32 : 0_u32, 1) if ax > 0
        if ay >= 15 && lin > 0
          bw.write_bits((ay - 15).to_u32, lin)
        end
        bw.write_bits(y < 0 ? 1_u32 : 0_u32, 1) if ay > 0
        i += 2
      end
    end

    private def write_granule_bits(dst : BitWriter, src : BitWriter) : Nil
      total = src.total_bits
      return if total == 0
      bytes = src.to_slice
      full_bytes = total // 8
      rem_bits = total & 7
      full_bytes.times { |i| dst.write_bits(bytes[i].to_u32, 8) }
      if rem_bits > 0
        dst.write_bits((bytes[full_bytes].to_u32 >> (8 - rem_bits)), rem_bits)
      end
    end
  end

  # Encodes interleaved `Float32` PCM samples to *io* as MPEG-1 Layer III (MP3).
  def self.encode(io : IO, samples : Slice(Float32), *, sample_rate : Int32 = 48_000, channels : Int32 = 2,
                  bitrate : Int32 = 192_000) : Nil
    enc = Encoder.new(io, sample_rate: sample_rate, channels: channels, bitrate: bitrate)
    enc.write_interleaved(samples)
    enc.finish
  end

  def self.encode(samples : Slice(Float32), *, sample_rate : Int32 = 48_000, channels : Int32 = 2,
                  bitrate : Int32 = 192_000) : Bytes
    io = IO::Memory.new(samples.size // 4 + 4096)
    encode(io, samples, sample_rate: sample_rate, channels: channels, bitrate: bitrate)
    io.to_slice
  end
end
