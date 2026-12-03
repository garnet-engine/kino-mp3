module Kino::MP3
  # Pure-Crystal MPEG-1/2/2.5 Layer III (MP3) streaming decoder operating on any
  # Crystal `IO`. Supports ID3v2/ID3v1 skipping, Xing/Info header skipping, bit
  # reservoir (`main_data_begin`), MPEG-1 & MPEG-2 scalefactors, MS & intensity
  # stereo, alias reduction, long/start/short/stop IMDCT, and 32-band PQMF synthesis.
  class Decoder
    getter sample_rate : Int32 = 0
    getter channels : Int32 = 0
    getter current_frame : Int64 = 0_i64

    private struct FrameHeader
      property mpeg_version : Int32 = 0 # 0=MPEG1, 1=MPEG2, 2=MPEG2.5
      property lsf : Bool = false       # true for MPEG2 / MPEG2.5
      property has_crc : Bool = false
      property bitrate : Int32 = 0
      property sample_rate : Int32 = 0
      property sr_idx : Int32 = 0 # 0..8 into SFB tables
      property padding : Int32 = 0
      property mode : Int32 = 0 # 0=stereo, 1=joint, 2=dual, 3=mono
      property mode_ext : Int32 = 0
      property channels : Int32 = 2
      property frame_bytes : Int32 = 0
      property side_bytes : Int32 = 0
      property samples_per_frame : Int32 = 1152
    end

    private class GranuleInfo
      property part2_3_length : Int32 = 0
      property big_values : Int32 = 0
      property global_gain : Int32 = 0
      property scalefac_compress : Int32 = 0
      property window_switching : Bool = false
      property block_type : Int32 = 0
      property mixed_block : Bool = false
      property table_select = StaticArray(Int32, 3).new(0)
      property subblock_gain = StaticArray(Int32, 3).new(0)
      property region0_count : Int32 = 0
      property region1_count : Int32 = 0
      property preflag : Bool = false
      property scalefac_scale : Int32 = 0
      property count1table_select : Int32 = 0
      property scf_long = StaticArray(Int32, 22).new(0)
      property scf_short = Array(StaticArray(Int32, 3)).new(13) { StaticArray(Int32, 3).new(0) }
    end

    @io : IO
    @start_offset : Int64? = nil
    @reservoir = Bytes.new(8192, 0_u8)
    @res_len : Int32 = 0
    @overlap : Array(Array(Array(Float64)))
    @synth_v : Array(Array(Float64))
    @scfsi : Array(StaticArray(Int32, 4))

    @pcm_buf : Slice(Float32) = Slice(Float32).empty
    @pcm_frames : Int32 = 0
    @pcm_cursor : Int32 = 0
    @eof : Bool = false
    @pending_header : FrameHeader? = nil
    @pending_header_bytes = Bytes.new(4, 0_u8)

    def initialize(@io : IO)
      @overlap = Array(Array(Array(Float64))).new(2) { Array(Array(Float64)).new(32) { Array(Float64).new(18, 0.0) } }
      @synth_v = Array(Array(Float64)).new(2) { Array(Float64).new(1024, 0.0) }
      @scfsi = Array(StaticArray(Int32, 4)).new(2) { StaticArray(Int32, 4).new(0) }

      @start_offset = begin
        @io.pos.to_i64
      rescue IO::Error
        nil
      end

      skip_id3v2!
      hdr = find_next_frame_header!
      raise Error.new("Not a valid MPEG Layer III stream") unless hdr
      @sample_rate = hdr.sample_rate
      @channels = hdr.channels
      @pending_header = hdr
    end

    # Seeks to zero-based PCM frame *frame* (requires a seekable `IO`).
    def seek(frame : Int64) : Nil
      raise ArgumentError.new("MP3 seek frame must be non-negative") if frame < 0
      start = @start_offset || raise Error.new("Cannot seek non-seekable MP3 stream")
      @io.pos = start
      reset_decoder_state!
      skip_id3v2!
      @pending_header = find_next_frame_header!

      while @current_frame < frame
        break unless decode_next_frame!
        if @current_frame + @pcm_frames <= frame
          @current_frame += @pcm_frames
          @pcm_cursor = @pcm_frames
        else
          @pcm_cursor = (frame - @current_frame).to_i
          @current_frame = frame
          break
        end
      end
    end

    # Decodes up to `buffer.size // channels` interleaved `Float32` PCM frames
    # into *buffer* (values in `[-1.0, 1.0]`). Returns frames read (`0` at EOF).
    def read(buffer : Slice(Float32)) : Int32
      raise ArgumentError.new("Output buffer size must be a multiple of channels (#{@channels})") unless buffer.size % @channels == 0
      requested = buffer.size // @channels
      written = 0

      while written < requested
        if @pcm_cursor >= @pcm_frames
          break unless decode_next_frame!
        end
        avail = @pcm_frames - @pcm_cursor
        take = Math.min(avail, requested - written)
        n = take * @channels
        buffer[written * @channels, n].copy_from(@pcm_buf[@pcm_cursor * @channels, n])
        @pcm_cursor += take
        @current_frame += take
        written += take
      end

      written
    end

    private def reset_decoder_state! : Nil
      @res_len = 0
      @overlap.each { |ch| ch.each(&.fill(0.0)) }
      @synth_v.each(&.fill(0.0))
      @pcm_frames = 0
      @pcm_cursor = 0
      @current_frame = 0_i64
      @eof = false
      @pending_header = nil
    end

    private def skip_id3v2! : Nil
      peek = Bytes.new(10)
      n = read_up_to(peek)
      return if n == 0
      if n == 10 && peek[0] == 'I'.ord && peek[1] == 'D'.ord && peek[2] == '3'.ord
        tag_size = ((peek[6].to_i & 0x7F) << 21) |
                   ((peek[7].to_i & 0x7F) << 14) |
                   ((peek[8].to_i & 0x7F) << 7) |
                   (peek[9].to_i & 0x7F)
        tag_size += 10 if (peek[5] & 0x10_u8) != 0 # optional footer
        skip_bytes(tag_size)
      else
        # Push back into lookahead buffer for header scan
        @lookahead = peek[0, n].dup
        @lookahead_pos = 0
      end
    end

    @lookahead : Bytes = Bytes.empty
    @lookahead_pos : Int32 = 0

    private def next_byte? : UInt8?
      if @lookahead_pos < @lookahead.size
        b = @lookahead[@lookahead_pos]
        @lookahead_pos += 1
        return b
      end
      @io.read_byte
    end

    private def read_exact(buf : Bytes) : Bool
      total = 0
      while total < buf.size && @lookahead_pos < @lookahead.size
        buf[total] = @lookahead[@lookahead_pos]
        @lookahead_pos += 1
        total += 1
      end
      while total < buf.size
        n = @io.read(buf[total, buf.size - total])
        return false if n == 0
        total += n
      end
      true
    end

    private def read_up_to(buf : Bytes) : Int32
      total = 0
      while total < buf.size
        n = @io.read(buf[total, buf.size - total])
        break if n == 0
        total += n
      end
      total
    end

    private def skip_bytes(count : Int32) : Nil
      rem = count
      scratch = Bytes.new(4096)
      while rem > 0
        want = rem < scratch.size ? rem : scratch.size
        n = @io.read(scratch[0, want])
        break if n == 0
        rem -= n
      end
    end

    private def find_next_frame_header! : FrameHeader?
      b0 = next_byte?
      return nil unless b0
      b1 = next_byte?
      return nil unless b1
      b2 = next_byte?
      return nil unless b2
      b3 = next_byte?
      return nil unless b3

      scanned = 0
      while scanned < 65_536
        if hdr = parse_header(b0, b1, b2, b3)
          @pending_header_bytes[0] = b0
          @pending_header_bytes[1] = b1
          @pending_header_bytes[2] = b2
          @pending_header_bytes[3] = b3
          return hdr
        end
        # Check for ID3v1 tag at end of file (`TAG`)
        return nil if b0 == 'T'.ord && b1 == 'A'.ord && b2 == 'G'.ord && scanned == 0
        nxt = next_byte?
        return nil unless nxt
        b0, b1, b2, b3 = b1, b2, b3, nxt
        scanned += 1
      end
      nil
    end

    private def parse_header(b0 : UInt8, b1 : UInt8, b2 : UInt8, b3 : UInt8) : FrameHeader?
      return nil unless b0 == 0xFF_u8 && (b1 & 0xE0_u8) == 0xE0_u8
      ver_bits = (b1 >> 3) & 3_u8
      return nil if ver_bits == 1_u8 # reserved
      layer_bits = (b1 >> 1) & 3_u8
      return nil unless layer_bits == 1_u8 # Layer III only

      br_idx = (b2 >> 4).to_i
      sr_bits = ((b2 >> 2) & 3_u8).to_i
      return nil if br_idx == 0 || br_idx == 15 || sr_bits == 3

      ver_idx = case ver_bits
                when 3_u8 then 0 # MPEG-1
                when 2_u8 then 1 # MPEG-2
                else           2 # MPEG-2.5
                end
      lsf = ver_idx != 0
      bitrate = Tables::BITRATES[lsf ? 1 : 0][br_idx] * 1000
      sr = Tables::SAMPLE_RATES[ver_idx][sr_bits]
      return nil if bitrate == 0 || sr == 0

      padding = ((b2 >> 1) & 1_u8).to_i
      mode = (b3 >> 6).to_i
      mode_ext = ((b3 >> 4) & 3_u8).to_i
      ch = mode == 3 ? 1 : 2
      frame_bytes = ((lsf ? 72 : 144) * bitrate) // sr + padding
      side_bytes = lsf ? (ch == 1 ? 9 : 17) : (ch == 1 ? 17 : 32)
      return nil if frame_bytes < 4 + side_bytes

      h = FrameHeader.new
      h.mpeg_version = ver_idx
      h.lsf = lsf
      h.has_crc = (b1 & 1_u8) == 0
      h.bitrate = bitrate
      h.sample_rate = sr
      h.sr_idx = ver_idx * 3 + sr_bits
      h.padding = padding
      h.mode = mode
      h.mode_ext = mode_ext
      h.channels = ch
      h.frame_bytes = frame_bytes
      h.side_bytes = side_bytes
      h.samples_per_frame = lsf ? 576 : 1152
      h
    end

    private def decode_next_frame! : Bool
      return false if @eof
      loop do
        hdr = @pending_header || find_next_frame_header!
        @pending_header = nil
        unless hdr
          @eof = true
          return false
        end

        body_len = hdr.frame_bytes - 4
        body = Bytes.new(body_len)
        unless read_exact(body)
          @eof = true
          return false
        end

        offset = hdr.has_crc ? 2 : 0
        next if offset + hdr.side_bytes > body_len

        # Skip Xing / Info / VBRI metadata frames cleanly
        if xing_or_vbri_frame?(body, offset + hdr.side_bytes)
          next
        end

        side_slice = body[offset, hdr.side_bytes]
        main_slice = body[offset + hdr.side_bytes..]
        main_data_begin, gr_infos = parse_side_info(side_slice, hdr)

        # Append current frame's main_data to bit reservoir
        if @res_len + main_slice.size > @reservoir.size
          drop = @res_len + main_slice.size - @reservoir.size
          keep = @res_len - drop
          @reservoir.copy_from(@reservoir[drop, keep]) if keep > 0
          @res_len = Math.max(0, keep)
        end
        frame_main_start = @res_len
        @reservoir[frame_main_start, main_slice.size].copy_from(main_slice)
        @res_len += main_slice.size

        if main_data_begin > frame_main_start
          # Insufficient bit reservoir (e.g. right after seek): emit silence for this frame
          emit_silence(hdr.samples_per_frame, hdr.channels)
          return true
        end

        data_start = frame_main_start - main_data_begin
        br = SliceBitReader.new(@reservoir[data_start, @res_len - data_start])
        num_gr = hdr.lsf ? 1 : 2
        nch = hdr.channels
        need = hdr.samples_per_frame * nch
        @pcm_buf = Slice(Float32).new(need) if @pcm_buf.size < need

        num_gr.times do |gr|
          xr = Array(Array(Float64)).new(nch) { Array(Float64).new(576, 0.0) }
          nch.times do |ch|
            gi = gr_infos[gr][ch]
            gr_start_bit = br.bit_pos
            gr_end_bit = gr_start_bit + gi.part2_3_length
            gr_br = SliceBitReader.new(@reservoir[data_start, @res_len - data_start], gr_start_bit, gi.part2_3_length)

            if hdr.lsf
              read_scalefactors_mpeg2(gr_br, gi, hdr, ch)
            else
              read_scalefactors_mpeg1(gr_br, gi, gr, ch, gr_infos[0][ch])
            end

            decode_huffman_and_requantize(gr_br, gi, hdr, xr[ch])
            reorder_short_blocks(gi, hdr, xr[ch]) if gi.window_switching && gi.block_type == 2
            br = SliceBitReader.new(@reservoir[data_start, @res_len - data_start], gr_end_bit)
          end

          # Stereo processing (MS / Intensity)
          if nch == 2 && hdr.mode == 1 && hdr.mode_ext != 0
            apply_stereo(hdr, gr_infos[gr][0], gr_infos[gr][1], xr[0], xr[1])
          end

          # Anti-alias + IMDCT + frequency inversion + 32-band PQMF synthesis
          nch.times do |ch|
            gi = gr_infos[gr][ch]
            apply_antialias(gi, xr[ch])
            subbands = apply_imdct(gi, ch, xr[ch])
            synthesize_pqmf(ch, nch, gr * 576, subbands)
          end
        end

        @pcm_frames = hdr.samples_per_frame
        @pcm_cursor = 0
        return true
      end
    end

    private def xing_or_vbri_frame?(body : Bytes, main_off : Int32) : Bool
      if main_off + 4 <= body.size
        tag = String.new(body[main_off, 4])
        return true if tag == "Xing" || tag == "Info"
      end
      if 32 + 4 <= body.size
        return true if String.new(body[32, 4]) == "VBRI"
      end
      false
    end

    private def emit_silence(frames : Int32, nch : Int32) : Nil
      need = frames * nch
      @pcm_buf = Slice(Float32).new(need) if @pcm_buf.size < need
      @pcm_buf[0, need].fill(0.0_f32)
      @pcm_frames = frames
      @pcm_cursor = 0
    end

    private def parse_side_info(slice : Bytes, hdr : FrameHeader) : Tuple(Int32, Array(Array(GranuleInfo)))
      br = SliceBitReader.new(slice)
      nch = hdr.channels
      num_gr = hdr.lsf ? 1 : 2
      main_data_begin = br.read_bits(hdr.lsf ? 8 : 9).to_i
      br.skip(hdr.lsf ? (nch == 1 ? 1 : 2) : (nch == 1 ? 5 : 3))

      unless hdr.lsf
        nch.times do |ch|
          4.times { |band| @scfsi[ch][band] = br.read_bit.to_i }
        end
      end

      infos = Array(Array(GranuleInfo)).new(num_gr) do
        Array(GranuleInfo).new(nch) do
          gi = GranuleInfo.new
          gi.part2_3_length = br.read_bits(12).to_i
          gi.big_values = Math.min(288, br.read_bits(9).to_i)
          gi.global_gain = br.read_bits(8).to_i
          gi.scalefac_compress = br.read_bits(hdr.lsf ? 9 : 4).to_i
          gi.window_switching = br.read_bit == 1_u32
          if gi.window_switching
            gi.block_type = br.read_bits(2).to_i
            gi.mixed_block = br.read_bit == 1_u32
            2.times { |r| gi.table_select[r] = br.read_bits(5).to_i }
            3.times { |w| gi.subblock_gain[w] = br.read_bits(3).to_i }
            gi.region0_count = (gi.block_type == 2 && !gi.mixed_block) ? 8 : 7
            gi.region1_count = 20 - gi.region0_count
          else
            3.times { |r| gi.table_select[r] = br.read_bits(5).to_i }
            gi.region0_count = br.read_bits(4).to_i
            gi.region1_count = br.read_bits(3).to_i
          end
          gi.preflag = hdr.lsf ? false : (br.read_bit == 1_u32)
          gi.scalefac_scale = br.read_bit.to_i
          gi.count1table_select = br.read_bit.to_i
          gi
        end
      end

      {main_data_begin, infos}
    end

    private def read_scalefactors_mpeg1(br : SliceBitReader, gi : GranuleInfo, gr : Int32, ch : Int32, gr0 : GranuleInfo) : Nil
      slen1 = Tables::SLEN1[gi.scalefac_compress]
      slen2 = Tables::SLEN2[gi.scalefac_compress]

      if gi.window_switching && gi.block_type == 2
        if gi.mixed_block
          8.times { |sfb| gi.scf_long[sfb] = br.read_bits(slen1).to_i }
          (3...6).each { |sfb| 3.times { |w| gi.scf_short[sfb][w] = br.read_bits(slen1).to_i } }
          (6...12).each { |sfb| 3.times { |w| gi.scf_short[sfb][w] = br.read_bits(slen2).to_i } }
        else
          (0...6).each { |sfb| 3.times { |w| gi.scf_short[sfb][w] = br.read_bits(slen1).to_i } }
          (6...12).each { |sfb| 3.times { |w| gi.scf_short[sfb][w] = br.read_bits(slen2).to_i } }
        end
      else
        bands = [{0, 6, 0, slen1}, {6, 11, 1, slen1}, {11, 16, 2, slen2}, {16, 21, 3, slen2}]
        bands.each do |b0, b1, scfsi_idx, slen|
          if gr == 1 && @scfsi[ch][scfsi_idx] != 0
            (b0...b1).each { |sfb| gi.scf_long[sfb] = gr0.scf_long[sfb] }
          else
            (b0...b1).each { |sfb| gi.scf_long[sfb] = br.read_bits(slen).to_i }
          end
        end
      end
    end

    private def read_scalefactors_mpeg2(br : SliceBitReader, gi : GranuleInfo, hdr : FrameHeader, ch : Int32) : Nil
      sfc = gi.scalefac_compress
      is_intensity = (hdr.mode == 1) && ((hdr.mode_ext & 1) != 0) && ch == 1
      block_idx = if gi.window_switching && gi.block_type == 2
                    gi.mixed_block ? 2 : 1
                  else
                    0
                  end

      slen = StaticArray(Int32, 4).new(0)
      part_idx = 0
      if !is_intensity
        if sfc < 400
          slen[0] = (sfc >> 4) // 5
          slen[1] = (sfc >> 4) % 5
          slen[2] = (sfc & 15) >> 2
          slen[3] = sfc & 3
          gi.preflag = false
          part_idx = 0
        elsif sfc < 500
          v = sfc - 400
          slen[0] = (v >> 2) // 5
          slen[1] = (v >> 2) % 5
          slen[2] = v & 3
          slen[3] = 0
          gi.preflag = false
          part_idx = 1
        else
          v = sfc - 500
          slen[0] = v // 3
          slen[1] = v % 3
          slen[2] = 0
          slen[3] = 0
          gi.preflag = true
          part_idx = 2
        end
      else
        v = sfc >> 1
        if v < 180
          slen[0] = v // 36
          slen[1] = (v % 36) // 6
          slen[2] = v % 6
          slen[3] = 0
          part_idx = 3
        elsif v < 244
          u = v - 180
          slen[0] = (u & 0x3F) >> 4
          slen[1] = (u & 0x0F) >> 2
          slen[2] = u & 3
          slen[3] = 0
          part_idx = 4
        else
          u = v - 244
          slen[0] = u // 3
          slen[1] = u % 3
          slen[2] = 0
          slen[3] = 0
          part_idx = 5
        end
      end

      nr = Tables::NR_OF_SFB_BLOCK[part_idx][block_idx]
      vals = Array(Int32).new(36, 0)
      4.times do |p|
        nr[p].times { vals << br.read_bits(slen[p]).to_i }
      end

      k = 0
      if block_idx == 0
        21.times { |sfb| gi.scf_long[sfb] = k < vals.size ? vals[k] : 0; k += 1 }
      elsif block_idx == 1
        12.times { |sfb| 3.times { |w| gi.scf_short[sfb][w] = k < vals.size ? vals[k] : 0; k += 1 } }
      else
        6.times { |sfb| gi.scf_long[sfb] = k < vals.size ? vals[k] : 0; k += 1 }
        (3...12).each { |sfb| 3.times { |w| gi.scf_short[sfb][w] = k < vals.size ? vals[k] : 0; k += 1 } }
      end
    end

    private def decode_huffman_and_requantize(br : SliceBitReader, gi : GranuleInfo, hdr : FrameHeader, xr : Array(Float64)) : Nil
      sfb_l = Tables::SFB_LONG[hdr.sr_idx]
      r1_idx = Math.min(22, gi.region0_count + 1)
      r2_idx = Math.min(22, gi.region0_count + gi.region1_count + 2)
      r1_start = gi.window_switching && gi.block_type == 2 ? (gi.mixed_block ? 36 : 36) : sfb_l[r1_idx]
      r2_start = gi.window_switching && gi.block_type == 2 ? 576 : sfb_l[r2_idx]

      bv_lines = gi.big_values * 2
      is_arr = StaticArray(Int32, 576).new(0)
      i = 0
      while i < bv_lines && br.bits_left > 0
        table = if i < r1_start
                  gi.table_select[0]
                elsif i < r2_start
                  gi.table_select[1]
                else
                  gi.table_select[2]
                end
        x, y, br = Huffman.decode_pair(br, table)
        is_arr[i] = x
        is_arr[i + 1] = y
        i += 2
      end

      while i <= 572 && br.bits_left > 0
        v, w, x, y, br = Huffman.decode_quad(br, gi.count1table_select)
        break if br.bit_pos > br.bit_end
        is_arr[i] = v
        is_arr[i + 1] = w
        is_arr[i + 2] = x
        is_arr[i + 3] = y
        i += 4
      end

      # Requantize `is_arr` into `xr`
      base_gain = 2.0 ** (0.25 * (gi.global_gain - 210))
      scf_mult = gi.scalefac_scale == 0 ? 0.5 : 1.0

      if gi.window_switching && gi.block_type == 2
        sfb_s = Tables::SFB_SHORT[hdr.sr_idx]
        idx = 0
        if gi.mixed_block
          # First 36 lines use long blocks (bands 0..7)
          8.times do |sfb|
            pre = gi.preflag ? Tables::PRETAB[sfb] : 0
            g = base_gain * (2.0 ** (-scf_mult * (gi.scf_long[sfb] + pre)))
            (sfb_l[sfb]...sfb_l[sfb + 1]).each do |line|
              xr[line] = requant_val(is_arr[line], g)
            end
          end
          idx = 36
          start_sfb = 3
        else
          start_sfb = 0
        end

        (start_sfb...13).each do |sfb|
          w_len = sfb_s[sfb + 1] - sfb_s[sfb]
          3.times do |win|
            g = base_gain * (2.0 ** (-2.0 * gi.subblock_gain[win] - scf_mult * gi.scf_short[sfb][win]))
            w_len.times do
              if idx < 576
                xr[idx] = requant_val(is_arr[idx], g)
                idx += 1
              end
            end
          end
        end
      else
        22.times do |sfb|
          pre = gi.preflag ? Tables::PRETAB[sfb] : 0
          g = base_gain * (2.0 ** (-scf_mult * (gi.scf_long[sfb] + pre)))
          (sfb_l[sfb]...sfb_l[sfb + 1]).each do |line|
            xr[line] = requant_val(is_arr[line], g)
          end
        end
      end
    end

    private def requant_val(q : Int32, gain : Float64) : Float64
      return 0.0 if q == 0
      a = q.abs
      p = a < Tables::POW43.size ? Tables::POW43[a] : (a.to_f64 ** (4.0 / 3.0))
      (q < 0 ? -p : p) * gain
    end

    private def reorder_short_blocks(gi : GranuleInfo, hdr : FrameHeader, xr : Array(Float64)) : Nil
      sfb_s = Tables::SFB_SHORT[hdr.sr_idx]
      tmp = Array(Float64).new(576, 0.0)
      start_sfb = gi.mixed_block ? 3 : 0
      36.times { |i| tmp[i] = xr[i] } if gi.mixed_block

      src = gi.mixed_block ? 36 : 0
      (start_sfb...13).each do |sfb|
        s0 = sfb_s[sfb]
        len = sfb_s[sfb + 1] - s0
        3.times do |win|
          len.times do |j|
            dst = (s0 + j) * 3 + win
            tmp[dst] = xr[src] if dst < 576 && src < 576
            src += 1
          end
        end
      end
      576.times { |i| xr[i] = tmp[i] }
    end

    private def apply_stereo(hdr : FrameHeader, gi_l : GranuleInfo, gi_r : GranuleInfo, xl : Array(Float64), xr : Array(Float64)) : Nil
      ms_stereo = (hdr.mode_ext & 2) != 0
      if ms_stereo
        inv_sqrt2 = 1.0 / Math.sqrt(2.0)
        576.times do |i|
          l = (xl[i] + xr[i]) * inv_sqrt2
          r = (xl[i] - xr[i]) * inv_sqrt2
          xl[i] = l
          xr[i] = r
        end
      end
    end

    private def apply_antialias(gi : GranuleInfo, xr : Array(Float64)) : Nil
      sblim = if gi.window_switching && gi.block_type == 2
                gi.mixed_block ? 1 : 0
              else
                31
              end
      sblim.times do |sb|
        base = (sb + 1) * 18
        8.times do |i|
          li = base - 1 - i
          ui = base + i
          bu = xr[li]
          bd = xr[ui]
          xr[li] = bu * Tables::CS[i] - bd * Tables::CA[i]
          xr[ui] = bd * Tables::CS[i] + bu * Tables::CA[i]
        end
      end
    end

    private def apply_imdct(gi : GranuleInfo, ch : Int32, xr : Array(Float64)) : Array(Array(Float64))
      prev = @overlap[ch]
      subbands = Array(Array(Float64)).new(32) { Array(Float64).new(18, 0.0) }
      raw = StaticArray(Float64, 36).new(0.0)

      32.times do |sb|
        off = sb * 18
        bt = (gi.window_switching && gi.mixed_block && sb < 2) ? 0 : (gi.window_switching ? gi.block_type : 0)

        if bt == 2
          # 3 overlapping 12-point IMDCTs for short blocks
          raw.fill(0.0)
          win = Tables::IMDCT_WIN[2]
          3.times do |w|
            12.times do |p|
              cos_row = Tables::IMDCT12_COS[p]
              sum = 0.0
              6.times { |k| sum += xr[off + k * 3 + w] * cos_row[k] }
              raw[6 + w * 6 + p] += sum * win[p]
            end
          end
        else
          win = Tables::IMDCT_WIN[bt]
          36.times do |p|
            cos_row = Tables::IMDCT36_COS[p]
            sum = 0.0
            18.times { |k| sum += xr[off + k] * cos_row[k] }
            raw[p] = sum * win[p]
          end
        end

        18.times do |ss|
          v = raw[ss] + prev[sb][ss]
          prev[sb][ss] = raw[18 + ss]
          # Frequency inversion on odd subbands & odd samples
          v = -v if sb.odd? && ss.odd?
          subbands[sb][ss] = v
        end
      end
      subbands
    end

    private def synthesize_pqmf(ch : Int32, nch : Int32, base_frame : Int32, subbands : Array(Array(Float64))) : Nil
      v = @synth_v[ch]
      u = StaticArray(Float64, 512).new(0.0)

      18.times do |ss|
        # Shift V right by 64
        i = 1023
        while i >= 64
          v[i] = v[i - 64]
          i -= 1
        end

        # Matrixing: V[0..63] = SYNTH_COS * S[0..31]
        64.times do |idx|
          cos_row = Tables::SYNTH_COS[idx]
          sum = 0.0
          32.times { |k| sum += cos_row[k] * subbands[k][ss] }
          v[idx] = sum
        end

        # Build U[0..511]
        8.times do |j|
          32.times do |k|
            u[j * 64 + k] = v[j * 128 + k]
            u[j * 64 + 32 + k] = v[j * 128 + 96 + k]
          end
        end

        # Window by ISO D[0..511] and accumulate 32 PCM output samples
        out_base = (base_frame + ss * 32) * nch + ch
        32.times do |j|
          sum = 0.0
          16.times { |k| sum += u[k * 32 + j] * Tables::PQMF_D[k * 32 + j] }
          @pcm_buf[out_base + j * nch] = sum.clamp(-1.0, 1.0).to_f32
        end
      end
    end
  end

  # Decodes an entire MP3 `IO` stream into interleaved `Float32` PCM.
  def self.decode(io : IO, *, max_frames : Int32? = nil) : Decoded
    dec = Decoder.new(io)
    samples = [] of Float32
    chunk = Slice(Float32).new(4608 * dec.channels)
    total = 0_i64
    while (frames = dec.read(chunk)) > 0
      total += frames
      if (limit = max_frames) && total > limit
        raise Error.new("MP3 exceeds max_frames limit (#{total} > #{limit})")
      end
      samples.concat(chunk[0, frames * dec.channels])
    end
    slice = Slice(Float32).new(samples.size)
    slice.copy_from(samples.to_unsafe, samples.size) unless samples.empty?
    Decoded.new(slice, dec.sample_rate, dec.channels)
  end

  def self.decode(bytes : Bytes, *, max_frames : Int32? = nil) : Decoded
    decode(IO::Memory.new(bytes, writeable: false), max_frames: max_frames)
  end
end
